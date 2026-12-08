"""Pure-Python 7-DoF dual-arm Damped-Least-Squares (DLS) IK retargeter for Unitree G1 (29-DoF).

Maps pelvis-frame 6-DoF left/right wrist poses (from Meta Quest 3 WebXR, browser sliders, or
UDP teleop frames) into Unitree G1 29-DoF joint targets matching official G1JointIndex order
(0..28, plus arm_sdk enable weight slot 29), then enforces UrdfLimitTable 0.90x soft limits.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

from .io_safety import InputValidationError, is_finite_number
from .protocol import Pose6D
from .urdf_limits import DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML, UrdfLimitTable, parse_urdf_limits_xml

# Official Unitree G1 29-DoF joint ordering (matches unitree_sdk2_python g1_arm7_sdk_dds_example.py)
G1_29DOF_JOINT_NAMES: Tuple[str, ...] = (
    "left_hip_pitch_joint",       # 0
    "left_hip_roll_joint",        # 1
    "left_hip_yaw_joint",         # 2
    "left_knee_joint",            # 3
    "left_ankle_pitch_joint",     # 4
    "left_ankle_roll_joint",      # 5
    "right_hip_pitch_joint",      # 6
    "right_hip_roll_joint",       # 7
    "right_hip_yaw_joint",        # 8
    "right_knee_joint",           # 9
    "right_ankle_pitch_joint",    # 10
    "right_ankle_roll_joint",     # 11
    "waist_yaw_joint",            # 12
    "waist_roll_joint",           # 13
    "waist_pitch_joint",          # 14
    "left_shoulder_pitch_joint",  # 15
    "left_shoulder_roll_joint",   # 16
    "left_shoulder_yaw_joint",    # 17
    "left_elbow_joint",           # 18
    "left_wrist_roll_joint",      # 19
    "left_wrist_pitch_joint",     # 20
    "left_wrist_yaw_joint",       # 21
    "right_shoulder_pitch_joint", # 22
    "right_shoulder_roll_joint",  # 23
    "right_shoulder_yaw_joint",   # 24
    "right_elbow_joint",          # 25
    "right_wrist_roll_joint",     # 26
    "right_wrist_pitch_joint",    # 27
    "right_wrist_yaw_joint",      # 28
)

G1_JOINT_INDEX: Dict[str, int] = {name: i for i, name in enumerate(G1_29DOF_JOINT_NAMES)}
G1_ARM_SDK_WEIGHT_INDEX = 29

LEFT_ARM_JOINTS: Tuple[str, ...] = G1_29DOF_JOINT_NAMES[15:22]
RIGHT_ARM_JOINTS: Tuple[str, ...] = G1_29DOF_JOINT_NAMES[22:29]
WAIST_JOINTS: Tuple[str, ...] = G1_29DOF_JOINT_NAMES[12:15]
UPPER_BODY_JOINTS: Tuple[str, ...] = WAIST_JOINTS + LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS

# Kinematic dimensions matching examples/g1_29dof_upperbody.xml (pelvis frame, meters)
SHOULDER_Y = 0.165
SHOULDER_Z = 0.290
UPPER_ARM_LEN = 0.185
FOREARM_LEN = 0.185
WRIST_LEN = 0.080

# Axis sequence for each 7-DoF G1 arm: shoulder(Y, X, Z), elbow(Y), wrist(X, Y, Z)
ARM_AXES: Tuple[Tuple[float, float, float], ...] = (
    (0.0, 1.0, 0.0),
    (1.0, 0.0, 0.0),
    (0.0, 0.0, 1.0),
    (0.0, 1.0, 0.0),
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, 0.0, 1.0),
)

# Neutral standing upper-body posture (slight shoulder roll + natural elbow bend)
NEUTRAL_LEFT_ARM: Tuple[float, ...] = (0.0, 0.20, 0.0, 0.35, 0.0, 0.0, 0.0)
NEUTRAL_RIGHT_ARM: Tuple[float, ...] = (0.0, -0.20, 0.0, 0.35, 0.0, 0.0, 0.0)

Mat3 = Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]
Vec3 = Tuple[float, float, float]


def _mat_mul(a: Mat3, b: Mat3) -> Mat3:
    return (
        (
            a[0][0] * b[0][0] + a[0][1] * b[1][0] + a[0][2] * b[2][0],
            a[0][0] * b[0][1] + a[0][1] * b[1][1] + a[0][2] * b[2][1],
            a[0][0] * b[0][2] + a[0][1] * b[1][2] + a[0][2] * b[2][2],
        ),
        (
            a[1][0] * b[0][0] + a[1][1] * b[1][0] + a[1][2] * b[2][0],
            a[1][0] * b[0][1] + a[1][1] * b[1][1] + a[1][2] * b[2][1],
            a[1][0] * b[0][2] + a[1][1] * b[1][2] + a[1][2] * b[2][2],
        ),
        (
            a[2][0] * b[0][0] + a[2][1] * b[1][0] + a[2][2] * b[2][0],
            a[2][0] * b[0][1] + a[2][1] * b[1][1] + a[2][2] * b[2][1],
            a[2][0] * b[0][2] + a[2][1] * b[1][2] + a[2][2] * b[2][2],
        ),
    )


def _mat_vec(m: Mat3, v: Vec3) -> Vec3:
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def _mat_transpose(m: Mat3) -> Mat3:
    return (
        (m[0][0], m[1][0], m[2][0]),
        (m[0][1], m[1][1], m[2][1]),
        (m[0][2], m[1][2], m[2][2]),
    )


def _vec_add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _vec_sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _rot_axis(axis: Vec3, angle: float) -> Mat3:
    c = math.cos(angle)
    s = math.sin(angle)
    if axis == (1.0, 0.0, 0.0):
        return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))
    if axis == (0.0, 1.0, 0.0):
        return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def rpy_to_quat(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    """Convert intrinsic ZYX (extrinsic XYZ roll-pitch-yaw) angles to unit xyzw quaternion."""
    cr, sr = math.cos(0.5 * roll), math.sin(0.5 * roll)
    cp, sp = math.cos(0.5 * pitch), math.sin(0.5 * pitch)
    cy, sy = math.cos(0.5 * yaw), math.sin(0.5 * yaw)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return (qx, qy, qz, qw)


def quat_to_mat3(qx: float, qy: float, qz: float, qw: float) -> Mat3:
    """Convert xyzw quaternion to 3x3 rotation matrix (auto-normalized)."""
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-12 or not math.isfinite(n):
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)),
    )


def rpy_to_mat3(roll: float, pitch: float, yaw: float) -> Mat3:
    """Intrinsic ZYX (extrinsic XYZ roll-pitch-yaw) rotation matrix."""
    return _mat_mul(_mat_mul(_rot_axis((0.0, 0.0, 1.0), yaw), _rot_axis((0.0, 1.0, 0.0), pitch)), _rot_axis((1.0, 0.0, 0.0), roll))


def mat3_to_rpy(r: Mat3) -> Vec3:
    """Extract (roll, pitch, yaw) from a 3x3 rotation matrix."""
    sy = max(-1.0, min(1.0, -r[2][0]))
    pitch = math.asin(sy)
    if abs(abs(sy) - 1.0) > 1e-6:
        roll = math.atan2(r[2][1], r[2][2])
        yaw = math.atan2(r[1][0], r[0][0])
    else:
        roll = math.atan2(-r[1][2], r[1][1])
        yaw = 0.0
    return (roll, pitch, yaw)


def _orientation_error(r_cur: Mat3, r_des: Mat3) -> Vec3:
    """SO(3) logarithm rotation error vector in pelvis frame mapping r_cur -> r_des (singularity-free at pi)."""
    r_err = _mat_mul(r_des, _mat_transpose(r_cur))
    trace = max(-1.0, min(3.0, r_err[0][0] + r_err[1][1] + r_err[2][2]))
    cos_theta = max(-1.0, min(1.0, 0.5 * (trace - 1.0)))
    theta = math.acos(cos_theta)
    if theta < 1e-6:
        return (
            0.5 * (r_err[2][1] - r_err[1][2]),
            0.5 * (r_err[0][2] - r_err[2][0]),
            0.5 * (r_err[1][0] - r_err[0][1]),
        )
    if cos_theta < -0.999:
        # Near pi: skew-symmetric part vanishes; recover unit rotation axis from diagonal of R_err
        ax = math.sqrt(max(0.0, 0.5 * (r_err[0][0] + 1.0)))
        ay = math.sqrt(max(0.0, 0.5 * (r_err[1][1] + 1.0)))
        az = math.sqrt(max(0.0, 0.5 * (r_err[2][2] + 1.0)))
        if ax >= ay and ax >= az:
            if r_err[0][1] + r_err[1][0] < 0.0:
                ay = -ay
            if r_err[0][2] + r_err[2][0] < 0.0:
                az = -az
        elif ay >= ax and ay >= az:
            if r_err[0][1] + r_err[1][0] < 0.0:
                ax = -ax
            if r_err[1][2] + r_err[2][1] < 0.0:
                az = -az
        else:
            if r_err[0][2] + r_err[2][0] < 0.0:
                ax = -ax
            if r_err[1][2] + r_err[2][1] < 0.0:
                ay = -ay
        n = math.sqrt(ax * ax + ay * ay + az * az)
        if n < 1e-9:
            return (theta, 0.0, 0.0)
        return (theta * ax / n, theta * ay / n, theta * az / n)
    sin_theta = math.sin(theta)
    scale = theta / (2.0 * sin_theta)
    return (
        scale * (r_err[2][1] - r_err[1][2]),
        scale * (r_err[0][2] - r_err[2][0]),
        scale * (r_err[1][0] - r_err[0][1]),
    )


def _solve_linear_6x6(a_in: List[List[float]], b_in: List[float]) -> List[float]:
    """Gauss-Jordan elimination with partial pivoting for a 6x6 SPD damped system."""
    n = len(b_in)
    aug = [a_in[i][:] + [b_in[i]] for i in range(n)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(aug[r][col]))
        if abs(aug[piv][col]) < 1e-12:
            continue
        if piv != col:
            aug[col], aug[piv] = aug[piv], aug[col]
        diag = aug[col][col]
        inv_d = 1.0 / diag
        for j in range(col, n + 1):
            aug[col][j] *= inv_d
        for r in range(n):
            if r != col and aug[r][col] != 0.0:
                factor = aug[r][col]
                for j in range(col, n + 1):
                    aug[r][j] -= factor * aug[col][j]
    return [aug[i][n] for i in range(n)]


def fk_arm_chain(
    side: str,
    q7: Sequence[float],
    waist_rpy: Vec3 = (0.0, 0.0, 0.0),
) -> Tuple[Vec3, Mat3, List[Vec3], List[Vec3]]:
    """Forward kinematics for one G1 7-DoF arm in pelvis frame.

    Returns:
      (ee_pos, ee_rot, joint_origins[7], joint_axes_world[7])
    """
    if side not in ("left", "right"):
        raise ValueError(f"side must be 'left' or 'right', got {side!r}")
    if len(q7) != 7:
        raise ValueError(f"Expected 7 arm joint angles, got {len(q7)}")

    # Waist yaw (Z) -> roll (X) -> pitch (Y)
    r_torso = _mat_mul(
        _mat_mul(_rot_axis((0.0, 0.0, 1.0), waist_rpy[2]), _rot_axis((1.0, 0.0, 0.0), waist_rpy[0])),
        _rot_axis((0.0, 1.0, 0.0), waist_rpy[1]),
    )
    sign = 1.0 if side == "left" else -1.0
    p: Vec3 = _mat_vec(r_torso, (0.0, sign * SHOULDER_Y, SHOULDER_Z))
    r: Mat3 = r_torso

    # Link translations applied AFTER each joint rotation (matches examples/g1_29dof_upperbody.xml):
    # j0 (shoulder_pitch): 0
    # j1 (shoulder_roll):  0
    # j2 (shoulder_yaw):   (0, 0, -UPPER_ARM_LEN) to elbow
    # j3 (elbow):          (+FOREARM_LEN, 0, 0) to wrist
    # j4 (wrist_roll):     0
    # j5 (wrist_pitch):    0
    # j6 (wrist_yaw):      (+WRIST_LEN, 0, 0) to ee site
    link_offsets: Tuple[Vec3, ...] = (
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, -UPPER_ARM_LEN),
        (FOREARM_LEN, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
        (WRIST_LEN, 0.0, 0.0),
    )

    origins: List[Vec3] = []
    axes_world: List[Vec3] = []
    for i in range(7):
        origins.append(p)
        axes_world.append(_mat_vec(r, ARM_AXES[i]))
        r = _mat_mul(r, _rot_axis(ARM_AXES[i], float(q7[i])))
        off = link_offsets[i]
        if off != (0.0, 0.0, 0.0):
            p = _vec_add(p, _mat_vec(r, off))

    return p, r, origins, axes_world


def fk_arm_links(
    side: str,
    q7: Sequence[float],
    waist_rpy: Vec3 = (0.0, 0.0, 0.0),
) -> Dict[str, List[float]]:
    """Return key 3D joint positions (shoulder, elbow, wrist, ee) in pelvis frame for visualization."""
    ee_pos, _, origins, _ = fk_arm_chain(side, q7, waist_rpy=waist_rpy)
    return {
        "shoulder": [round(v, 4) for v in origins[0]],
        "elbow": [round(v, 4) for v in origins[3]],
        "wrist": [round(v, 4) for v in origins[4]],
        "ee": [round(v, 4) for v in ee_pos],
    }


@dataclass(frozen=True)
class ArmIKResult:
    side: str
    q: Tuple[float, ...]
    ee_pos: Vec3
    ee_rpy: Vec3
    pos_err_m: float
    ori_err_rad: float
    iterations: int
    converged: bool


class G1DualArmRetargeter:
    """7-DoF dual-arm DLS IK solver producing URDF-clamped Unitree G1 29-DoF joint targets."""

    def __init__(
        self,
        urdf_limits: Optional[UrdfLimitTable] = None,
        safety_scale: str = "0.90",
        damping: float = 0.025,
        max_iters: int = 45,
        ori_weight: float = 0.45,
        nullspace_gain: float = 0.06,
    ) -> None:
        self.urdf_limits = urdf_limits or parse_urdf_limits_xml(
            DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML, safety_scale=safety_scale
        )
        self.damping = float(damping)
        self.max_iters = int(max_iters)
        self.ori_weight = float(ori_weight)
        self.nullspace_gain = float(nullspace_gain)

        self._left_bounds = self._extract_arm_bounds(LEFT_ARM_JOINTS)
        self._right_bounds = self._extract_arm_bounds(RIGHT_ARM_JOINTS)
        self._waist_bounds = self._extract_arm_bounds(WAIST_JOINTS)

    def _extract_arm_bounds(self, names: Tuple[str, ...]) -> Tuple[Tuple[float, float], ...]:
        out: List[Tuple[float, float]] = []
        for jname in names:
            jlim = self.urdf_limits.joints[jname]
            lo = float(jlim.soft_lower) if jlim.soft_lower is not None else -3.14
            hi = float(jlim.soft_upper) if jlim.soft_upper is not None else 3.14
            out.append((lo, hi))
        return tuple(out)

    def solve_arm(
        self,
        side: str,
        target: Pose6D,
        q_init: Optional[Sequence[float]] = None,
        waist_rpy: Vec3 = (0.0, 0.0, 0.0),
    ) -> ArmIKResult:
        """Solve 7-DoF arm IK via damped least squares with soft-limit projection and null-space posture."""
        bounds = self._left_bounds if side == "left" else self._right_bounds
        q_nom = NEUTRAL_LEFT_ARM if side == "left" else NEUTRAL_RIGHT_ARM
        q = [
            max(bounds[i][0], min(bounds[i][1], float(q_init[i] if q_init is not None else q_nom[i])))
            for i in range(7)
        ]

        p_des: Vec3 = (float(target.x), float(target.y), float(target.z))
        r_des: Mat3 = quat_to_mat3(float(target.qx), float(target.qy), float(target.qz), float(target.qw))

        lam2 = self.damping * self.damping
        pos_err_m = 1e9
        ori_err_rad = 1e9
        converged = False
        iters = 0

        for it in range(1, self.max_iters + 1):
            iters = it
            p_cur, r_cur, origins, axes_w = fk_arm_chain(side, q, waist_rpy=waist_rpy)
            e_p = _vec_sub(p_des, p_cur)
            e_o = _orientation_error(r_cur, r_des)
            pos_err_m = math.sqrt(e_p[0] ** 2 + e_p[1] ** 2 + e_p[2] ** 2)
            ori_err_rad = math.sqrt(e_o[0] ** 2 + e_o[1] ** 2 + e_o[2] ** 2)

            if pos_err_m < 0.0005 and ori_err_rad < 0.01:
                converged = True
                break

            # Build 6x7 weighted geometric Jacobian J and 6x1 error vector e
            w_o = self.ori_weight
            e6 = [e_p[0], e_p[1], e_p[2], w_o * e_o[0], w_o * e_o[1], w_o * e_o[2]]
            J = [[0.0] * 7 for _ in range(6)]
            for j in range(7):
                dp = _cross(axes_w[j], _vec_sub(p_cur, origins[j]))
                ax = axes_w[j]
                J[0][j], J[1][j], J[2][j] = dp[0], dp[1], dp[2]
                J[3][j], J[4][j], J[5][j] = w_o * ax[0], w_o * ax[1], w_o * ax[2]

            # A = J * J^T + lam^2 * I  (6x6)
            A = [[0.0] * 6 for _ in range(6)]
            for r_i in range(6):
                for c_i in range(6):
                    s = 0.0
                    for k in range(7):
                        s += J[r_i][k] * J[c_i][k]
                    if r_i == c_i:
                        s += lam2
                    A[r_i][c_i] = s

            y6 = _solve_linear_6x6(A, e6)

            # True nullspace projection: dq_null = (I - J^+ J) * k_null * (q_nom - q)
            q_bias = [self.nullspace_gain * (q_nom[j] - q[j]) for j in range(7)]
            jb = [sum(J[r_i][j] * q_bias[j] for j in range(7)) for r_i in range(6)]
            y_null = _solve_linear_6x6(A, jb)

            dq = [0.0] * 7
            max_step = 0.0
            for j in range(7):
                primary = 0.0
                proj = 0.0
                for r_i in range(6):
                    primary += J[r_i][j] * y6[r_i]
                    proj += J[r_i][j] * y_null[r_i]
                step = primary + (q_bias[j] - proj)
                dq[j] = step
                if abs(step) > max_step:
                    max_step = abs(step)

            # Limit single-iteration joint step for numerical stability
            scale = 0.35 / max_step if max_step > 0.35 else 1.0
            for j in range(7):
                q[j] = max(bounds[j][0], min(bounds[j][1], q[j] + scale * dq[j]))

        p_fin, r_fin, _, _ = fk_arm_chain(side, q, waist_rpy=waist_rpy)
        e_p = _vec_sub(p_des, p_fin)
        e_o = _orientation_error(r_fin, r_des)
        pos_err_m = math.sqrt(e_p[0] ** 2 + e_p[1] ** 2 + e_p[2] ** 2)
        ori_err_rad = math.sqrt(e_o[0] ** 2 + e_o[1] ** 2 + e_o[2] ** 2)
        if pos_err_m < 0.0005 and ori_err_rad < 0.01:
            converged = True

        return ArmIKResult(
            side=side,
            q=tuple(q),
            ee_pos=p_fin,
            ee_rpy=mat3_to_rpy(r_fin),
            pos_err_m=pos_err_m,
            ori_err_rad=ori_err_rad,
            iterations=iters,
            converged=converged,
        )

    def default_29dof_targets(self) -> Dict[str, float]:
        """Return safe neutral standing 29-DoF joint targets within 0.90x soft limits."""
        out: Dict[str, float] = {}
        for jname in G1_29DOF_JOINT_NAMES:
            jlim = self.urdf_limits.joints[jname]
            out[jname] = float(jlim.neutral_position())
        for jname, val in zip(LEFT_ARM_JOINTS, NEUTRAL_LEFT_ARM):
            out[jname] = val
        for jname, val in zip(RIGHT_ARM_JOINTS, NEUTRAL_RIGHT_ARM):
            out[jname] = val
        # Clamp once via exact UrdfLimitTable so every neutral target is guaranteed inside 0.90x
        return self.urdf_limits.clamp_joint_targets(out)["clamped_positions"]

    def solve_dual_arm(
        self,
        left_target: Pose6D,
        right_target: Pose6D,
        waist_yaw: float = 0.0,
        prev_positions: Optional[Mapping[str, Any]] = None,
        dt_s: Optional[float] = None,
    ) -> Dict[str, Any]:
        """Solve dual-arm 7-DoF IK and clamp full 29-DoF targets through UrdfLimitTable."""
        if not is_finite_number(waist_yaw):
            raise InputValidationError("INVALID_WAIST", "waist_yaw must be finite.")
        t0 = time.perf_counter()

        wy_lo, wy_hi = self._waist_bounds[0]
        wy = max(wy_lo, min(wy_hi, float(waist_yaw)))
        waist_rpy = (0.0, 0.0, wy)

        q_init_l = [float(prev_positions[n]) for n in LEFT_ARM_JOINTS] if prev_positions else None
        q_init_r = [float(prev_positions[n]) for n in RIGHT_ARM_JOINTS] if prev_positions else None

        res_l = self.solve_arm("left", left_target, q_init=q_init_l, waist_rpy=waist_rpy)
        res_r = self.solve_arm("right", right_target, q_init=q_init_r, waist_rpy=waist_rpy)

        raw_targets = self.default_29dof_targets()
        raw_targets["waist_yaw_joint"] = wy
        for jname, val in zip(LEFT_ARM_JOINTS, res_l.q):
            raw_targets[jname] = val
        for jname, val in zip(RIGHT_ARM_JOINTS, res_r.q):
            raw_targets[jname] = val

        clamp_res = self.urdf_limits.clamp_joint_targets(
            raw_targets,
            prev_positions=prev_positions,
            dt_s=dt_s,
        )
        clamped = clamp_res["clamped_positions"]
        solve_ms = (time.perf_counter() - t0) * 1000.0

        # Recompute exact FK and post-clamp errors on the URDF-clamped joint angles
        q_l_clamped = [clamped[n] for n in LEFT_ARM_JOINTS]
        q_r_clamped = [clamped[n] for n in RIGHT_ARM_JOINTS]
        wy_clamped = clamped["waist_yaw_joint"]
        wrpy_clamped = (clamped["waist_roll_joint"], clamped["waist_pitch_joint"], wy_clamped)
        l_links = fk_arm_links("left", q_l_clamped, waist_rpy=wrpy_clamped)
        r_links = fk_arm_links("right", q_r_clamped, waist_rpy=wrpy_clamped)

        p_l_cl, r_l_cl, _, _ = fk_arm_chain("left", q_l_clamped, waist_rpy=wrpy_clamped)
        p_r_cl, r_r_cl, _, _ = fk_arm_chain("right", q_r_clamped, waist_rpy=wrpy_clamped)
        ep_l = _vec_sub((float(left_target.x), float(left_target.y), float(left_target.z)), p_l_cl)
        ep_r = _vec_sub((float(right_target.x), float(right_target.y), float(right_target.z)), p_r_cl)
        eo_l = _orientation_error(
            r_l_cl, quat_to_mat3(float(left_target.qx), float(left_target.qy), float(left_target.qz), float(left_target.qw))
        )
        eo_r = _orientation_error(
            r_r_cl, quat_to_mat3(float(right_target.qx), float(right_target.qy), float(right_target.qz), float(right_target.qw))
        )
        l_pos_err = math.sqrt(ep_l[0] ** 2 + ep_l[1] ** 2 + ep_l[2] ** 2)
        r_pos_err = math.sqrt(ep_r[0] ** 2 + ep_r[1] ** 2 + ep_r[2] ** 2)
        l_ori_err = math.sqrt(eo_l[0] ** 2 + eo_l[1] ** 2 + eo_l[2] ** 2)
        r_ori_err = math.sqrt(eo_r[0] ** 2 + eo_r[1] ** 2 + eo_r[2] ** 2)

        return {
            "joint_targets": clamped,
            "joint_targets_exact": clamp_res["clamped_exact"],
            "clamped_events": clamp_res["clamped_events"],
            "left_fk": l_links,
            "right_fk": r_links,
            "metrics": {
                "left_pos_err_mm": round(l_pos_err * 1000.0, 2),
                "right_pos_err_mm": round(r_pos_err * 1000.0, 2),
                "left_ori_err_rad": round(l_ori_err, 4),
                "right_ori_err_rad": round(r_ori_err, 4),
                "left_converged": bool(l_pos_err < 0.002 and l_ori_err < 0.02),
                "right_converged": bool(r_pos_err < 0.002 and r_ori_err < 0.02),
                "left_iters": res_l.iterations,
                "right_iters": res_r.iterations,
                "solve_ms": round(solve_ms, 3),
            },
        }
