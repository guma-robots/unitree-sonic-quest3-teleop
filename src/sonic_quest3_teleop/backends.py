"""Pluggable teleoperation execution backends: SimBackend, MujocoBackend, and Sdk2ArmBackend."""

from __future__ import annotations

import math
import time
from abc import ABC, abstractmethod
from pathlib import Path
from typing import Any, Dict, Mapping, Optional

from .ik_retargeter import (
    G1_29DOF_JOINT_NAMES,
    G1_ARM_SDK_WEIGHT_INDEX,
    G1_JOINT_INDEX,
    LEFT_ARM_JOINTS,
    RIGHT_ARM_JOINTS,
    UPPER_BODY_JOINTS,
    fk_arm_links,
)
from .io_safety import InputValidationError, is_finite_number


def default_g1_mjcf_path() -> Path:
    """Resolve bundled self-contained Unitree G1 29-DoF MuJoCo MJCF model."""
    pkg_data = Path(__file__).resolve().parent / "data" / "g1_29dof_upperbody.xml"
    if pkg_data.is_file():
        return pkg_data
    pkg_root = Path(__file__).resolve().parents[2]
    candidate = pkg_root / "examples" / "g1_29dof_upperbody.xml"
    if candidate.is_file():
        return candidate
    raise FileNotFoundError(f"Bundled G1 MJCF model not found at {pkg_data} or {candidate}")


class TeleopBackend(ABC):
    name: str = "base"

    @abstractmethod
    def connect(self) -> None:
        ...

    @abstractmethod
    def apply_targets(self, joint_targets: Mapping[str, float], active: bool, dt_s: float) -> Dict[str, Any]:
        ...

    @abstractmethod
    def damping_estop(self) -> Dict[str, Any]:
        ...

    @abstractmethod
    def read_state(self) -> Dict[str, Any]:
        ...

    @abstractmethod
    def close(self) -> None:
        ...


class SimBackend(TeleopBackend):
    """Pure-Python 29-DoF PD-damped kinematic simulator (runs anywhere with zero external deps)."""

    name = "sim"

    def __init__(self, initial_positions: Optional[Mapping[str, float]] = None, kp: float = 35.0, kd: float = 8.0) -> None:
        self.kp = float(kp)
        self.kd = float(kd)
        self.q: Dict[str, float] = {n: float(initial_positions.get(n, 0.0)) if initial_positions else 0.0 for n in G1_29DOF_JOINT_NAMES}
        self.dq: Dict[str, float] = {n: 0.0 for n in G1_29DOF_JOINT_NAMES}
        self.arm_sdk_weight: float = 0.0
        self.damping_active: bool = False
        self.steps: int = 0
        self._connected: bool = False

    def connect(self) -> None:
        self._connected = True

    def apply_targets(self, joint_targets: Mapping[str, float], active: bool, dt_s: float) -> Dict[str, Any]:
        dt = max(0.002, min(0.1, float(dt_s)))
        self.damping_active = False
        if active:
            self.arm_sdk_weight = min(1.0, self.arm_sdk_weight + 0.5 * dt)
            alpha = min(1.0, self.kp * dt / (1.0 + self.kd * dt))
            for n in G1_29DOF_JOINT_NAMES:
                q_des = float(joint_targets.get(n, self.q[n]))
                q_next = self.q[n] + alpha * (q_des - self.q[n])
                self.dq[n] = (q_next - self.q[n]) / dt
                self.q[n] = q_next
        else:
            for n in G1_29DOF_JOINT_NAMES:
                self.dq[n] *= 0.5
        self.steps += 1
        return self.read_state()

    def damping_estop(self) -> Dict[str, Any]:
        self.damping_active = True
        self.arm_sdk_weight = 0.0
        for n in G1_29DOF_JOINT_NAMES:
            self.dq[n] = 0.0
        return self.read_state()

    def read_state(self) -> Dict[str, Any]:
        wrpy = (self.q["waist_roll_joint"], self.q["waist_pitch_joint"], self.q["waist_yaw_joint"])
        l_fk = fk_arm_links("left", [self.q[n] for n in LEFT_ARM_JOINTS], waist_rpy=wrpy)
        r_fk = fk_arm_links("right", [self.q[n] for n in RIGHT_ARM_JOINTS], waist_rpy=wrpy)
        return {
            "backend": self.name,
            "connected": self._connected,
            "steps": self.steps,
            "damping_active": self.damping_active,
            "arm_sdk_weight": round(self.arm_sdk_weight, 3),
            "joint_positions": {k: round(v, 5) for k, v in self.q.items()},
            "joint_velocities": {k: round(v, 5) for k, v in self.dq.items()},
            "left_fk": l_fk,
            "right_fk": r_fk,
        }

    def close(self) -> None:
        self.damping_estop()
        self._connected = False


class MujocoBackend(TeleopBackend):
    """Real MuJoCo physics backend driving a Unitree G1 29-DoF MJCF model at 500 Hz."""

    name = "mujoco"

    def __init__(
        self,
        mjcf_path: Optional[Path] = None,
        headless: bool = True,
        kp_arm: float = 60.0,
        kd_arm: float = 2.5,
        kp_body: float = 120.0,
        kd_body: float = 6.0,
    ) -> None:
        self.mjcf_path = Path(mjcf_path) if mjcf_path is not None else default_g1_mjcf_path()
        self.headless = bool(headless)
        self.kp_arm = float(kp_arm)
        self.kd_arm = float(kd_arm)
        self.kp_body = float(kp_body)
        self.kd_body = float(kd_body)
        self._mujoco: Any = None
        self._model: Any = None
        self._data: Any = None
        self._viewer: Any = None
        self._joint_qpos_adr: Dict[str, int] = {}
        self._joint_dof_adr: Dict[str, int] = {}
        self._actuator_idx: Dict[str, int] = {}
        self._ee_left_id: int = -1
        self._ee_right_id: int = -1
        self._pelvis_id: int = -1
        self.damping_active: bool = False
        self.steps: int = 0
        self._connected: bool = False

    def connect(self) -> None:
        try:
            import mujoco  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "MuJoCo backend requires the optional 'mujoco' package. Install it with: pip install mujoco"
            ) from exc

        if not self.mjcf_path.is_file():
            raise FileNotFoundError(f"MJCF file not found: {self.mjcf_path}")

        self._mujoco = mujoco
        self._model = mujoco.MjModel.from_xml_path(str(self.mjcf_path))
        self._data = mujoco.MjData(self._model)

        for jname in G1_29DOF_JOINT_NAMES:
            jid = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_JOINT, jname)
            if jid >= 0:
                self._joint_qpos_adr[jname] = int(self._model.jnt_qposadr[jid])
                self._joint_dof_adr[jname] = int(self._model.jnt_dofadr[jid])
            aid = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_ACTUATOR, jname)
            if aid >= 0:
                self._actuator_idx[jname] = int(aid)

        missing_joints = [n for n in UPPER_BODY_JOINTS if n not in self._joint_qpos_adr]
        missing_actuators = [n for n in UPPER_BODY_JOINTS if n not in self._actuator_idx]
        if missing_joints or missing_actuators:
            raise InputValidationError(
                "INCOMPLETE_MJCF_MODEL",
                f"MJCF missing required G1 upper-body joints={missing_joints} or actuators={missing_actuators}.",
            )

        self._ee_left_id = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_SITE, "ee_left")
        self._ee_right_id = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_SITE, "ee_right")
        self._pelvis_id = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_BODY, "pelvis")

        mujoco.mj_forward(self._model, self._data)

        if not self.headless:
            try:
                import mujoco.viewer  # type: ignore
                self._viewer = mujoco.viewer.launch_passive(self._model, self._data)
            except Exception:
                self._viewer = None
        self._connected = True

    def _step_pd(self, joint_targets: Optional[Mapping[str, float]], damping_only: bool, dt_s: float) -> None:
        sim_dt = float(self._model.opt.timestep)
        substeps = max(1, min(100, int(round(float(dt_s) / sim_dt))))
        arm_set = set(LEFT_ARM_JOINTS) | set(RIGHT_ARM_JOINTS)
        for _ in range(substeps):
            for jname, aid in self._actuator_idx.items():
                q_adr = self._joint_qpos_adr[jname]
                v_adr = self._joint_dof_adr[jname]
                q_cur = float(self._data.qpos[q_adr])
                dq_cur = float(self._data.qvel[v_adr])
                if damping_only or joint_targets is None:
                    tau = -8.0 * dq_cur
                else:
                    q_des = float(joint_targets.get(jname, q_cur))
                    kp = self.kp_arm if jname in arm_set else self.kp_body
                    kd = self.kd_arm if jname in arm_set else self.kd_body
                    tau = kp * (q_des - q_cur) - kd * dq_cur
                lo = float(self._model.actuator_ctrlrange[aid][0])
                hi = float(self._model.actuator_ctrlrange[aid][1])
                if hi > lo:
                    tau = max(lo, min(hi, tau))
                self._data.ctrl[aid] = tau
            self._mujoco.mj_step(self._model, self._data)
        # Refresh forward kinematics so site_xpos and xmat match post-step qpos with zero 1-step lag
        self._mujoco.mj_kinematics(self._model, self._data)
        if self._viewer is not None and self._viewer.is_running():
            self._viewer.sync()
        self.steps += substeps

    def apply_targets(self, joint_targets: Mapping[str, float], active: bool, dt_s: float) -> Dict[str, Any]:
        if not self._connected:
            raise RuntimeError("MujocoBackend is not connected.")
        self.damping_active = not active
        self._step_pd(joint_targets if active else None, damping_only=not active, dt_s=dt_s)
        return self.read_state()

    def damping_estop(self) -> Dict[str, Any]:
        if not self._connected:
            return {"backend": self.name, "connected": False, "damping_active": True}
        self.damping_active = True
        self._step_pd(None, damping_only=True, dt_s=0.02)
        return self.read_state()

    def read_state(self) -> Dict[str, Any]:
        q = {n: round(float(self._data.qpos[adr]), 5) for n, adr in self._joint_qpos_adr.items()}
        dq = {n: round(float(self._data.qvel[adr]), 5) for n, adr in self._joint_dof_adr.items()}
        wrpy = (q.get("waist_roll_joint", 0.0), q.get("waist_pitch_joint", 0.0), q.get("waist_yaw_joint", 0.0))
        l_fk = fk_arm_links("left", [q.get(n, 0.0) for n in LEFT_ARM_JOINTS], waist_rpy=wrpy)
        r_fk = fk_arm_links("right", [q.get(n, 0.0) for n in RIGHT_ARM_JOINTS], waist_rpy=wrpy)

        mj_sites: Dict[str, Any] = {}
        if self._pelvis_id >= 0:
            pelvis_pos = [float(v) for v in self._data.xpos[self._pelvis_id]]
            rmat = [float(v) for v in self._data.xmat[self._pelvis_id]]
            # Inverse pelvis rotation R_pelvis^T to transform world delta into pelvis frame
            def _world_to_pelvis(world_pt: Any) -> list[float]:
                dx = float(world_pt[0]) - pelvis_pos[0]
                dy = float(world_pt[1]) - pelvis_pos[1]
                dz = float(world_pt[2]) - pelvis_pos[2]
                return [
                    round(rmat[0] * dx + rmat[3] * dy + rmat[6] * dz, 4),
                    round(rmat[1] * dx + rmat[4] * dy + rmat[7] * dz, 4),
                    round(rmat[2] * dx + rmat[5] * dy + rmat[8] * dz, 4),
                ]
        else:
            def _world_to_pelvis(world_pt: Any) -> list[float]:
                return [round(float(world_pt[i]), 4) for i in range(3)]

        if self._ee_left_id >= 0:
            mj_sites["ee_left_pelvis"] = _world_to_pelvis(self._data.site_xpos[self._ee_left_id])
        if self._ee_right_id >= 0:
            mj_sites["ee_right_pelvis"] = _world_to_pelvis(self._data.site_xpos[self._ee_right_id])

        return {
            "backend": self.name,
            "mujoco_version": getattr(self._mujoco, "__version__", "unknown"),
            "mjcf": str(self.mjcf_path.name),
            "connected": self._connected,
            "sim_time_s": round(float(self._data.time), 4),
            "steps": self.steps,
            "damping_active": self.damping_active,
            "joint_positions": q,
            "joint_velocities": dq,
            "left_fk": l_fk,
            "right_fk": r_fk,
            "mujoco_sites": mj_sites,
        }

    def close(self) -> None:
        if self._viewer is not None:
            try:
                self._viewer.close()
            except Exception:
                pass
            self._viewer = None
        self._connected = False


class Sdk2ArmBackend(TeleopBackend):
    """Real Unitree G1 29-DoF rt/arm_sdk publisher backed by official unitree_sdk2_python.

    Enforces:
      - Explicit --i-have-hardware-estop opt-in before publishing any live DDS packets
      - Smooth rt/arm_sdk enable weight ramp on motor_cmd[29].q (<= weight_rate per second)
      - Official G1JointIndex mapping (waist 12..14, left arm 15..21, right arm 22..28, weight 29)
      - Unconditional zero-weight damping E-stop on fault or shutdown
    """

    name = "sdk2"

    def __init__(
        self,
        interface: str = "eth0",
        domain_id: int = 0,
        i_have_hardware_estop: bool = False,
        kp: float = 60.0,
        kd: float = 1.5,
        weight_rate: float = 0.2,
        low_state_timeout_s: float = 0.5,
        sdk2_adapter: Optional[Any] = None,
    ) -> None:
        if i_have_hardware_estop is not True:
            raise InputValidationError(
                "HARDWARE_ESTOP_REQUIRED",
                "Sdk2ArmBackend refuses to publish live rt/arm_sdk commands without explicit --i-have-hardware-estop.",
            )
        if not isinstance(interface, str) or not interface.strip():
            raise InputValidationError("INVALID_INTERFACE", "Network interface must be a non-empty string.")
        if not is_finite_number(kp) or float(kp) < 0.0:
            raise InputValidationError("INVALID_GAINS", "kp must be finite and >= 0.")
        if not is_finite_number(kd) or float(kd) < 0.0:
            raise InputValidationError("INVALID_GAINS", "kd must be finite and >= 0.")
        if not is_finite_number(weight_rate) or float(weight_rate) <= 0.0 or float(weight_rate) > 1.0:
            raise InputValidationError("INVALID_WEIGHT_RATE", "weight_rate must be in (0, 1.0].")
        self.interface = interface.strip()
        self.domain_id = int(domain_id)
        self.kp = float(kp)
        self.kd = float(kd)
        self.weight_rate = float(weight_rate)
        self.low_state_timeout_s = float(low_state_timeout_s)
        self._adapter = sdk2_adapter
        self._pub: Any = None
        self._sub: Any = None
        self._crc: Any = None
        self._low_cmd_factory: Any = None
        self._last_low_state: Any = None
        self._last_low_state_t: Optional[float] = None
        self._seeded_from_low_state: bool = False
        self.arm_sdk_weight: float = 0.0
        self.damping_active: bool = False
        self.arm_sdk_released: bool = True
        self.last_write_confirmed: bool = True
        self.packets_sent: int = 0
        self._connected: bool = False
        self._last_targets: Dict[str, float] = {n: 0.0 for n in G1_29DOF_JOINT_NAMES}

    def connect(self) -> None:
        if self._adapter is not None:
            self._pub = self._adapter.create_publisher("rt/arm_sdk")
            self._sub = self._adapter.create_subscriber("rt/lowstate", self._on_low_state)
            self._crc = self._adapter.crc
            self._low_cmd_factory = self._adapter.low_cmd_factory
            self._connected = True
            return

        try:
            from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber  # type: ignore
            from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_  # type: ignore
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_  # type: ignore
            from unitree_sdk2py.utils.crc import CRC  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "SDK2 backend requires unitree_sdk2_python (cyclonedds==0.10.2). "
                "Install from https://github.com/unitreerobotics/unitree_sdk2_python"
            ) from exc

        ChannelFactoryInitialize(self.domain_id, self.interface)
        self._pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
        self._pub.Init()
        self._sub = ChannelSubscriber("rt/lowstate", LowState_)
        self._sub.Init(self._on_low_state, 10)
        self._crc = CRC()
        self._low_cmd_factory = unitree_hg_msg_dds__LowCmd_
        self._connected = True

    def _on_low_state(self, msg: Any) -> None:
        if msg is None or not hasattr(msg, "motor_state"):
            return
        ms = msg.motor_state
        if len(ms) <= max(G1_JOINT_INDEX[n] for n in UPPER_BODY_JOINTS):
            return
        for jname in UPPER_BODY_JOINTS:
            if not is_finite_number(getattr(ms[G1_JOINT_INDEX[jname]], "q", None)):
                return
        self._last_low_state = msg
        self._last_low_state_t = time.monotonic()

    def _has_fresh_low_state(self) -> bool:
        if self._last_low_state is None or self._last_low_state_t is None:
            return False
        return (time.monotonic() - self._last_low_state_t) <= self.low_state_timeout_s

    def _publish_arm_sdk(self, joint_targets: Mapping[str, float], weight: float, release: bool) -> bool:
        cmd = self._low_cmd_factory()
        cmd.motor_cmd[G1_ARM_SDK_WEIGHT_INDEX].q = float(max(0.0, min(1.0, weight)))
        for jname in UPPER_BODY_JOINTS:
            idx = G1_JOINT_INDEX[jname]
            m = cmd.motor_cmd[idx]
            val = joint_targets.get(jname, self._last_targets[jname])
            if not is_finite_number(val):
                if release:
                    val = 0.0
                else:
                    raise InputValidationError("NON_FINITE_JOINT_TARGET", f"Non-finite joint target for {jname}")
            m.q = float(val)
            m.dq = 0.0
            m.tau = 0.0
            if release:
                m.kp = 0.0
                m.kd = 8.0
            else:
                m.kp = self.kp
                m.kd = self.kd
        cmd.crc = self._crc.Crc(cmd)
        write_res = self._pub.Write(cmd)
        ok = write_res is not False
        self.last_write_confirmed = ok
        if ok:
            self.packets_sent += 1
        return ok

    def apply_targets(self, joint_targets: Mapping[str, float], active: bool, dt_s: float) -> Dict[str, Any]:
        if not self._connected:
            raise RuntimeError("Sdk2ArmBackend is not connected.")
        dt = max(0.002, min(0.1, float(dt_s)))
        if active:
            if not self._has_fresh_low_state():
                self.damping_estop()
                raise RuntimeError(
                    "Sdk2ArmBackend refuses to arm without fresh finite rt/lowstate robot feedback."
                )
            if not self._seeded_from_low_state:
                ms = self._last_low_state.motor_state
                for jname in UPPER_BODY_JOINTS:
                    self._last_targets[jname] = float(ms[G1_JOINT_INDEX[jname]].q)
                self._seeded_from_low_state = True
            validated: Dict[str, float] = {}
            for jname in UPPER_BODY_JOINTS:
                if jname in joint_targets:
                    raw_val = joint_targets[jname]
                    if not is_finite_number(raw_val):
                        raise InputValidationError("NON_FINITE_JOINT_TARGET", f"Non-finite joint target for {jname}")
                    validated[jname] = float(raw_val)
            self.damping_active = False
            self.arm_sdk_released = False
            self.arm_sdk_weight = min(1.0, self.arm_sdk_weight + self.weight_rate * dt)
            self._last_targets.update(validated)
            ok = self._publish_arm_sdk(self._last_targets, weight=self.arm_sdk_weight, release=False)
            if not ok:
                self.damping_estop()
                raise RuntimeError("DDS rt/arm_sdk Write() returned False; released arm_sdk control.")
        else:
            # Dead-man release immediately releases arm_sdk override (weight=0) rather than holding active position gains
            self._seeded_from_low_state = False
            self.arm_sdk_weight = 0.0
            self.arm_sdk_released = True
            self._publish_arm_sdk(self._last_targets, weight=0.0, release=True)
        return self.read_state()

    def damping_estop(self) -> Dict[str, Any]:
        """Release rt/arm_sdk override (weight=0, kp=0, kd=8); physical damping still relies on hardware E-stop."""
        self.damping_active = True
        self.arm_sdk_released = True
        self._seeded_from_low_state = False
        self.arm_sdk_weight = 0.0
        if self._connected and self._pub is not None:
            try:
                self._publish_arm_sdk(self._last_targets, weight=0.0, release=True)
            except Exception:
                self.last_write_confirmed = False
        return self.read_state()

    def read_state(self) -> Dict[str, Any]:
        q = dict(self._last_targets)
        if self._last_low_state is not None and hasattr(self._last_low_state, "motor_state"):
            ms = self._last_low_state.motor_state
            for jname, idx in G1_JOINT_INDEX.items():
                if idx < len(ms):
                    q[jname] = float(ms[idx].q)
        wrpy = (q.get("waist_roll_joint", 0.0), q.get("waist_pitch_joint", 0.0), q.get("waist_yaw_joint", 0.0))
        return {
            "backend": self.name,
            "interface": self.interface,
            "domain_id": self.domain_id,
            "connected": self._connected,
            "low_state_fresh": self._has_fresh_low_state(),
            "packets_sent": self.packets_sent,
            "last_write_confirmed": self.last_write_confirmed,
            "arm_sdk_released": self.arm_sdk_released,
            "damping_active": self.damping_active,
            "arm_sdk_weight": round(self.arm_sdk_weight, 4),
            "joint_positions": {k: round(v, 5) for k, v in q.items()},
            "left_fk": fk_arm_links("left", [q[n] for n in LEFT_ARM_JOINTS], waist_rpy=wrpy),
            "right_fk": fk_arm_links("right", [q[n] for n in RIGHT_ARM_JOINTS], waist_rpy=wrpy),
        }

    def close(self) -> None:
        if self._connected:
            self.damping_estop()
            for obj in (self._pub, self._sub):
                if obj is not None and hasattr(obj, "Close"):
                    try:
                        obj.Close()
                    except Exception:
                        pass
        self._connected = False
