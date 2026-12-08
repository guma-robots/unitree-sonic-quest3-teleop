"""Standard URDF XML per-joint limit parser & exact rational 0.90x runtime target clamper.

Zero third-party dependencies: parses standard URDF <robot><joint><limit .../></joint></robot>
using xml.etree.ElementTree after fail-closed DTD/XXE rejection, bounded local I/O (<= 2 MiB),
strict identifier grammar, immutable MappingProxyType storage, exact Decimal -> Fraction
center-contracted soft limits, inward-safe IEEE-754 float delivery, and fail-closed disjoint
position/velocity interval checks.
"""

from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from fractions import Fraction
from pathlib import Path
from types import MappingProxyType
from typing import Any, Dict, List, Mapping, Optional, Tuple

from .io_safety import (
    MAX_ID_LEN,
    MAX_INPUT_BYTES,
    InputValidationError,
    fraction_to_inward_float,
    is_finite_number,
    read_text_bounded,
    to_exact_fraction,
    validate_safety_scale,
)

MAX_URDF_ELEMENTS = 10000
MAX_URDF_JOINTS = 256
SUPPORTED_JOINT_TYPES = frozenset({"revolute", "prismatic", "continuous", "fixed", "floating", "planar"})
ACTUATED_BOUNDED_TYPES = frozenset({"revolute", "prismatic"})
_FORBIDDEN_XML_DECL_RE = re.compile(r"<!\s*(?:DOCTYPE|ENTITY|ELEMENT|ATTLIST)\b", re.IGNORECASE)
_VALID_IDENTIFIER_RE = re.compile(r"^[A-Za-z0-9_.:-]+$")

DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML = """<?xml version="1.0" encoding="UTF-8"?>
<!-- Synthetic conservative offline QA URDF fixture (unitree_g1_29dof_synthetic) for unitree-sonic-quest3-teleop v1.1.0 -->
<robot name="unitree_g1_29dof_synthetic">
  <link name="pelvis"/>
  <link name="link_00_left_hip_pitch_joint"/>
  <joint name="left_hip_pitch_joint" type="revolute">
    <parent link="pelvis"/>
    <child link="link_00_left_hip_pitch_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.20" upper="2.20" velocity="14.0" effort="88.0"/>
  </joint>
  <link name="link_01_left_hip_roll_joint"/>
  <joint name="left_hip_roll_joint" type="revolute">
    <parent link="link_00_left_hip_pitch_joint"/>
    <child link="link_01_left_hip_roll_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.60" upper="2.40" velocity="14.0" effort="88.0"/>
  </joint>
  <link name="link_02_left_hip_yaw_joint"/>
  <joint name="left_hip_yaw_joint" type="revolute">
    <parent link="link_01_left_hip_roll_joint"/>
    <child link="link_02_left_hip_yaw_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.20" upper="2.20" velocity="14.0" effort="88.0"/>
  </joint>
  <link name="link_03_left_knee_joint"/>
  <joint name="left_knee_joint" type="revolute">
    <parent link="link_02_left_hip_yaw_joint"/>
    <child link="link_03_left_knee_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="0.00" upper="2.40" velocity="12.0" effort="120.0"/>
  </joint>
  <link name="link_04_left_ankle_pitch_joint"/>
  <joint name="left_ankle_pitch_joint" type="revolute">
    <parent link="link_03_left_knee_joint"/>
    <child link="link_04_left_ankle_pitch_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.85" upper="0.52" velocity="10.0" effort="40.0"/>
  </joint>
  <link name="link_05_left_ankle_roll_joint"/>
  <joint name="left_ankle_roll_joint" type="revolute">
    <parent link="link_04_left_ankle_pitch_joint"/>
    <child link="link_05_left_ankle_roll_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.26" upper="0.26" velocity="10.0" effort="40.0"/>
  </joint>
  <link name="link_06_right_hip_pitch_joint"/>
  <joint name="right_hip_pitch_joint" type="revolute">
    <parent link="link_05_left_ankle_roll_joint"/>
    <child link="link_06_right_hip_pitch_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.20" upper="2.20" velocity="14.0" effort="88.0"/>
  </joint>
  <link name="link_07_right_hip_roll_joint"/>
  <joint name="right_hip_roll_joint" type="revolute">
    <parent link="link_06_right_hip_pitch_joint"/>
    <child link="link_07_right_hip_roll_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.40" upper="0.60" velocity="14.0" effort="88.0"/>
  </joint>
  <link name="link_08_right_hip_yaw_joint"/>
  <joint name="right_hip_yaw_joint" type="revolute">
    <parent link="link_07_right_hip_roll_joint"/>
    <child link="link_08_right_hip_yaw_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.20" upper="2.20" velocity="14.0" effort="88.0"/>
  </joint>
  <link name="link_09_right_knee_joint"/>
  <joint name="right_knee_joint" type="revolute">
    <parent link="link_08_right_hip_yaw_joint"/>
    <child link="link_09_right_knee_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="0.00" upper="2.40" velocity="12.0" effort="120.0"/>
  </joint>
  <link name="link_10_right_ankle_pitch_joint"/>
  <joint name="right_ankle_pitch_joint" type="revolute">
    <parent link="link_09_right_knee_joint"/>
    <child link="link_10_right_ankle_pitch_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.85" upper="0.52" velocity="10.0" effort="40.0"/>
  </joint>
  <link name="link_11_right_ankle_roll_joint"/>
  <joint name="right_ankle_roll_joint" type="revolute">
    <parent link="link_10_right_ankle_pitch_joint"/>
    <child link="link_11_right_ankle_roll_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.26" upper="0.26" velocity="10.0" effort="40.0"/>
  </joint>
  <link name="link_12_waist_yaw_joint"/>
  <joint name="waist_yaw_joint" type="revolute">
    <parent link="link_11_right_ankle_roll_joint"/>
    <child link="link_12_waist_yaw_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.20" upper="2.20" velocity="12.0" effort="80.0"/>
  </joint>
  <link name="link_13_waist_roll_joint"/>
  <joint name="waist_roll_joint" type="revolute">
    <parent link="link_12_waist_yaw_joint"/>
    <child link="link_13_waist_roll_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.50" upper="0.50" velocity="10.0" effort="50.0"/>
  </joint>
  <link name="link_14_waist_pitch_joint"/>
  <joint name="waist_pitch_joint" type="revolute">
    <parent link="link_13_waist_roll_joint"/>
    <child link="link_14_waist_pitch_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.50" upper="0.50" velocity="10.0" effort="50.0"/>
  </joint>
  <link name="link_15_left_shoulder_pitch_joint"/>
  <joint name="left_shoulder_pitch_joint" type="revolute">
    <parent link="link_14_waist_pitch_joint"/>
    <child link="link_15_left_shoulder_pitch_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.60" upper="2.20" velocity="12.0" effort="25.0"/>
  </joint>
  <link name="link_16_left_shoulder_roll_joint"/>
  <joint name="left_shoulder_roll_joint" type="revolute">
    <parent link="link_15_left_shoulder_pitch_joint"/>
    <child link="link_16_left_shoulder_roll_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.20" upper="2.20" velocity="12.0" effort="25.0"/>
  </joint>
  <link name="link_17_left_shoulder_yaw_joint"/>
  <joint name="left_shoulder_yaw_joint" type="revolute">
    <parent link="link_16_left_shoulder_roll_joint"/>
    <child link="link_17_left_shoulder_yaw_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.20" upper="2.20" velocity="12.0" effort="25.0"/>
  </joint>
  <link name="link_18_left_elbow_joint"/>
  <joint name="left_elbow_joint" type="revolute">
    <parent link="link_17_left_shoulder_yaw_joint"/>
    <child link="link_18_left_elbow_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.80" upper="1.90" velocity="12.0" effort="25.0"/>
  </joint>
  <link name="link_19_left_wrist_roll_joint"/>
  <joint name="left_wrist_roll_joint" type="revolute">
    <parent link="link_18_left_elbow_joint"/>
    <child link="link_19_left_wrist_roll_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.80" upper="1.80" velocity="12.0" effort="15.0"/>
  </joint>
  <link name="link_20_left_wrist_pitch_joint"/>
  <joint name="left_wrist_pitch_joint" type="revolute">
    <parent link="link_19_left_wrist_roll_joint"/>
    <child link="link_20_left_wrist_pitch_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.20" upper="1.20" velocity="10.0" effort="10.0"/>
  </joint>
  <link name="link_21_left_wrist_yaw_joint"/>
  <joint name="left_wrist_yaw_joint" type="revolute">
    <parent link="link_20_left_wrist_pitch_joint"/>
    <child link="link_21_left_wrist_yaw_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.20" upper="1.20" velocity="10.0" effort="10.0"/>
  </joint>
  <link name="link_22_right_shoulder_pitch_joint"/>
  <joint name="right_shoulder_pitch_joint" type="revolute">
    <parent link="link_21_left_wrist_yaw_joint"/>
    <child link="link_22_right_shoulder_pitch_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.60" upper="2.20" velocity="12.0" effort="25.0"/>
  </joint>
  <link name="link_23_right_shoulder_roll_joint"/>
  <joint name="right_shoulder_roll_joint" type="revolute">
    <parent link="link_22_right_shoulder_pitch_joint"/>
    <child link="link_23_right_shoulder_roll_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.20" upper="0.20" velocity="12.0" effort="25.0"/>
  </joint>
  <link name="link_24_right_shoulder_yaw_joint"/>
  <joint name="right_shoulder_yaw_joint" type="revolute">
    <parent link="link_23_right_shoulder_roll_joint"/>
    <child link="link_24_right_shoulder_yaw_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.20" upper="2.20" velocity="12.0" effort="25.0"/>
  </joint>
  <link name="link_25_right_elbow_joint"/>
  <joint name="right_elbow_joint" type="revolute">
    <parent link="link_24_right_shoulder_yaw_joint"/>
    <child link="link_25_right_elbow_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.80" upper="1.90" velocity="12.0" effort="25.0"/>
  </joint>
  <link name="link_26_right_wrist_roll_joint"/>
  <joint name="right_wrist_roll_joint" type="revolute">
    <parent link="link_25_right_elbow_joint"/>
    <child link="link_26_right_wrist_roll_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.80" upper="1.80" velocity="12.0" effort="15.0"/>
  </joint>
  <link name="link_27_right_wrist_pitch_joint"/>
  <joint name="right_wrist_pitch_joint" type="revolute">
    <parent link="link_26_right_wrist_roll_joint"/>
    <child link="link_27_right_wrist_pitch_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.20" upper="1.20" velocity="10.0" effort="10.0"/>
  </joint>
  <link name="link_28_right_wrist_yaw_joint"/>
  <joint name="right_wrist_yaw_joint" type="revolute">
    <parent link="link_27_right_wrist_pitch_joint"/>
    <child link="link_28_right_wrist_yaw_joint"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.20" upper="1.20" velocity="10.0" effort="10.0"/>
  </joint>
  <link name="imu_link"/>
  <joint name="imu_fixed_joint" type="fixed">
    <parent link="pelvis"/>
    <child link="imu_link"/>
  </joint>
</robot>"""


def _validate_exact_identifier(raw: Any, label: str) -> str:
    if not isinstance(raw, str) or not raw:
        raise InputValidationError("INVALID_URDF", f"URDF {label} must be a non-empty string.")
    if len(raw) > MAX_ID_LEN:
        raise InputValidationError("INVALID_URDF", f"URDF {label} exceeds {MAX_ID_LEN}-character safety cap.")
    try:
        raw.encode("utf-8", errors="strict")
    except UnicodeEncodeError as exc:
        raise InputValidationError("INVALID_UNICODE_SURROGATE", f"URDF {label} contains invalid Unicode.") from exc
    if not _VALID_IDENTIFIER_RE.fullmatch(raw):
        raise InputValidationError(
            "INVALID_URDF",
            f"URDF {label} must match [A-Za-z0-9_.:-]+ (no whitespace or control chars): {raw!r}",
        )
    return raw


def _fraction_to_inward_float(
    val: Fraction,
    lo: Optional[Fraction],
    hi: Optional[Fraction],
    joint_name: str,
) -> Tuple[float, Fraction]:
    """Delegate directly to the shared wire-domain inward float converter."""
    return fraction_to_inward_float(val, lo, hi, joint_name)


@dataclass(frozen=True)
class JointLimit:
    """Exact rational hard and soft limits for one URDF joint."""

    name: str
    joint_type: str
    actuated: bool
    lower: Optional[Fraction]
    upper: Optional[Fraction]
    velocity: Optional[Fraction]
    effort: Optional[Fraction]
    soft_lower: Optional[Fraction]
    soft_upper: Optional[Fraction]
    soft_velocity: Optional[Fraction]
    soft_effort: Optional[Fraction]

    def neutral_position(self) -> Fraction:
        if self.lower is not None and self.upper is not None:
            mid = (self.lower + self.upper) / 2
            _, exact = fraction_to_inward_float(mid, self.soft_lower, self.soft_upper, self.name)
            return exact
        return Fraction(0)

    def to_summary_dict(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "type": self.joint_type,
            "actuated": self.actuated,
            "lower": float(self.lower) if self.lower is not None else None,
            "upper": float(self.upper) if self.upper is not None else None,
            "soft_lower": float(self.soft_lower) if self.soft_lower is not None else None,
            "soft_upper": float(self.soft_upper) if self.soft_upper is not None else None,
            "velocity": float(self.velocity) if self.velocity is not None else None,
            "soft_velocity": float(self.soft_velocity) if self.soft_velocity is not None else None,
            "effort": float(self.effort) if self.effort is not None else None,
            "soft_effort": float(self.soft_effort) if self.soft_effort is not None else None,
        }


@dataclass(frozen=True)
class UrdfLimitTable:
    """Immutable table of URDF per-joint hard and center-contracted soft limits."""

    robot_name: str
    safety_scale: Fraction
    joints: Mapping[str, JointLimit]
    actuated_joint_names: Tuple[str, ...]

    def __post_init__(self) -> None:
        # Unconditionally copy into a private backing dict so caller-owned MappingProxyType cannot mutate limits
        object.__setattr__(self, "joints", MappingProxyType(dict(self.joints)))

    def default_neutral_positions(self) -> Dict[str, Fraction]:
        """Return exact center/neutral baseline positions for all actuated joints."""
        return {name: self.joints[name].neutral_position() for name in self.actuated_joint_names}

    def summary(self) -> Dict[str, Any]:
        return {
            "schema": "guma_urdf_limits/1.1.0",
            "robot_name": self.robot_name,
            "safety_scale": str(self.safety_scale),
            "safety_scale_float": float(self.safety_scale),
            "total_joints": len(self.joints),
            "actuated_joints": len(self.actuated_joint_names),
            "fixed_or_non_actuated_joints": len(self.joints) - len(self.actuated_joint_names),
            "actuated_joint_names": list(self.actuated_joint_names),
        }

    def clamp_joint_targets(
        self,
        targets: Mapping[str, Any],
        prev_positions: Optional[Mapping[str, Any]] = None,
        dt_s: Optional[Any] = None,
    ) -> Dict[str, Any]:
        """Clamp incoming per-joint targets against exact rational soft position & velocity intersection.

        Guarantees:
          - Every delivered float satisfies BOTH [soft_lower, soft_upper] AND [prev - v*dt, prev + v*dt]
          - Fails closed (DISJOINT_LIMIT_ENVELOPE) if position and velocity envelopes do not intersect
          - Fails closed (MISSING_VELOCITY_BASELINE) if prev_positions is supplied without a targeted joint
          - Records the EXACT delivered float (Fraction(f)) as clamped_exact so baselines never drift
        """
        if not isinstance(targets, Mapping):
            raise InputValidationError("INVALID_TARGETS", "Joint targets must be a mapping of joint_name -> target_rad.")

        dt_frac: Optional[Fraction] = None
        if prev_positions is not None:
            if not isinstance(prev_positions, Mapping):
                raise InputValidationError("INVALID_TARGETS", "prev_positions must be a mapping when provided.")
            if dt_s is None:
                raise InputValidationError("INVALID_TARGETS", "dt_s must be provided when prev_positions is set.")
            if isinstance(dt_s, float):
                if not is_finite_number(dt_s):
                    raise InputValidationError("INVALID_TARGETS", "dt_s must be a finite wire-domain number.")
                dt_frac = Fraction(dt_s)
            else:
                dt_frac = to_exact_fraction(dt_s, name="dt_s")
            if dt_frac <= 0:
                raise InputValidationError("INVALID_TARGETS", "dt_s must be strictly positive.")

        clamped_positions: Dict[str, float] = {}
        clamped_exact: Dict[str, Fraction] = {}
        clamped_events: List[Dict[str, Any]] = []

        for raw_name, raw_val in targets.items():
            jname = _validate_exact_identifier(raw_name, "target joint name")
            if jname not in self.joints:
                raise InputValidationError("UNKNOWN_JOINT", f"Target references unknown URDF joint: {jname}")
            jlim = self.joints[jname]
            if not jlim.actuated:
                raise InputValidationError("NON_ACTUATED_JOINT", f"Target references non-actuated joint: {jname}")

            q_req = to_exact_fraction(raw_val, name=f"targets[{jname}]")
            lo_allowed: Optional[Fraction] = jlim.soft_lower
            hi_allowed: Optional[Fraction] = jlim.soft_upper
            pos_clamped = False
            vel_clamped = False
            reasons: List[str] = []

            lo_vel: Optional[Fraction] = None
            hi_vel: Optional[Fraction] = None
            if prev_positions is not None and dt_frac is not None:
                if jname not in prev_positions:
                    raise InputValidationError(
                        "MISSING_VELOCITY_BASELINE",
                        f"Missing previous position baseline for actuated joint '{jname}'.",
                    )
                if jlim.soft_velocity is None:
                    raise InputValidationError(
                        "MISSING_URDF_LIMIT",
                        f"Actuated joint '{jname}' lacks a positive velocity limit.",
                    )
                raw_prev = prev_positions[jname]
                if isinstance(raw_prev, float):
                    if not is_finite_number(raw_prev):
                        raise InputValidationError("INVALID_NUMBER", f"Field 'prev_positions[{jname}]' is outside finite wire domain.")
                    q_prev = Fraction(raw_prev)
                else:
                    q_prev = to_exact_fraction(raw_prev, name=f"prev_positions[{jname}]")
                max_delta = jlim.soft_velocity * dt_frac
                lo_vel = q_prev - max_delta
                hi_vel = q_prev + max_delta
                lo_allowed = lo_vel if lo_allowed is None else max(lo_allowed, lo_vel)
                hi_allowed = hi_vel if hi_allowed is None else min(hi_allowed, hi_vel)

            if lo_allowed is not None and hi_allowed is not None and lo_allowed > hi_allowed:
                raise InputValidationError(
                    "DISJOINT_LIMIT_ENVELOPE",
                    f"Joint '{jname}' position and velocity soft envelopes do not intersect.",
                )

            q_cur = q_req
            if jlim.soft_lower is not None and q_req < jlim.soft_lower:
                pos_clamped = True
                reasons.append("position_soft_lower")
            elif jlim.soft_upper is not None and q_req > jlim.soft_upper:
                pos_clamped = True
                reasons.append("position_soft_upper")

            if lo_allowed is not None and q_cur < lo_allowed:
                q_cur = lo_allowed
                if lo_vel is not None and lo_allowed == lo_vel and (jlim.soft_lower is None or lo_vel > jlim.soft_lower):
                    vel_clamped = True
            if hi_allowed is not None and q_cur > hi_allowed:
                q_cur = hi_allowed
                if hi_vel is not None and hi_allowed == hi_vel and (jlim.soft_upper is None or hi_vel < jlim.soft_upper):
                    vel_clamped = True

            if vel_clamped:
                reasons.append("velocity_soft_limit")

            delivered_f, delivered_exact = _fraction_to_inward_float(q_cur, lo_allowed, hi_allowed, jname)

            if pos_clamped or vel_clamped:
                clamped_events.append({
                    "joint": jname,
                    "requested": float(q_req),
                    "clamped": delivered_f,
                    "reasons": reasons,
                })
            clamped_exact[jname] = delivered_exact
            clamped_positions[jname] = delivered_f

        return {
            "clamped_positions": clamped_positions,
            "clamped_exact": clamped_exact,
            "any_clamped": len(clamped_events) > 0,
            "clamped_count": len(clamped_events),
            "clamped_events": clamped_events,
        }


def parse_urdf_limits_xml(xml_text: str, safety_scale: Any = "0.90") -> UrdfLimitTable:
    """Parse a standard URDF XML string fail-closed into an immutable UrdfLimitTable."""
    if not isinstance(xml_text, str) or not xml_text.strip():
        raise InputValidationError("INVALID_URDF", "URDF XML input must be a non-empty UTF-8 string.")
    try:
        raw_bytes = xml_text.encode("utf-8", errors="strict")
    except UnicodeEncodeError as exc:
        raise InputValidationError("INVALID_UNICODE_SURROGATE", "URDF XML contains invalid Unicode surrogate.") from exc
    if len(raw_bytes) > MAX_INPUT_BYTES:
        raise InputValidationError("FILE_TOO_LARGE", f"URDF XML exceeds {MAX_INPUT_BYTES} byte safety limit.")
    if "\x00" in xml_text:
        raise InputValidationError("BINARY_INPUT_REJECTED", "Binary NUL byte detected in URDF XML.")
    if _FORBIDDEN_XML_DECL_RE.search(xml_text):
        raise InputValidationError(
            "XML_DTD_REJECTED",
            "XML DTD/ENTITY declarations (<!DOCTYPE / <!ENTITY) are rejected fail-closed.",
        )

    scale = validate_safety_scale(safety_scale, name="safety_scale")

    try:
        root = ET.fromstring(xml_text)
    except ET.ParseError as exc:
        raise InputValidationError("INVALID_URDF", f"Malformed URDF XML: {exc}") from exc

    if root.tag != "robot":
        raise InputValidationError("INVALID_URDF", f"URDF root element must be <robot>, got <{root.tag}>.")

    elem_count = sum(1 for _ in root.iter())
    if elem_count > MAX_URDF_ELEMENTS:
        raise InputValidationError("INVALID_URDF", f"URDF XML element count exceeds safety cap ({MAX_URDF_ELEMENTS}).")

    robot_name = _validate_exact_identifier(root.attrib.get("name"), "robot name")
    joints: Dict[str, JointLimit] = {}
    actuated_names: List[str] = []

    for child in root:
        if child.tag != "joint":
            continue
        if len(joints) >= MAX_URDF_JOINTS:
            raise InputValidationError("INVALID_URDF", f"URDF joint count exceeds safety cap ({MAX_URDF_JOINTS}).")

        jname = _validate_exact_identifier(child.attrib.get("name"), "joint name")
        if jname in joints:
            raise InputValidationError("DUPLICATE_JOINT", f"Duplicate URDF joint name rejected: {jname}")

        jtype = child.attrib.get("type")
        if not isinstance(jtype, str) or jtype not in SUPPORTED_JOINT_TYPES:
            raise InputValidationError("INVALID_URDF", f"Joint '{jname}' has unsupported URDF type {jtype!r}.")

        if child.find("mimic") is not None:
            raise InputValidationError(
                "UNSUPPORTED_URDF_MIMIC",
                f"Joint '{jname}' declares <mimic>; coupled mimic constraints are rejected fail-closed.",
            )

        limit_els = child.findall("limit")
        if len(limit_els) > 1:
            raise InputValidationError("DUPLICATE_URDF_LIMIT", f"Joint '{jname}' defines multiple <limit> elements.")
        limit_el = limit_els[0] if limit_els else None

        if jtype in ACTUATED_BOUNDED_TYPES:
            if limit_el is None:
                raise InputValidationError("MISSING_URDF_LIMIT", f"Bounded joint '{jname}' ({jtype}) is missing <limit>.")
            for attr in ("lower", "upper", "velocity", "effort"):
                if attr not in limit_el.attrib:
                    raise InputValidationError("MISSING_URDF_LIMIT", f"Joint '{jname}' <limit> missing required attribute '{attr}'.")
            lower = to_exact_fraction(limit_el.attrib["lower"], name=f"{jname}.lower")
            upper = to_exact_fraction(limit_el.attrib["upper"], name=f"{jname}.upper")
            velocity = to_exact_fraction(limit_el.attrib["velocity"], name=f"{jname}.velocity")
            effort = to_exact_fraction(limit_el.attrib["effort"], name=f"{jname}.effort")
            if lower >= upper:
                raise InputValidationError("INVALID_URDF_LIMIT", f"Joint '{jname}' requires lower < upper.")
            if velocity <= 0 or effort <= 0:
                raise InputValidationError("INVALID_URDF_LIMIT", f"Joint '{jname}' requires velocity > 0 and effort > 0.")

            mid = (lower + upper) / 2
            half = (upper - lower) / 2
            soft_lower = mid - half * scale
            soft_upper = mid + half * scale
            soft_velocity = velocity * scale
            soft_effort = effort * scale
            # Verify contracted soft interval contains at least one representable wire-domain float (matches receiver init!)
            fraction_to_inward_float(mid, soft_lower, soft_upper, jname)

            joints[jname] = JointLimit(
                name=jname,
                joint_type=jtype,
                actuated=True,
                lower=lower,
                upper=upper,
                velocity=velocity,
                effort=effort,
                soft_lower=soft_lower,
                soft_upper=soft_upper,
                soft_velocity=soft_velocity,
                soft_effort=soft_effort,
            )
            actuated_names.append(jname)
        elif jtype == "continuous":
            if limit_el is None:
                raise InputValidationError("MISSING_URDF_LIMIT", f"Continuous actuated joint '{jname}' must define <limit velocity effort>.")
            for attr in ("velocity", "effort"):
                if attr not in limit_el.attrib:
                    raise InputValidationError("MISSING_URDF_LIMIT", f"Continuous joint '{jname}' <limit> missing '{attr}'.")
            velocity = to_exact_fraction(limit_el.attrib["velocity"], name=f"{jname}.velocity")
            effort = to_exact_fraction(limit_el.attrib["effort"], name=f"{jname}.effort")
            if velocity <= 0 or effort <= 0:
                raise InputValidationError("INVALID_URDF_LIMIT", f"Continuous joint '{jname}' requires velocity > 0 and effort > 0.")
            joints[jname] = JointLimit(
                name=jname,
                joint_type=jtype,
                actuated=True,
                lower=None,
                upper=None,
                velocity=velocity,
                effort=effort,
                soft_lower=None,
                soft_upper=None,
                soft_velocity=velocity * scale,
                soft_effort=effort * scale,
            )
            actuated_names.append(jname)
        else:
            joints[jname] = JointLimit(
                name=jname,
                joint_type=jtype,
                actuated=False,
                lower=None,
                upper=None,
                velocity=None,
                effort=None,
                soft_lower=None,
                soft_upper=None,
                soft_velocity=None,
                soft_effort=None,
            )

    if not actuated_names:
        raise InputValidationError("INVALID_URDF", f"URDF robot '{robot_name}' defines zero actuated joints.")

    return UrdfLimitTable(
        robot_name=robot_name,
        safety_scale=scale,
        joints=MappingProxyType(joints),
        actuated_joint_names=tuple(actuated_names),
    )


def parse_urdf_limits_file(
    urdf_path: Path,
    safety_scale: Any = "0.90",
    root_dir: Optional[Path] = None,
) -> UrdfLimitTable:
    """Read a local URDF XML file fail-closed (<= 2 MiB, no symlinks/UNC/DTD) and build UrdfLimitTable."""
    text = read_text_bounded(Path(str(urdf_path)), max_bytes=MAX_INPUT_BYTES, root_dir=root_dir)
    return parse_urdf_limits_xml(text, safety_scale=safety_scale)
