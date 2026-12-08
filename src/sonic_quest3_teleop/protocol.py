"""Clean-room serialized Quest 3 XR 6-DoF frame protocol & fail-closed safety bridge.

Zero external dependencies: enforces strict frame schema validation, strict Boolean gating
for dead-man and E-stop flags (rejecting string/int coercion), finite numeric validation
(rejecting NaN/Inf velocities and coordinates), workspace clamping, packet staleness
watchdog, unconditional E-stop latching, and bounded ZMQ-compatible multipart envelope framing.
"""

from __future__ import annotations

import decimal
import json
import math
from dataclasses import dataclass, field
from fractions import Fraction
from typing import Any, Dict, List, Tuple

from .io_safety import (
    InputValidationError,
    fraction_to_inward_float,
    is_finite_number,
    parse_json_exact_text,
    to_exact_fraction,
)

EXPECTED_FRAME_SCHEMA = "guma_quest3_teleop_frame/1.0"
MAX_ZMQ_PAYLOAD_BYTES = 8192
MAX_ZMQ_TOPIC_BYTES = 128


def _require_strict_bool(value: Any, field_name: str) -> bool:
    if not isinstance(value, bool):
        raise ValueError(f"{field_name} must be a strict boolean, got {type(value).__name__}: {value!r}")
    return value


def _require_finite_number(value: Any, field_name: str) -> float:
    if not is_finite_number(value):
        raise ValueError(f"{field_name} must be a finite number within {{0}} U [10^-300, 10^300), got {value!r}")
    val = float(value)
    if not is_finite_number(val):
        raise ValueError(f"{field_name} float conversion falls outside {{0}} U [10^-300, 10^300), got {val!r}")
    return val


@dataclass(frozen=True)
class Pose6D:
    """6-DoF rigid body pose in right-handed robot base frame (meters, xyzw quaternion)."""

    x: float
    y: float
    z: float
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0
    qw: float = 1.0

    def validate(self, quat_tol: float = 1e-2) -> List[str]:
        errs: List[str] = []
        vals = (self.x, self.y, self.z, self.qx, self.qy, self.qz, self.qw)
        for v in vals:
            if not is_finite_number(v):
                errs.append("Pose contains non-finite or out-of-range coordinate/quaternion value")
                return errs
        norm = math.hypot(float(self.qx), float(self.qy), float(self.qz), float(self.qw))
        if not math.isfinite(norm) or abs(norm - 1.0) > quat_tol:
            errs.append(f"Quaternion is not unit-norm (norm={norm:.4f}, tol={quat_tol})")
        return errs

    def normalized(self) -> "Pose6D":
        qx, qy, qz, qw = float(self.qx), float(self.qy), float(self.qz), float(self.qw)
        max_c = max(abs(qx), abs(qy), abs(qz), abs(qw))
        if max_c <= 0.0 or not math.isfinite(max_c):
            return Pose6D(float(self.x), float(self.y), float(self.z), 0.0, 0.0, 0.0, 1.0)
        sx, sy, sz, sw = qx / max_c, qy / max_c, qz / max_c, qw / max_c
        norm = math.hypot(sx, sy, sz, sw)
        if norm <= 1e-12 or not math.isfinite(norm):
            return Pose6D(float(self.x), float(self.y), float(self.z), 0.0, 0.0, 0.0, 1.0)
        def _flush_tiny(v: float) -> float:
            return 0.0 if abs(v) < 1e-300 else v
        return Pose6D(
            float(self.x),
            float(self.y),
            float(self.z),
            _flush_tiny(sx / norm),
            _flush_tiny(sy / norm),
            _flush_tiny(sz / norm),
            _flush_tiny(sw / norm),
        )

    def to_dict(self) -> Dict[str, float]:
        vals = (
            ("x", self.x), ("y", self.y), ("z", self.z),
            ("qx", self.qx), ("qy", self.qy), ("qz", self.qz), ("qw", self.qw),
        )
        return {k: _require_finite_number(v, k) for k, v in vals}

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "Pose6D":
        if not isinstance(d, dict):
            raise ValueError("Pose6D payload must be a JSON object")
        return cls(
            x=_require_finite_number(d["x"], "x"),
            y=_require_finite_number(d["y"], "y"),
            z=_require_finite_number(d["z"], "z"),
            qx=_require_finite_number(d.get("qx", 0.0), "qx"),
            qy=_require_finite_number(d.get("qy", 0.0), "qy"),
            qz=_require_finite_number(d.get("qz", 0.0), "qz"),
            qw=_require_finite_number(d.get("qw", 1.0), "qw"),
        )


@dataclass(frozen=True)
class WorkspaceBounds:
    """Conservative wrist workspace box in robot torso frame (meters), enforced with exact inward bounds."""

    x_min: float = -0.15
    x_max: float = 0.65
    y_min: float = -0.55
    y_max: float = 0.55
    z_min: float = -0.35
    z_max: float = 0.55

    def __post_init__(self) -> None:
        def _bound_exact(val: Any, fname: str) -> Fraction:
            if not is_finite_number(val):
                raise ValueError(f"WorkspaceBounds {fname} must be a finite number")
            if isinstance(val, float):
                return Fraction(val)
            try:
                return to_exact_fraction(val, name=fname)
            except InputValidationError as exc:
                raise ValueError(exc.message) from exc

        for name, lo, hi in (
            ("x", self.x_min, self.x_max),
            ("y", self.y_min, self.y_max),
            ("z", self.z_min, self.z_max),
        ):
            lo_f = _bound_exact(lo, f"{name}_min")
            hi_f = _bound_exact(hi, f"{name}_max")
            if lo_f > hi_f:
                raise ValueError(f"WorkspaceBounds {name}_min ({lo}) must be <= {name}_max ({hi})")
            # Verify at least one representable wire-domain IEEE-754 float exists inside [lo_f, hi_f]
            try:
                fraction_to_inward_float((lo_f + hi_f) / 2, lo_f, hi_f, f"WorkspaceBounds.{name}")
            except InputValidationError as exc:
                raise ValueError(exc.message) from exc
            object.__setattr__(self, f"_{name}_min_f", lo_f)
            object.__setattr__(self, f"_{name}_max_f", hi_f)

    def clamp(self, pose: Pose6D) -> Tuple[Pose6D, bool]:
        x_f = Fraction(pose.x) if isinstance(pose.x, float) and is_finite_number(pose.x) else to_exact_fraction(pose.x, name="x")
        y_f = Fraction(pose.y) if isinstance(pose.y, float) and is_finite_number(pose.y) else to_exact_fraction(pose.y, name="y")
        z_f = Fraction(pose.z) if isinstance(pose.z, float) and is_finite_number(pose.z) else to_exact_fraction(pose.z, name="z")
        x_lo, x_hi = getattr(self, "_x_min_f"), getattr(self, "_x_max_f")
        y_lo, y_hi = getattr(self, "_y_min_f"), getattr(self, "_y_max_f")
        z_lo, z_hi = getattr(self, "_z_min_f"), getattr(self, "_z_max_f")
        cx_f = max(x_lo, min(x_hi, x_f))
        cy_f = max(y_lo, min(y_hi, y_f))
        cz_f = max(z_lo, min(z_hi, z_f))
        cx, _ = fraction_to_inward_float(cx_f, x_lo, x_hi, "x")
        cy, _ = fraction_to_inward_float(cy_f, y_lo, y_hi, "y")
        cz, _ = fraction_to_inward_float(cz_f, z_lo, z_hi, "z")
        clamped = (cx_f != x_f) or (cy_f != y_f) or (cz_f != z_f)
        return Pose6D(cx, cy, cz, pose.qx, pose.qy, pose.qz, pose.qw), clamped


@dataclass(frozen=True)
class Quest3TeleopFrame:
    """Single serialized Quest 3 VR teleoperation telemetry frame."""

    seq: int
    timestamp_ms: int
    head: Pose6D
    left_hand: Pose6D
    right_hand: Pose6D
    deadman_pressed: bool = False
    estop_requested: bool = False
    root_vx: float = 0.0
    root_vy: float = 0.0
    root_vyaw: float = 0.0
    schema: str = EXPECTED_FRAME_SCHEMA

    def to_dict(self) -> Dict[str, Any]:
        return {
            "schema": self.schema,
            "seq": self.seq,
            "timestamp_ms": self.timestamp_ms,
            "head": self.head.to_dict(),
            "left_hand": self.left_hand.to_dict(),
            "right_hand": self.right_hand.to_dict(),
            "deadman_pressed": self.deadman_pressed,
            "estop_requested": self.estop_requested,
            "root_vel": [
                _require_finite_number(self.root_vx, "root_vx"),
                _require_finite_number(self.root_vy, "root_vy"),
                _require_finite_number(self.root_vyaw, "root_vyaw"),
            ],
        }

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "Quest3TeleopFrame":
        if not isinstance(d, dict):
            raise ValueError("Frame payload must be a JSON object")
        schema = d.get("schema")
        if schema != EXPECTED_FRAME_SCHEMA:
            raise ValueError(f"Unsupported frame schema {schema!r}; expected {EXPECTED_FRAME_SCHEMA!r}")
        seq = d.get("seq")
        ts = d.get("timestamp_ms")
        if isinstance(seq, bool) or not isinstance(seq, int):
            raise ValueError(f"seq must be an integer, got {type(seq).__name__}")
        if isinstance(ts, bool) or not isinstance(ts, int):
            raise ValueError(f"timestamp_ms must be an integer, got {type(ts).__name__}")
        deadman = _require_strict_bool(d.get("deadman_pressed", False), "deadman_pressed")
        estop = _require_strict_bool(d.get("estop_requested", False), "estop_requested")
        rv = d.get("root_vel", [0.0, 0.0, 0.0])
        if not isinstance(rv, list) or len(rv) != 3:
            raise ValueError("root_vel must be a 3-element numeric list [vx, vy, vyaw]")
        vx = _require_finite_number(rv[0], "root_vel[0]")
        vy = _require_finite_number(rv[1], "root_vel[1]")
        vyaw = _require_finite_number(rv[2], "root_vel[2]")
        return cls(
            seq=seq,
            timestamp_ms=ts,
            head=Pose6D.from_dict(d["head"]),
            left_hand=Pose6D.from_dict(d["left_hand"]),
            right_hand=Pose6D.from_dict(d["right_hand"]),
            deadman_pressed=deadman,
            estop_requested=estop,
            root_vx=vx,
            root_vy=vy,
            root_vyaw=vyaw,
            schema=schema,
        )


def encode_zmq_envelope(frame: Quest3TeleopFrame, topic: str = "quest3.teleop.v1") -> List[bytes]:
    """Encode a Quest3TeleopFrame into ZeroMQ PUB/SUB multipart frames [topic, utf8_json]."""
    if not isinstance(topic, str) or not topic or "\x00" in topic:
        raise ValueError("ZMQ topic must be a non-empty string without NUL bytes")
    topic_bytes = topic.encode("utf-8", errors="strict")
    if len(topic_bytes) > MAX_ZMQ_TOPIC_BYTES:
        raise ValueError(f"ZMQ topic exceeds {MAX_ZMQ_TOPIC_BYTES} bytes")
    payload = json.dumps(frame.to_dict(), separators=(",", ":"), ensure_ascii=True, allow_nan=False).encode("utf-8")
    if len(payload) > MAX_ZMQ_PAYLOAD_BYTES:
        raise ValueError(f"Encoded ZMQ payload exceeds {MAX_ZMQ_PAYLOAD_BYTES} bytes")
    return [topic_bytes, payload]


def decode_zmq_envelope(parts: List[bytes], expected_topic: str = "quest3.teleop.v1") -> Quest3TeleopFrame:
    """Decode ZeroMQ multipart frames fail-closed with bounded topic & exact JSON validation."""
    if not isinstance(parts, list) or len(parts) != 2:
        raise ValueError(f"Expected 2 ZMQ multipart frames [topic, payload], got {len(parts) if isinstance(parts, list) else type(parts).__name__}")
    if not isinstance(parts[0], (bytes, bytearray)) or not isinstance(parts[1], (bytes, bytearray)):
        raise ValueError("ZMQ multipart frames must be bytes")
    if len(parts[0]) == 0 or len(parts[0]) > MAX_ZMQ_TOPIC_BYTES:
        raise ValueError(f"ZMQ topic length must be in [1, {MAX_ZMQ_TOPIC_BYTES}] bytes")
    if len(parts[1]) > MAX_ZMQ_PAYLOAD_BYTES:
        raise ValueError(f"ZMQ payload exceeds {MAX_ZMQ_PAYLOAD_BYTES} bytes")
    if b"\x00" in parts[0] or b"\x00" in parts[1]:
        raise ValueError("Binary NUL byte in ZMQ frame rejected")
    topic = bytes(parts[0]).decode("utf-8", errors="strict")
    if topic != expected_topic:
        raise ValueError(f"Unexpected ZMQ topic (expected {expected_topic!r})")
    payload_text = bytes(parts[1]).decode("utf-8", errors="strict")
    try:
        data = parse_json_exact_text(payload_text, source_name="zmq_envelope")
    except InputValidationError as exc:
        raise ValueError(exc.message) from exc
    return Quest3TeleopFrame.from_dict(data)


@dataclass
class TeleopSafetyBridge:
    """Fail-closed offline safety gate between serialized Quest 3 frames and a controller target."""

    bounds: WorkspaceBounds = field(default_factory=WorkspaceBounds)
    max_age_ms: int = 100
    max_vx: float = 0.6
    max_vy: float = 0.35
    max_vyaw: float = 0.8
    estop_latched: bool = False
    last_seq: int = -1

    def trigger_estop(self) -> Dict[str, Any]:
        """Unconditional emergency stop — never gated by preconditions."""
        self.estop_latched = True
        return {"action": "ESTOP_HOLD", "forward": False, "estop_latched": True, "root_vel": [0.0, 0.0, 0.0]}

    def clear_estop(self, operator_confirmed: bool, deadman_released: bool) -> bool:
        """Clearing an active E-stop requires strict boolean confirmation and released dead-man."""
        if (operator_confirmed is True) and (deadman_released is True):
            self.estop_latched = False
            return True
        return False

    def process_frame(self, frame: Quest3TeleopFrame, now_ms: int) -> Dict[str, Any]:
        if frame.estop_requested is True:
            return self.trigger_estop()
        if self.estop_latched:
            return {"action": "ESTOP_HOLD", "forward": False, "estop_latched": True, "reason": "estop_latched", "root_vel": [0.0, 0.0, 0.0]}

        if frame.schema != EXPECTED_FRAME_SCHEMA:
            return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": f"unsupported_schema={frame.schema!r}", "root_vel": [0.0, 0.0, 0.0]}
        if not isinstance(frame.estop_requested, bool):
            return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": "invalid_estop_type", "root_vel": [0.0, 0.0, 0.0]}
        if not isinstance(frame.deadman_pressed, bool):
            return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": "invalid_deadman_type", "root_vel": [0.0, 0.0, 0.0]}

        if frame.deadman_pressed is False:
            return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": "deadman_released", "root_vel": [0.0, 0.0, 0.0]}

        for vname, val in (("root_vx", frame.root_vx), ("root_vy", frame.root_vy), ("root_vyaw", frame.root_vyaw)):
            if isinstance(val, bool) or not isinstance(val, (int, float)) or (isinstance(val, int) and abs(val) > 10 ** 300) or not math.isfinite(float(val)):
                return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": f"non_finite_{vname}", "root_vel": [0.0, 0.0, 0.0]}

        if isinstance(now_ms, bool) or not isinstance(now_ms, int) or isinstance(frame.timestamp_ms, bool) or not isinstance(frame.timestamp_ms, int):
            return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": "invalid_timestamp_type", "root_vel": [0.0, 0.0, 0.0]}
        age_ms = now_ms - frame.timestamp_ms
        if age_ms < -50 or age_ms > self.max_age_ms:
            return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": f"stale_frame_age_ms={age_ms}", "root_vel": [0.0, 0.0, 0.0]}

        if isinstance(frame.seq, bool) or not isinstance(frame.seq, int) or frame.seq <= self.last_seq:
            return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": f"non_monotonic_seq={frame.seq}", "root_vel": [0.0, 0.0, 0.0]}

        pose_errors: List[str] = []
        for label, p in (("head", frame.head), ("left_hand", frame.left_hand), ("right_hand", frame.right_hand)):
            if not isinstance(p, Pose6D):
                pose_errors.append(f"{label}: invalid Pose6D object")
                continue
            for e in p.validate():
                pose_errors.append(f"{label}: {e}")
        if pose_errors:
            return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": "; ".join(pose_errors), "root_vel": [0.0, 0.0, 0.0]}

        try:
            l_pose, l_clamped = self.bounds.clamp(frame.left_hand.normalized())
            r_pose, r_clamped = self.bounds.clamp(frame.right_hand.normalized())
            l_dict = l_pose.to_dict()
            r_dict = r_pose.to_dict()
        except (InputValidationError, ValueError) as exc:
            return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": f"workspace_clamp_error={exc}", "root_vel": [0.0, 0.0, 0.0]}
        vx = max(-self.max_vx, min(self.max_vx, float(frame.root_vx)))
        vy = max(-self.max_vy, min(self.max_vy, float(frame.root_vy)))
        vyaw = max(-self.max_vyaw, min(self.max_vyaw, float(frame.root_vyaw)))
        self.last_seq = frame.seq

        return {
            "action": "FORWARD_TARGET",
            "forward": True,
            "estop_latched": False,
            "seq": frame.seq,
            "age_ms": age_ms,
            "clamped": l_clamped or r_clamped,
            "left_hand": l_dict,
            "right_hand": r_dict,
            "root_vel": [vx, vy, vyaw],
        }
