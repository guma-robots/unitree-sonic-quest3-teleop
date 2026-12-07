"""Clean-room serialized Quest 3 XR 6-DoF frame protocol & fail-closed safety bridge.

Zero external dependencies: enforces strict frame schema validation, strict Boolean gating
for dead-man and E-stop flags (rejecting string/int coercion), finite numeric validation
(rejecting NaN/Inf velocities and coordinates), workspace clamping, packet staleness
watchdog, unconditional E-stop latching, and ZMQ-compatible multipart envelope framing.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Tuple

EXPECTED_FRAME_SCHEMA = "guma_quest3_teleop_frame/1.0"


def _require_strict_bool(value: Any, field_name: str) -> bool:
    if not isinstance(value, bool):
        raise ValueError(f"{field_name} must be a strict boolean, got {type(value).__name__}: {value!r}")
    return value


def _require_finite_number(value: Any, field_name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{field_name} must be a finite number, got {type(value).__name__}")
    val = float(value)
    if not math.isfinite(val):
        raise ValueError(f"{field_name} must be finite, got {val!r}")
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
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) for v in vals):
            errs.append("Pose contains non-finite or non-numeric coordinate/quaternion value")
            return errs
        norm = math.sqrt(self.qx * self.qx + self.qy * self.qy + self.qz * self.qz + self.qw * self.qw)
        if abs(norm - 1.0) > quat_tol:
            errs.append(f"Quaternion is not unit-norm (norm={norm:.4f}, tol={quat_tol})")
        return errs

    def normalized(self) -> "Pose6D":
        norm = math.sqrt(self.qx * self.qx + self.qy * self.qy + self.qz * self.qz + self.qw * self.qw)
        if norm <= 1e-9 or not math.isfinite(norm):
            return Pose6D(self.x, self.y, self.z, 0.0, 0.0, 0.0, 1.0)
        return Pose6D(
            self.x,
            self.y,
            self.z,
            self.qx / norm,
            self.qy / norm,
            self.qz / norm,
            self.qw / norm,
        )

    def to_dict(self) -> Dict[str, float]:
        return {
            "x": round(self.x, 6),
            "y": round(self.y, 6),
            "z": round(self.z, 6),
            "qx": round(self.qx, 6),
            "qy": round(self.qy, 6),
            "qz": round(self.qz, 6),
            "qw": round(self.qw, 6),
        }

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
    """Conservative wrist workspace box in robot torso frame (meters)."""

    x_min: float = -0.15
    x_max: float = 0.65
    y_min: float = -0.55
    y_max: float = 0.55
    z_min: float = -0.35
    z_max: float = 0.55

    def clamp(self, pose: Pose6D) -> Tuple[Pose6D, bool]:
        cx = max(self.x_min, min(self.x_max, pose.x))
        cy = max(self.y_min, min(self.y_max, pose.y))
        cz = max(self.z_min, min(self.z_max, pose.z))
        clamped = (cx != pose.x) or (cy != pose.y) or (cz != pose.z)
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
            "root_vel": [self.root_vx, self.root_vy, self.root_vyaw],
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
    payload = json.dumps(frame.to_dict(), separators=(",", ":"), allow_nan=False).encode("utf-8")
    return [topic.encode("utf-8"), payload]


def decode_zmq_envelope(parts: List[bytes], expected_topic: str = "quest3.teleop.v1") -> Quest3TeleopFrame:
    """Decode ZeroMQ multipart frames fail-closed."""
    if len(parts) != 2:
        raise ValueError(f"Expected 2 ZMQ multipart frames [topic, payload], got {len(parts)}")
    topic = parts[0].decode("utf-8")
    if topic != expected_topic:
        raise ValueError(f"Unexpected ZMQ topic {topic!r} (expected {expected_topic!r})")
    data = json.loads(parts[1].decode("utf-8"))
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
        # Rule 1: Valid emergency-stop requests are ALWAYS honored immediately with zero gates
        if frame.estop_requested is True:
            return self.trigger_estop()
        if self.estop_latched:
            return {"action": "ESTOP_HOLD", "forward": False, "estop_latched": True, "reason": "estop_latched", "root_vel": [0.0, 0.0, 0.0]}

        # Rule 2: Strict frame schema and strict boolean flags (reject string/int coercion)
        if frame.schema != EXPECTED_FRAME_SCHEMA:
            return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": f"unsupported_schema={frame.schema!r}", "root_vel": [0.0, 0.0, 0.0]}
        if not isinstance(frame.estop_requested, bool):
            return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": "invalid_estop_type", "root_vel": [0.0, 0.0, 0.0]}
        if not isinstance(frame.deadman_pressed, bool):
            return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": "invalid_deadman_type", "root_vel": [0.0, 0.0, 0.0]}

        # Rule 3: Dead-man switch must be explicitly True
        if frame.deadman_pressed is False:
            return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": "deadman_released", "root_vel": [0.0, 0.0, 0.0]}

        # Rule 4: Finite root velocities required (reject NaN/Inf fail-closed)
        for vname, val in (("root_vx", frame.root_vx), ("root_vy", frame.root_vy), ("root_vyaw", frame.root_vyaw)):
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)):
                return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": f"non_finite_{vname}", "root_vel": [0.0, 0.0, 0.0]}

        # Rule 5: Staleness / packet age watchdog
        if isinstance(now_ms, bool) or not isinstance(now_ms, int) or isinstance(frame.timestamp_ms, bool) or not isinstance(frame.timestamp_ms, int):
            return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": "invalid_timestamp_type", "root_vel": [0.0, 0.0, 0.0]}
        age_ms = now_ms - frame.timestamp_ms
        if age_ms < -50 or age_ms > self.max_age_ms:
            return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": f"stale_frame_age_ms={age_ms}", "root_vel": [0.0, 0.0, 0.0]}

        # Rule 6: Monotonic sequence guard
        if isinstance(frame.seq, bool) or not isinstance(frame.seq, int) or frame.seq <= self.last_seq:
            return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": f"non_monotonic_seq={frame.seq}", "root_vel": [0.0, 0.0, 0.0]}

        # Rule 7: Validate poses fail-closed
        pose_errors: List[str] = []
        for label, p in (("head", frame.head), ("left_hand", frame.left_hand), ("right_hand", frame.right_hand)):
            for e in p.validate():
                pose_errors.append(f"{label}: {e}")
        if pose_errors:
            return {"action": "SAFE_HOLD", "forward": False, "estop_latched": False, "reason": "; ".join(pose_errors), "root_vel": [0.0, 0.0, 0.0]}

        # Rule 8: Workspace clamp & velocity clip
        l_pose, l_clamped = self.bounds.clamp(frame.left_hand.normalized())
        r_pose, r_clamped = self.bounds.clamp(frame.right_hand.normalized())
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
            "left_hand": l_pose.to_dict(),
            "right_hand": r_pose.to_dict(),
            "root_vel": [round(vx, 4), round(vy, 4), round(vyaw, 4)],
        }
