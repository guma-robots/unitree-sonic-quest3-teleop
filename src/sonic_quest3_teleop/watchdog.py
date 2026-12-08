"""Thread-safe runtime teleop watchdog with dead-man timeout, clock-skew guard, replay & rate-limit flood protection.

Transitions deterministically into latched DAMPING_ESTOP on any safety violation:
  - Explicit operator estop_requested=True (always unconditional)
  - Inter-packet silence exceeding watchdog_ms (via check_timeout or next arrival)
  - Negative or non-monotonic receiver clock, or out-of-order / replayed sequence numbers
  - Packet timestamp skew |now_ms - frame.timestamp_ms| > max_clock_skew_ms
  - Sliding-window arrival rate exceeding max_rate_hz (UDP flood / burst attack)
  - Malformed / non-finite frame payloads or downstream URDF clamping failure

All stop, reset, timeout, and frame-forwarding transitions execute under a single reentrant
state lock so E-stop cannot race with frame authorization. After clear_estop(True, True),
the watchdog requires observing a fresh post-reset deadman_pressed=False frame before
re-entering ACTIVE so queued frames cannot immediately rearm actuation.
"""

from __future__ import annotations

import math
import threading
from collections import deque
from dataclasses import dataclass, field
from fractions import Fraction
from typing import Any, Callable, Deque, Dict, Optional

from .io_safety import InputValidationError, fraction_to_inward_float, is_finite_number, to_exact_fraction
from .protocol import EXPECTED_FRAME_SCHEMA, Pose6D, Quest3TeleopFrame, WorkspaceBounds

STATE_SAFE_HOLD = "SAFE_HOLD"
STATE_ACTIVE = "ACTIVE"
STATE_DAMPING_ESTOP = "DAMPING_ESTOP"
MAX_CLOCK_MS = 10 ** 15


def _require_int_in_range(value: Any, name: str, lo: int, hi: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise InputValidationError("INVALID_CONFIG", f"Parameter '{name}' must be an integer in [{lo}, {hi}].")
    if value < lo or value > hi:
        raise InputValidationError("INVALID_CONFIG", f"Parameter '{name}' must be in [{lo}, {hi}], got {value}.")
    return value


def _is_valid_clock_ms(val: Any) -> bool:
    return (not isinstance(val, bool)) and isinstance(val, int) and 0 <= val <= MAX_CLOCK_MS


def _clip_velocity_inward(raw_val: Any, ceiling: Fraction) -> float:
    """Clip a finite velocity to [-ceiling, +ceiling] via the shared wire-domain inward float converter."""
    v_frac = to_exact_fraction(raw_val, name="root_vel")
    clipped = max(-ceiling, min(ceiling, v_frac))
    f, _ = fraction_to_inward_float(clipped, -ceiling, ceiling, "root_vel")
    return f


@dataclass(frozen=True)
class TeleopWatchdogConfig:
    """Validated runtime watchdog configuration."""

    watchdog_ms: int = 80
    max_clock_skew_ms: int = 100
    max_rate_hz: int = 120
    rate_window_ms: int = 1000
    max_vx: float = 0.6
    max_vy: float = 0.35
    max_vyaw: float = 0.8

    def __post_init__(self) -> None:
        _require_int_in_range(self.watchdog_ms, "watchdog_ms", 10, 5000)
        _require_int_in_range(self.max_clock_skew_ms, "max_clock_skew_ms", 1, 5000)
        _require_int_in_range(self.max_rate_hz, "max_rate_hz", 1, 500)
        _require_int_in_range(self.rate_window_ms, "rate_window_ms", 100, 5000)
        if self.max_rate_hz * self.rate_window_ms < 1000:
            raise InputValidationError(
                "INVALID_CONFIG",
                "max_rate_hz * rate_window_ms must be >= 1000 so the sliding window allows at least 1 frame.",
            )
        for vname, val in (("max_vx", self.max_vx), ("max_vy", self.max_vy), ("max_vyaw", self.max_vyaw)):
            if not is_finite_number(val):
                raise InputValidationError("INVALID_CONFIG", f"Parameter '{vname}' must be a positive finite number.")
            fval = to_exact_fraction(val, name=vname)
            if fval <= 0:
                raise InputValidationError("INVALID_CONFIG", f"Parameter '{vname}' must be a positive finite number.")


@dataclass
class TeleopRuntimeWatchdog:
    """Fail-closed serialized runtime teleop safety watchdog latching into DAMPING_ESTOP on faults."""

    config: TeleopWatchdogConfig = field(default_factory=TeleopWatchdogConfig)
    bounds: WorkspaceBounds = field(default_factory=WorkspaceBounds)
    state: str = STATE_SAFE_HOLD
    estop_latched: bool = False
    latch_reason: Optional[str] = None
    last_seq: int = -1
    last_rx_ms: Optional[int] = None
    frames_received: int = 0
    frames_forwarded: int = 0
    frames_rejected: int = 0
    _awaiting_rearm_release: bool = False
    _rearm_anchor_ms: Optional[int] = None
    _state_epoch: int = 0
    _in_ingest: bool = False
    _max_seen_ts_ms: int = -1
    _max_seen_clock_ms: int = -1
    _rx_window_ms: Deque[int] = field(default_factory=deque, repr=False)
    _lock: threading.RLock = field(default_factory=threading.RLock, init=False, repr=False)

    def __post_init__(self) -> None:
        if not isinstance(self.config, TeleopWatchdogConfig):
            raise InputValidationError("INVALID_CONFIG", "config must be a TeleopWatchdogConfig instance.")
        if not isinstance(self.bounds, WorkspaceBounds):
            raise InputValidationError("INVALID_CONFIG", "bounds must be a WorkspaceBounds instance.")
        self._max_vx_frac = to_exact_fraction(self.config.max_vx, name="max_vx")
        self._max_vy_frac = to_exact_fraction(self.config.max_vy, name="max_vy")
        self._max_vyaw_frac = to_exact_fraction(self.config.max_vyaw, name="max_vyaw")

    def remaining_timeout_ms(self, now_ms: int) -> Optional[int]:
        """Return signed milliseconds remaining before gap > watchdog_ms (< 0 means expired), or None if idle/latched."""
        with self._lock:
            if self.estop_latched or self.last_rx_ms is None or not _is_valid_clock_ms(now_ms):
                return None
            return self.config.watchdog_ms - (now_ms - self.last_rx_ms)

    def _latch_unlocked(self, reason: str) -> Dict[str, Any]:
        self._state_epoch += 1
        self.state = STATE_DAMPING_ESTOP
        self.estop_latched = True
        if self.latch_reason is None:
            self.latch_reason = reason
        return {
            "action": STATE_DAMPING_ESTOP,
            "state": STATE_DAMPING_ESTOP,
            "forward": False,
            "estop_latched": True,
            "reason": reason,
            "latch_reason": self.latch_reason,
            "root_vel": [0.0, 0.0, 0.0],
        }

    def trigger_damping_estop(self, reason: str) -> Dict[str, Any]:
        """Unconditionally latch DAMPING_ESTOP with zero preconditions."""
        with self._lock:
            return self._latch_unlocked(reason)

    def clear_estop(
        self,
        operator_confirmed: bool,
        deadman_released: bool,
        reset_ms: Optional[int] = None,
    ) -> bool:
        """Clear an active DAMPING_ESTOP; requires strict booleans and fresh post-reset deadman release before ACTIVE.

        When reset_ms is given, a subsequent deadman=False frame must satisfy
        frame.timestamp_ms > anchor + max_clock_skew_ms and now_ms > anchor so even a pre-reset
        frame with maximum allowed sender clock lead cannot satisfy rearm. When reset_ms is omitted,
        the first post-reset frame anchors the clock and stays in SAFE_HOLD until a later fresh
        deadman=False frame exceeds anchor + max_clock_skew_ms.
        """
        with self._lock:
            if not self.estop_latched:
                return False
            # Rearming requires headroom for release + active (2) with reset_ms, or anchor + release + active (3) without
            min_headroom = 2 if reset_ms is not None else 3
            if self.last_seq > MAX_CLOCK_MS - min_headroom:
                return False
            if reset_ms is not None and not _is_valid_clock_ms(reset_ms):
                return False
            if (operator_confirmed is True) and (deadman_released is True):
                retained_max = max(self._max_seen_ts_ms, self._max_seen_clock_ms)
                if retained_max >= 0 and retained_max + self.config.max_clock_skew_ms >= MAX_CLOCK_MS:
                    return False
                anchor: Optional[int] = None
                if reset_ms is not None:
                    anchor = max(reset_ms, retained_max)
                    if anchor + self.config.max_clock_skew_ms >= MAX_CLOCK_MS:
                        return False
                self._state_epoch += 1
                self.estop_latched = False
                self.latch_reason = None
                self.state = STATE_SAFE_HOLD
                self.last_rx_ms = None
                self._rx_window_ms.clear()
                self._awaiting_rearm_release = True
                self._rearm_anchor_ms = anchor
                return True
            return False

    def check_timeout(self, now_ms: int) -> Dict[str, Any]:
        """Poll watchdog timer during silence or rejected traffic; latch DAMPING_ESTOP if gap > watchdog_ms."""
        with self._lock:
            if self.estop_latched:
                return {
                    "action": STATE_DAMPING_ESTOP,
                    "state": STATE_DAMPING_ESTOP,
                    "forward": False,
                    "estop_latched": True,
                    "reason": "estop_latched",
                    "latch_reason": self.latch_reason,
                    "root_vel": [0.0, 0.0, 0.0],
                }
            if not _is_valid_clock_ms(now_ms):
                return self._latch_unlocked("invalid_clock_value")
            if self.last_rx_ms is None:
                return {
                    "action": self.state,
                    "state": self.state,
                    "forward": False,
                    "estop_latched": False,
                    "reason": "awaiting_first_frame",
                    "root_vel": [0.0, 0.0, 0.0],
                }
            gap_ms = now_ms - self.last_rx_ms
            if gap_ms < 0:
                return self._latch_unlocked(f"non_monotonic_clock_ms={gap_ms}")
            if gap_ms > self.config.watchdog_ms:
                return self._latch_unlocked(f"watchdog_timeout_ms={gap_ms}")
            return {
                "action": self.state,
                "state": self.state,
                "forward": False,
                "estop_latched": False,
                "gap_ms": gap_ms,
                "root_vel": [0.0, 0.0, 0.0],
            }

    def ingest_frame(
        self,
        frame: Quest3TeleopFrame,
        now_ms: int,
        post_authorize: Optional[Callable[[Dict[str, Any]], Dict[str, Any]]] = None,
    ) -> Dict[str, Any]:
        """Atomically validate one arriving frame (and optional downstream URDF clamp) under the state lock."""
        with self._lock:
            self.frames_received += 1
            if self._in_ingest:
                self.frames_rejected += 1
                return self._latch_unlocked("reentrant_ingest_rejected")

            # 1. Explicit E-stop request is ALWAYS honored immediately with zero preconditions
            if isinstance(frame, Quest3TeleopFrame) and (frame.estop_requested is True):
                self.frames_rejected += 1
                return self._latch_unlocked("operator_estop_requested")

            # 2. Latched DAMPING_ESTOP cannot be bypassed by incoming frames
            if self.estop_latched:
                self.frames_rejected += 1
                return {
                    "action": STATE_DAMPING_ESTOP,
                    "state": STATE_DAMPING_ESTOP,
                    "forward": False,
                    "estop_latched": True,
                    "reason": "estop_latched",
                    "latch_reason": self.latch_reason,
                    "root_vel": [0.0, 0.0, 0.0],
                }

            # 3. Validate non-negative monotonic receiver clock and watchdog gap since last accepted arrival
            if not _is_valid_clock_ms(now_ms):
                self.frames_rejected += 1
                return self._latch_unlocked("invalid_clock_value")
            if self.last_rx_ms is not None:
                gap_ms = now_ms - self.last_rx_ms
                if gap_ms < 0:
                    self.frames_rejected += 1
                    return self._latch_unlocked(f"non_monotonic_clock_ms={gap_ms}")
                if gap_ms > self.config.watchdog_ms:
                    self.frames_rejected += 1
                    return self._latch_unlocked(f"watchdog_timeout_ms={gap_ms}")

            # 4. Strict frame object, schema, boolean, sequence, and timestamp types
            if not isinstance(frame, Quest3TeleopFrame):
                self.frames_rejected += 1
                return self._latch_unlocked("invalid_frame_object")
            if frame.schema != EXPECTED_FRAME_SCHEMA:
                self.frames_rejected += 1
                return self._latch_unlocked(f"unsupported_schema={frame.schema!r}")
            if not isinstance(frame.estop_requested, bool) or not isinstance(frame.deadman_pressed, bool):
                self.frames_rejected += 1
                return self._latch_unlocked("invalid_boolean_flag")
            if isinstance(frame.seq, bool) or not isinstance(frame.seq, int) or frame.seq < 0 or frame.seq > MAX_CLOCK_MS:
                self.frames_rejected += 1
                return self._latch_unlocked("invalid_seq_value")
            if not _is_valid_clock_ms(frame.timestamp_ms):
                self.frames_rejected += 1
                return self._latch_unlocked("invalid_timestamp_value")

            # 5. Monotonic sequence replay / out-of-order guard
            if frame.seq <= self.last_seq:
                self.frames_rejected += 1
                return self._latch_unlocked(f"replay_or_out_of_order_seq={frame.seq}_last={self.last_seq}")

            # 6. Bounded clock-skew guard
            skew_ms = now_ms - frame.timestamp_ms
            if abs(skew_ms) > self.config.max_clock_skew_ms:
                self.frames_rejected += 1
                return self._latch_unlocked(f"clock_skew_exceeded_ms={skew_ms}")

            # 7. Exact integer sliding-window rate-limit flood guard
            window_start = now_ms - self.config.rate_window_ms
            while self._rx_window_ms and self._rx_window_ms[0] <= window_start:
                self._rx_window_ms.popleft()
            if (len(self._rx_window_ms) + 1) * 1000 > self.config.max_rate_hz * self.config.rate_window_ms:
                self.frames_rejected += 1
                return self._latch_unlocked(
                    f"rate_limit_exceeded_count={len(self._rx_window_ms) + 1}_window_ms={self.config.rate_window_ms}"
                )

            # 8. Finite root velocity & Pose6D validation (guard against malformed Python objects / huge ints)
            for vname, val in (("root_vx", frame.root_vx), ("root_vy", frame.root_vy), ("root_vyaw", frame.root_vyaw)):
                if not is_finite_number(val):
                    self.frames_rejected += 1
                    return self._latch_unlocked(f"non_finite_{vname}")

            pose_errors = []
            for label, p in (("head", frame.head), ("left_hand", frame.left_hand), ("right_hand", frame.right_hand)):
                if not isinstance(p, Pose6D):
                    pose_errors.append(f"{label}: invalid Pose6D object")
                    continue
                for err in p.validate():
                    pose_errors.append(f"{label}: {err}")
            if pose_errors:
                self.frames_rejected += 1
                return self._latch_unlocked("invalid_pose: " + "; ".join(pose_errors))

            # 9. Dead-man switch released -> SAFE_HOLD (validate anchor overflow BEFORE committing any state!)
            if frame.deadman_pressed is False:
                if self._awaiting_rearm_release and self._rearm_anchor_ms is None:
                    anchor = max(now_ms, self._max_seen_ts_ms, self._max_seen_clock_ms, frame.timestamp_ms)
                    if anchor + self.config.max_clock_skew_ms >= MAX_CLOCK_MS:
                        self.frames_rejected += 1
                        return self._latch_unlocked("rearm_clock_overflow")
                    self._max_seen_clock_ms = max(self._max_seen_clock_ms, now_ms)
                    self._max_seen_ts_ms = max(self._max_seen_ts_ms, frame.timestamp_ms)
                    self._state_epoch += 1
                    self._rx_window_ms.append(now_ms)
                    self.last_rx_ms = now_ms
                    self.last_seq = frame.seq
                    self.state = STATE_SAFE_HOLD
                    self._rearm_anchor_ms = anchor
                    return {
                        "action": STATE_SAFE_HOLD,
                        "state": STATE_SAFE_HOLD,
                        "forward": False,
                        "estop_latched": False,
                        "seq": frame.seq,
                        "skew_ms": skew_ms,
                        "reason": "anchoring_post_reset_clock",
                        "root_vel": [0.0, 0.0, 0.0],
                    }

                self._max_seen_clock_ms = max(self._max_seen_clock_ms, now_ms)
                self._max_seen_ts_ms = max(self._max_seen_ts_ms, frame.timestamp_ms)
                self._state_epoch += 1
                self._rx_window_ms.append(now_ms)
                self.last_rx_ms = now_ms
                self.last_seq = frame.seq
                self.state = STATE_SAFE_HOLD
                if self._awaiting_rearm_release and self._rearm_anchor_ms is not None:
                    min_ts = self._rearm_anchor_ms + self.config.max_clock_skew_ms
                    if frame.timestamp_ms > min_ts and now_ms > self._rearm_anchor_ms:
                        self._awaiting_rearm_release = False
                        self._rearm_anchor_ms = None
                    else:
                        return {
                            "action": STATE_SAFE_HOLD,
                            "state": STATE_SAFE_HOLD,
                            "forward": False,
                            "estop_latched": False,
                            "seq": frame.seq,
                            "skew_ms": skew_ms,
                            "reason": "pre_reset_frame_ignored_for_rearm",
                            "root_vel": [0.0, 0.0, 0.0],
                        }
                return {
                    "action": STATE_SAFE_HOLD,
                    "state": STATE_SAFE_HOLD,
                    "forward": False,
                    "estop_latched": False,
                    "seq": frame.seq,
                    "skew_ms": skew_ms,
                    "reason": "deadman_released",
                    "root_vel": [0.0, 0.0, 0.0],
                }

            # 10. Post-reset rearm guard: validate anchor overflow BEFORE committing any state!
            if self._awaiting_rearm_release:
                new_anchor = self._rearm_anchor_ms
                if new_anchor is None:
                    cand = max(now_ms, self._max_seen_ts_ms, self._max_seen_clock_ms, frame.timestamp_ms)
                    if cand + self.config.max_clock_skew_ms >= MAX_CLOCK_MS:
                        self.frames_rejected += 1
                        return self._latch_unlocked("rearm_clock_overflow")
                    new_anchor = cand
                self._max_seen_clock_ms = max(self._max_seen_clock_ms, now_ms)
                self._max_seen_ts_ms = max(self._max_seen_ts_ms, frame.timestamp_ms)
                self._state_epoch += 1
                self._rx_window_ms.append(now_ms)
                self.last_rx_ms = now_ms
                self.last_seq = frame.seq
                self.state = STATE_SAFE_HOLD
                self._rearm_anchor_ms = new_anchor
                return {
                    "action": STATE_SAFE_HOLD,
                    "state": STATE_SAFE_HOLD,
                    "forward": False,
                    "estop_latched": False,
                    "seq": frame.seq,
                    "skew_ms": skew_ms,
                    "reason": "awaiting_post_reset_deadman_release",
                    "root_vel": [0.0, 0.0, 0.0],
                }

            # 11. Workspace clamp, pose serialization & inward-safe exact rational velocity clip (all guarded!)
            try:
                l_pose, l_clamped = self.bounds.clamp(frame.left_hand.normalized())
                r_pose, r_clamped = self.bounds.clamp(frame.right_hand.normalized())
                l_dict = l_pose.to_dict()
                r_dict = r_pose.to_dict()
                vx = _clip_velocity_inward(frame.root_vx, self._max_vx_frac)
                vy = _clip_velocity_inward(frame.root_vy, self._max_vy_frac)
                vyaw = _clip_velocity_inward(frame.root_vyaw, self._max_vyaw_frac)
            except (InputValidationError, ValueError) as exc:
                self.frames_rejected += 1
                return self._latch_unlocked(f"clamp_failed:{exc.__class__.__name__}")

            result: Dict[str, Any] = {
                "action": "FORWARD_TARGET",
                "state": STATE_ACTIVE,
                "forward": True,
                "estop_latched": False,
                "seq": frame.seq,
                "skew_ms": skew_ms,
                "clamped": l_clamped or r_clamped,
                "left_hand": l_dict,
                "right_hand": r_dict,
                "root_vel": [vx, vy, vyaw],
            }

            # 12. Optional atomic downstream authorization (e.g. URDF per-joint clamping) BEFORE activating/counting
            if post_authorize is not None:
                epoch_before = self._state_epoch
                self._in_ingest = True
                try:
                    cb_res = post_authorize(result)
                except InputValidationError as exc:
                    self.frames_rejected += 1
                    return self._latch_unlocked(f"post_authorize_rejected:{exc.code}")
                except Exception as exc:
                    self.frames_rejected += 1
                    return self._latch_unlocked(f"post_authorize_error:{exc.__class__.__name__}")
                finally:
                    self._in_ingest = False
                if self.estop_latched or self._awaiting_rearm_release or self._state_epoch != epoch_before:
                    self.frames_rejected += 1
                    if self.estop_latched:
                        return {
                            "action": STATE_DAMPING_ESTOP,
                            "state": STATE_DAMPING_ESTOP,
                            "forward": False,
                            "estop_latched": True,
                            "reason": "estop_latched",
                            "latch_reason": self.latch_reason,
                            "root_vel": [0.0, 0.0, 0.0],
                        }
                    return self._latch_unlocked("reentrant_state_mutation_during_authorize")
                if not isinstance(cb_res, dict):
                    self.frames_rejected += 1
                    return self._latch_unlocked("post_authorize_invalid_return")
                result = cb_res

            # Commit watermarks & ACTIVE state ONLY after clamp and post_authorize both succeed!
            if now_ms > self._max_seen_clock_ms:
                self._max_seen_clock_ms = now_ms
            if frame.timestamp_ms > self._max_seen_ts_ms:
                self._max_seen_ts_ms = frame.timestamp_ms
            self._state_epoch += 1
            self._rx_window_ms.append(now_ms)
            self.last_rx_ms = now_ms
            self.last_seq = frame.seq
            self.state = STATE_ACTIVE
            self.frames_forwarded += 1
            return result
