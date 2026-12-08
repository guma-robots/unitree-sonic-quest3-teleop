"""Runnable 127.0.0.1 UDP loopback teleop transport bridge wired to Watchdog + URDF Limiter.

Strictly binds and transmits on 127.0.0.1 loopback only (never emits LAN/WAN UDP traffic).
Trusted-host scope: 127.0.0.1 provides host-local address isolation (plus optional
expected_sender_port matching), not multi-tenant local process authentication.

Caps every datagram at 8192 bytes, evaluates watchdog deadlines on every poll path (including
rejected-source packets), latches DAMPING_ESTOP on socket errors (including Windows WSAEMSGSIZE),
keeps O(1) bounded telemetry, maintains persistent per-joint velocity baselines across sparse
frames, and executes watchdog + URDF clamping atomically under the watchdog state lock.
"""

from __future__ import annotations

import json
import math
import socket
import threading
import time
from dataclasses import dataclass
from fractions import Fraction
from typing import Any, Dict, List, Mapping, Optional, Tuple

from .io_safety import InputValidationError, fraction_to_inward_float, is_finite_number, parse_json_exact_text, to_exact_fraction
from .protocol import Pose6D, Quest3TeleopFrame
from .urdf_limits import DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML, UrdfLimitTable, parse_urdf_limits_xml
from .watchdog import STATE_DAMPING_ESTOP, TeleopRuntimeWatchdog, TeleopWatchdogConfig

LOOPBACK_HOST = "127.0.0.1"
MAX_UDP_DATAGRAM_BYTES = 8192
MIN_BRIDGE_HZ = 30
MAX_BRIDGE_HZ = 120
UDP_PACKET_SCHEMA = "guma_quest3_udp_packet/1.1"


def _require_loopback_host(host: str) -> str:
    if host != LOOPBACK_HOST:
        raise InputValidationError(
            "NON_LOOPBACK_HOST_REJECTED",
            f"Transport bridge strictly allows loopback host {LOOPBACK_HOST!r} only, got {host!r}.",
        )
    return host


def _require_port(port: int, allow_zero: bool = True) -> int:
    if isinstance(port, bool) or not isinstance(port, int):
        raise InputValidationError("INVALID_PORT", "UDP port must be an integer.")
    lo = 0 if allow_zero else 1
    if port < lo or port > 65535:
        raise InputValidationError("INVALID_PORT", f"UDP port must be in [{lo}, 65535], got {port}.")
    return port


def _validate_udp_joint_key(key: Any) -> str:
    if not isinstance(key, str) or not key or len(key) > 128:
        raise InputValidationError("INVALID_TARGETS", f"Joint target key must be a non-empty string (<= 128 chars), got {key!r}.")
    try:
        key.encode("utf-8", errors="strict")
    except UnicodeEncodeError as exc:
        raise InputValidationError("INVALID_UNICODE_SURROGATE", "Joint target key contains invalid Unicode surrogate.") from exc
    return key


def encode_udp_packet(
    frame: Quest3TeleopFrame,
    joint_targets: Optional[Mapping[str, float]] = None,
) -> bytes:
    """Serialize one Quest3TeleopFrame + optional per-joint targets into a bounded UTF-8 JSON datagram."""
    payload: Dict[str, Any] = {
        "packet_schema": UDP_PACKET_SCHEMA,
        "frame": frame.to_dict(),
    }
    if joint_targets is not None:
        clean_targets: Dict[str, float] = {}
        for k, v in joint_targets.items():
            key = _validate_udp_joint_key(k)
            if not is_finite_number(v):
                raise InputValidationError("INVALID_TARGETS", f"Invalid joint target for {key!r}.")
            fv = float(v)
            if not is_finite_number(fv):
                raise InputValidationError("INVALID_TARGETS", f"Float conversion of joint target for {key!r} outside wire domain.")
            clean_targets[key] = fv
        payload["joint_targets"] = clean_targets
    raw = json.dumps(payload, separators=(",", ":"), ensure_ascii=True, allow_nan=False).encode("utf-8")
    if len(raw) > MAX_UDP_DATAGRAM_BYTES:
        raise InputValidationError("DATAGRAM_TOO_LARGE", f"Serialized UDP packet exceeds {MAX_UDP_DATAGRAM_BYTES} bytes.")
    return raw


def decode_udp_packet(raw: bytes) -> Tuple[Quest3TeleopFrame, Optional[Dict[str, Any]]]:
    """Decode one bounded UTF-8 UDP datagram fail-closed."""
    if not isinstance(raw, (bytes, bytearray)) or not raw:
        raise InputValidationError("INVALID_DATAGRAM", "Empty UDP datagram rejected.")
    if len(raw) > MAX_UDP_DATAGRAM_BYTES:
        raise InputValidationError("DATAGRAM_TOO_LARGE", f"UDP datagram exceeds {MAX_UDP_DATAGRAM_BYTES} bytes.")
    if b"\x00" in raw:
        raise InputValidationError("BINARY_INPUT_REJECTED", "Binary NUL byte in UDP datagram rejected.")
    try:
        text = bytes(raw).decode("utf-8", errors="strict")
    except UnicodeDecodeError as exc:
        raise InputValidationError("INVALID_UTF8", "UDP datagram is not valid UTF-8.") from exc
    obj = parse_json_exact_text(text, source_name="udp_datagram")
    if obj.get("packet_schema") != UDP_PACKET_SCHEMA:
        raise InputValidationError("UNSUPPORTED_PACKET_SCHEMA", f"Unsupported packet_schema: {obj.get('packet_schema')!r}")
    frame_raw = obj.get("frame")
    if not isinstance(frame_raw, dict):
        raise InputValidationError("INVALID_FRAME", "UDP packet missing JSON object 'frame'.")
    # Runtime UDP frames MUST explicitly declare deadman_pressed & estop_requested (no silent default False!)
    if "deadman_pressed" not in frame_raw or "estop_requested" not in frame_raw:
        raise InputValidationError("INVALID_FRAME", "UDP frame must explicitly specify 'deadman_pressed' and 'estop_requested'.")

    def _dec_to_float(val: Any) -> Any:
        if isinstance(val, dict):
            return {k: _dec_to_float(v) for k, v in val.items()}
        if isinstance(val, list):
            return [_dec_to_float(v) for v in val]
        if type(val).__name__ == "Decimal":
            return float(val)
        return val

    try:
        frame = Quest3TeleopFrame.from_dict(_dec_to_float(frame_raw))
    except (KeyError, TypeError, ValueError) as exc:
        raise InputValidationError("INVALID_FRAME", f"Malformed Quest3TeleopFrame: {exc}") from exc

    jt_raw: Optional[Dict[str, Any]] = None
    if "joint_targets" in obj:
        raw_jt = obj["joint_targets"]
        if not isinstance(raw_jt, dict):
            raise InputValidationError("INVALID_TARGETS", "UDP packet 'joint_targets' must be a JSON object when present.")
        for k, v in raw_jt.items():
            key = _validate_udp_joint_key(k)
            if not is_finite_number(v):
                raise InputValidationError("INVALID_TARGETS", f"Malformed joint target entry in UDP packet for {key!r}.")
            fv = float(v)
            if not is_finite_number(fv):
                raise InputValidationError("INVALID_TARGETS", f"Joint target float conversion out of wire domain for {key!r}.")
        jt_raw = raw_jt
    return frame, jt_raw


@dataclass
class LoopbackUdpSender:
    """Strictly 127.0.0.1 loopback UDP sender with fail-safe socket initialization."""

    target_port: int
    host: str = LOOPBACK_HOST

    def __post_init__(self) -> None:
        _require_loopback_host(self.host)
        _require_port(self.target_port, allow_zero=False)
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.bind((LOOPBACK_HOST, 0))
            self.local_port = int(sock.getsockname()[1])
        except BaseException:
            sock.close()
            raise
        self._sock = sock
        self.packets_sent = 0

    def send_frame(
        self,
        frame: Quest3TeleopFrame,
        joint_targets: Optional[Mapping[str, float]] = None,
    ) -> int:
        raw = encode_udp_packet(frame, joint_targets=joint_targets)
        sent = self._sock.sendto(raw, (LOOPBACK_HOST, self.target_port))
        self.packets_sent += 1
        return sent

    def close(self) -> None:
        self._sock.close()

    def __enter__(self) -> "LoopbackUdpSender":
        return self

    def __exit__(self, *_exc: Any) -> None:
        self.close()


class LoopbackUdpReceiver:
    """Strictly 127.0.0.1 loopback UDP receiver with atomic Watchdog + URDF clamping & O(1) telemetry."""

    def __init__(
        self,
        watchdog: Optional[TeleopRuntimeWatchdog] = None,
        urdf_limits: Optional[UrdfLimitTable] = None,
        host: str = LOOPBACK_HOST,
        port: int = 0,
        poll_timeout_s: float = 0.015,
        nominal_period_ms: float = 20.0,
        expected_sender_port: Optional[int] = None,
        initial_joint_positions: Optional[Mapping[str, Any]] = None,
    ) -> None:
        _require_loopback_host(host)
        _require_port(port, allow_zero=True)
        if expected_sender_port is not None:
            _require_port(expected_sender_port, allow_zero=False)
        if isinstance(poll_timeout_s, bool) or not isinstance(poll_timeout_s, (int, float)) or not math.isfinite(float(poll_timeout_s)) or float(poll_timeout_s) <= 0.0:
            raise InputValidationError("INVALID_CONFIG", "poll_timeout_s must be a positive finite number.")
        if isinstance(nominal_period_ms, bool) or not isinstance(nominal_period_ms, (int, float)) or not math.isfinite(float(nominal_period_ms)) or float(nominal_period_ms) <= 0.0:
            raise InputValidationError("INVALID_CONFIG", "nominal_period_ms must be a positive finite number.")

        self.watchdog = watchdog or TeleopRuntimeWatchdog()
        self.urdf_limits = urdf_limits
        self._poll_timeout_s = float(poll_timeout_s)
        self._nominal_period_ms = float(nominal_period_ms)
        self.expected_sender_port = expected_sender_port

        # Persistent per-joint velocity baselines (never wiped on sparse/empty target updates!)
        self._joint_positions: Dict[str, Fraction] = {}
        self._joint_last_ts_ms: Dict[str, Optional[int]] = {}
        if self.urdf_limits is not None:
            defaults = self.urdf_limits.default_neutral_positions()
            for jname in self.urdf_limits.actuated_joint_names:
                if initial_joint_positions is not None and jname in initial_joint_positions:
                    raw_init = initial_joint_positions[jname]
                    if isinstance(raw_init, float):
                        if not is_finite_number(raw_init):
                            raise InputValidationError("INVALID_NUMBER", f"Initial position for '{jname}' outside finite wire domain.")
                        self._joint_positions[jname] = Fraction(raw_init)
                    else:
                        self._joint_positions[jname] = to_exact_fraction(raw_init, name=f"init[{jname}]")
                else:
                    self._joint_positions[jname] = defaults[jname]
                self._joint_last_ts_ms[jname] = None

        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.bind((LOOPBACK_HOST, port))
            sock.settimeout(self._poll_timeout_s)
            bound_port = int(sock.getsockname()[1])
        except BaseException:
            sock.close()
            raise

        self._sock = sock
        self.port: int = bound_port
        self.non_loopback_dropped: int = 0
        self.malformed_packets: int = 0
        self.socket_errors: int = 0
        self.clamped_frames: int = 0
        self.clamped_joint_events: int = 0
        self.position_clamped_events: int = 0
        self.velocity_clamped_events: int = 0
        self.seq_skips_observed: int = 0
        self._last_accepted_seq: Optional[int] = None
        self._last_accepted_rx_ms: Optional[int] = None
        # O(1) bounded online jitter statistics (never stores unbounded lists)
        self._interval_count: int = 0
        self._interval_sum_ms: float = 0.0
        self._max_abs_jitter_ms: float = 0.0

    def poll_once(self, now_ms: Optional[int] = None) -> Dict[str, Any]:
        """Receive one UDP datagram or evaluate watchdog timeout with deadline-bounded wait."""
        pre_ms = now_ms if now_ms is not None else int(time.perf_counter_ns() // 1_000_000)
        rem_ms = self.watchdog.remaining_timeout_ms(pre_ms)
        if rem_ms is not None:
            if rem_ms < 0:
                return self.watchdog.check_timeout(pre_ms)
            wait_s = max(0.001, min(self._poll_timeout_s, max(1, rem_ms) / 1000.0))
        else:
            wait_s = self._poll_timeout_s

        try:
            self._sock.settimeout(wait_s)
            raw, addr = self._sock.recvfrom(MAX_UDP_DATAGRAM_BYTES + 1)
        except (socket.timeout, TimeoutError):
            t_ms = now_ms if now_ms is not None else int(time.perf_counter_ns() // 1_000_000)
            return self.watchdog.check_timeout(t_ms)
        except OSError as exc:
            # Handles Windows WSAEMSGSIZE (10040) on >8193B datagrams and any other socket fault fail-closed!
            self.socket_errors += 1
            self.malformed_packets += 1
            return self.watchdog.trigger_damping_estop(f"udp_socket_error:{exc.errno or exc.__class__.__name__}")

        recv_perf_ns = time.perf_counter_ns()
        t_ms = now_ms if now_ms is not None else int(recv_perf_ns // 1_000_000)
        sender_ip = addr[0] if isinstance(addr, tuple) and len(addr) >= 1 else ""
        sender_port = addr[1] if isinstance(addr, tuple) and len(addr) >= 2 else None
        if sender_ip != LOOPBACK_HOST or (self.expected_sender_port is not None and sender_port != self.expected_sender_port):
            self.non_loopback_dropped += 1
            # Always evaluate watchdog deadline even when dropping rejected traffic!
            timeout_res = self.watchdog.check_timeout(t_ms)
            if timeout_res.get("estop_latched"):
                return timeout_res
            return {
                "action": "DROP_REJECTED_SOURCE",
                "state": self.watchdog.state,
                "forward": False,
                "estop_latched": self.watchdog.estop_latched,
                "reason": "rejected_sender_endpoint",
                "root_vel": [0.0, 0.0, 0.0],
            }

        try:
            frame, joint_targets = decode_udp_packet(raw)
        except InputValidationError as exc:
            self.malformed_packets += 1
            return self.watchdog.trigger_damping_estop(f"malformed_udp_packet:{exc.code}")

        # Validate joint target membership BEFORE watchdog ingestion so unvalidated/unknown/fixed targets cannot clear rearm!
        if joint_targets:
            if self.urdf_limits is None:
                self.malformed_packets += 1
                return self.watchdog.trigger_damping_estop("urdf_target_rejected:NO_URDF_LIMITER_CONFIGURED")
            for jname in joint_targets:
                jlim = self.urdf_limits.joints.get(jname)
                if jlim is None:
                    self.malformed_packets += 1
                    return self.watchdog.trigger_damping_estop("urdf_target_rejected:UNKNOWN_JOINT")
                if not jlim.actuated:
                    self.malformed_packets += 1
                    return self.watchdog.trigger_damping_estop("urdf_target_rejected:NON_ACTUATED_JOINT")

        def _check_fresh_commit_clock() -> None:
            now_perf_ns = time.perf_counter_ns()
            if now_perf_ns < recv_perf_ns:
                raise InputValidationError("NON_MONOTONIC_COMMIT_CLOCK", "Monotonic clock regressed before command commit.")
            if now_ms is None:
                commit_ms = int(now_perf_ns // 1_000_000)
            else:
                commit_ms = now_ms + int((now_perf_ns - recv_perf_ns) // 1_000_000)
            if commit_ms < t_ms:
                raise InputValidationError("NON_MONOTONIC_COMMIT_CLOCK", "Monotonic clock regressed before command commit.")
            if abs(commit_ms - frame.timestamp_ms) > self.watchdog.config.max_clock_skew_ms:
                raise InputValidationError("STALE_COMMIT_CLOCK_SKEW", "Frame became stale past max_clock_skew_ms before commit.")
            if self.watchdog.last_rx_ms is not None and (commit_ms - self.watchdog.last_rx_ms) > self.watchdog.config.watchdog_ms:
                raise InputValidationError("STALE_COMMIT_WATCHDOG_TIMEOUT", "Poll stalled past watchdog_ms before commit.")

        def _atomic_urdf_authorize(res: Dict[str, Any]) -> Dict[str, Any]:
            if self.urdf_limits is None or joint_targets is None:
                _check_fresh_commit_clock()
                return res
            if len(joint_targets) == 0:
                _check_fresh_commit_clock()
                res["urdf_clamped"] = False
                res["urdf_clamped_count"] = 0
                res["urdf_joint_targets"] = {}
                return res

            # Validate & clamp each targeted joint using its persistent per-joint baseline & elapsed dt
            clamped_positions: Dict[str, float] = {}
            new_exact: Dict[str, Fraction] = {}
            all_events: List[Dict[str, Any]] = []
            for jname, jval in joint_targets.items():
                if not isinstance(jname, str) or jname not in self._joint_positions:
                    self.urdf_limits.clamp_joint_targets({jname: jval})
                prev_ts = self._joint_last_ts_ms.get(jname)
                if prev_ts is None:
                    dt_frac = to_exact_fraction(self._nominal_period_ms, name="nominal_period_ms") / Fraction(1000)
                else:
                    delta_ms = t_ms - prev_ts
                    if delta_ms <= 0:
                        raise InputValidationError(
                            "NON_POSITIVE_JOINT_DT",
                            f"Non-positive elapsed time ({delta_ms} ms) for joint '{jname}'.",
                        )
                    dt_frac = Fraction(delta_ms, 1000)

                step_res = self.urdf_limits.clamp_joint_targets(
                    {jname: jval},
                    prev_positions={jname: self._joint_positions[jname]},
                    dt_s=dt_frac,
                )
                clamped_positions[jname] = step_res["clamped_positions"][jname]
                new_exact[jname] = step_res["clamped_exact"][jname]
                all_events.extend(step_res["clamped_events"])

            # Verify fresh monotonic clock right before committing baselines and returning FORWARD_TARGET!
            _check_fresh_commit_clock()

            for jname, exact_pos in new_exact.items():
                self._joint_positions[jname] = exact_pos
                self._joint_last_ts_ms[jname] = t_ms

            if all_events:
                self.clamped_frames += 1
                self.clamped_joint_events += len(all_events)
                for ev in all_events:
                    if any(r.startswith("position_") for r in ev["reasons"]):
                        self.position_clamped_events += 1
                    if "velocity_soft_limit" in ev["reasons"]:
                        self.velocity_clamped_events += 1
            res["urdf_clamped"] = len(all_events) > 0
            res["urdf_clamped_count"] = len(all_events)
            res["urdf_clamped_events"] = all_events
            res["urdf_joint_targets"] = clamped_positions
            return res

        res = self.watchdog.ingest_frame(frame, now_ms=t_ms, post_authorize=_atomic_urdf_authorize)

        # Update bounded O(1) telemetry & sequence-skip tracking ONLY for accepted non-latched frames
        if not res.get("estop_latched"):
            if self._last_accepted_rx_ms is not None:
                dt_ms = float(t_ms - self._last_accepted_rx_ms)
                self._interval_count += 1
                self._interval_sum_ms += dt_ms
                abs_j = abs(dt_ms - self._nominal_period_ms)
                if abs_j > self._max_abs_jitter_ms:
                    self._max_abs_jitter_ms = abs_j
            self._last_accepted_rx_ms = t_ms
            if self._last_accepted_seq is not None and frame.seq > self._last_accepted_seq + 1:
                self.seq_skips_observed += frame.seq - (self._last_accepted_seq + 1)
            self._last_accepted_seq = frame.seq

        return res

    def jitter_summary(self) -> Dict[str, Any]:
        if self._interval_count == 0:
            return {"samples": 0, "mean_interval_ms": 0.0, "max_abs_jitter_ms": 0.0}
        return {
            "samples": self._interval_count,
            "mean_interval_ms": round(self._interval_sum_ms / self._interval_count, 3),
            "max_abs_jitter_ms": round(self._max_abs_jitter_ms, 3),
        }

    def close(self) -> None:
        self._sock.close()

    def __enter__(self) -> "LoopbackUdpReceiver":
        return self

    def __exit__(self, *_exc: Any) -> None:
        self.close()


def run_loopback_demo(
    urdf_table: Optional[UrdfLimitTable] = None,
    hz: int = 50,
    frames: int = 12,
    watchdog_ms: int = 60,
    dropout_ms: int = 140,
    max_clock_skew_ms: int = 100,
    max_rate_hz: int = 120,
    safety_scale: Any = "0.90",
) -> Dict[str, Any]:
    """Run a real 127.0.0.1 UDP loopback teleop demo proving URDF position clamp + dropout -> DAMPING_ESTOP."""
    if isinstance(hz, bool) or not isinstance(hz, int) or hz < MIN_BRIDGE_HZ or hz > MAX_BRIDGE_HZ:
        raise InputValidationError("INVALID_CONFIG", f"hz must be an integer in [{MIN_BRIDGE_HZ}, {MAX_BRIDGE_HZ}].")
    if isinstance(frames, bool) or not isinstance(frames, int) or frames < 3 or frames > 200:
        raise InputValidationError("INVALID_CONFIG", "frames must be an integer in [3, 200].")
    if isinstance(dropout_ms, bool) or not isinstance(dropout_ms, int) or dropout_ms <= watchdog_ms or dropout_ms > 5000:
        raise InputValidationError("INVALID_CONFIG", "dropout_ms must be an integer strictly greater than watchdog_ms (<= 5000).")
    if isinstance(max_rate_hz, bool) or not isinstance(max_rate_hz, int) or max_rate_hz < hz:
        raise InputValidationError("INVALID_CONFIG", f"max_rate_hz ({max_rate_hz}) must be >= hz ({hz}).")

    table = urdf_table or parse_urdf_limits_xml(DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML, safety_scale=safety_scale)
    cfg = TeleopWatchdogConfig(
        watchdog_ms=watchdog_ms,
        max_clock_skew_ms=max_clock_skew_ms,
        max_rate_hz=max_rate_hz,
    )
    wd = TeleopRuntimeWatchdog(config=cfg)
    period_s = 1.0 / float(hz)
    period_ms = 1000.0 / float(hz)

    # Require at least one position-bounded joint so the demo can prove soft position clamping
    bounded_joints = [n for n in table.actuated_joint_names if table.joints[n].soft_upper is not None and table.joints[n].soft_velocity is not None]
    if not bounded_joints:
        raise InputValidationError(
            "UNSUPPORTED_DEMO_URDF",
            "loopback-demo requires a URDF with at least one position-bounded (revolute/prismatic) actuated joint.",
        )
    first_joint = bounded_joints[0]
    first_lim = table.joints[first_joint]
    max_step = first_lim.soft_velocity * Fraction(1, hz)  # type: ignore[operator]
    init_lo = max(first_lim.soft_lower, first_lim.soft_upper - max_step)  # type: ignore[type-var]
    init_target_frac = max(init_lo, first_lim.soft_upper - (max_step / 4))  # type: ignore[operator]
    try:
        safe_target, init_pos = fraction_to_inward_float(init_target_frac, init_lo, first_lim.soft_upper, first_joint)
    except InputValidationError as exc:
        raise InputValidationError(
            "UNSUPPORTED_DEMO_URDF",
            f"Joint '{first_joint}' soft upper velocity step is too narrow to represent in IEEE-754 float.",
        ) from exc
    # O(1) overshoot target strictly above soft_upper in the wire domain {0} U [10^-300, 10^300) (zero loops!)
    raw_over = float(first_lim.soft_upper + (max_step / 4))  # type: ignore[operator]
    if math.isfinite(raw_over) and Fraction(raw_over) <= first_lim.soft_upper:  # type: ignore[operator]
        raw_over = math.nextafter(float(first_lim.soft_upper), math.inf)  # type: ignore[arg-type]
        if math.isfinite(raw_over) and Fraction(raw_over) <= first_lim.soft_upper:  # type: ignore[operator]
            raw_over = math.nextafter(raw_over, math.inf)
    if math.isfinite(raw_over) and raw_over != 0.0 and abs(raw_over) < 1e-300:
        raw_over = 0.0 if (Fraction(0) > first_lim.soft_upper) else 1e-300  # type: ignore[operator]
    if not is_finite_number(raw_over) or Fraction(raw_over) <= first_lim.soft_upper or not is_finite_number(safe_target):  # type: ignore[operator]
        raise InputValidationError("UNSUPPORTED_DEMO_URDF", "Unable to construct wire-domain overshoot target above soft_upper.")
    over_soft_target = raw_over

    sender_error: List[str] = []
    sent_count = 0
    stop_event = threading.Event()
    sender_done_mono_ms: Optional[int] = None
    last_forwarded_seq = 0
    estop_triggered_mono_ms: Optional[int] = None

    with LoopbackUdpReceiver(
        watchdog=wd,
        urdf_limits=table,
        host=LOOPBACK_HOST,
        port=0,
        poll_timeout_s=0.010,
        nominal_period_ms=period_ms,
        initial_joint_positions={first_joint: init_pos},
    ) as rx:
        with LoopbackUdpSender(target_port=rx.port, host=LOOPBACK_HOST) as tx:
            rx.expected_sender_port = tx.local_port

            def _sender_worker() -> None:
                nonlocal sent_count, sender_done_mono_ms
                try:
                    for seq in range(1, frames + 1):
                        if stop_event.is_set():
                            break
                        now_ms = int(time.perf_counter_ns() // 1_000_000)
                        frame = Quest3TeleopFrame(
                            seq=seq,
                            timestamp_ms=now_ms,
                            head=Pose6D(0.0, 0.0, 0.55),
                            left_hand=Pose6D(0.32, 0.20, 0.12),
                            right_hand=Pose6D(0.32, -0.20, 0.12),
                            deadman_pressed=True,
                            estop_requested=False,
                            root_vx=0.25,
                            root_vy=0.0,
                            root_vyaw=0.05,
                        )
                        jt = {first_joint: over_soft_target if seq == 2 else safe_target}
                        tx.send_frame(frame, joint_targets=jt)
                        sent_count += 1
                        if seq == frames:
                            sender_done_mono_ms = int(time.perf_counter_ns() // 1_000_000)
                            break
                        stop_event.wait(period_s)
                    # Hold silent for dropout_ms (> watchdog_ms) unless cancelled
                    stop_event.wait(dropout_ms / 1000.0)
                except Exception as exc:
                    sender_error.append(f"{exc.__class__.__name__}: {exc}")

            th = threading.Thread(target=_sender_worker, daemon=True)
            th.start()
            estop_event: Optional[Dict[str, Any]] = None
            try:
                deadline = time.perf_counter() + (frames * period_s) + (dropout_ms / 1000.0) + 2.0
                while time.perf_counter() < deadline:
                    res = rx.poll_once()
                    if res.get("forward") and isinstance(res.get("seq"), int):
                        last_forwarded_seq = res["seq"]
                    if res.get("state") == STATE_DAMPING_ESTOP and estop_event is None:
                        estop_event = res
                        estop_triggered_mono_ms = int(time.perf_counter_ns() // 1_000_000)
                        stop_event.set()
                        break
            finally:
                stop_event.set()
                th.join(timeout=2.0)

            join_clean = not th.is_alive()
            measured_dropout_ms = (
                (estop_triggered_mono_ms - sender_done_mono_ms)
                if (estop_triggered_mono_ms is not None and sender_done_mono_ms is not None)
                else None
            )

            passed = (
                join_clean
                and not sender_error
                and sent_count == frames
                and wd.frames_forwarded == frames
                and last_forwarded_seq == frames
                and rx.position_clamped_events >= 1
                and wd.estop_latched is True
                and wd.state == STATE_DAMPING_ESTOP
                and (wd.latch_reason or "").startswith("watchdog_timeout_ms=")
                and measured_dropout_ms is not None
                and measured_dropout_ms >= watchdog_ms
            )

            return {
                "schema": "guma_loopback_demo/1.1.0",
                "passed": passed,
                "transport": {
                    "bind_host": LOOPBACK_HOST,
                    "ephemeral_port": rx.port,
                    "sender_port": tx.local_port,
                    "configured_hz": hz,
                    "frames_sent": sent_count,
                    "frames_received": wd.frames_received,
                    "frames_forwarded": wd.frames_forwarded,
                    "last_forwarded_seq": last_forwarded_seq,
                    "seq_skips_observed": rx.seq_skips_observed,
                    "non_loopback_dropped": rx.non_loopback_dropped,
                    "malformed_packets": rx.malformed_packets,
                    "socket_errors": rx.socket_errors,
                    "jitter": rx.jitter_summary(),
                },
                "urdf_limiter": {
                    "robot_name": table.robot_name,
                    "actuated_joints": len(table.actuated_joint_names),
                    "safety_scale": str(table.safety_scale),
                    "clamped_frames": rx.clamped_frames,
                    "clamped_joint_events": rx.clamped_joint_events,
                    "position_clamped_events": rx.position_clamped_events,
                    "velocity_clamped_events": rx.velocity_clamped_events,
                    "tested_joint": first_joint,
                },
                "watchdog": {
                    "watchdog_ms": cfg.watchdog_ms,
                    "dropout_injected_ms": dropout_ms,
                    "measured_dropout_to_estop_ms": measured_dropout_ms,
                    "max_clock_skew_ms": cfg.max_clock_skew_ms,
                    "max_rate_hz": cfg.max_rate_hz,
                    "final_state": wd.state,
                    "estop_latched": wd.estop_latched,
                    "latch_reason": wd.latch_reason,
                    "estop_event": estop_event,
                },
                "teardown": {
                    "sender_thread_joined": join_clean,
                    "sender_errors": sender_error,
                },
            }
