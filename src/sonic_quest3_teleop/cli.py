"""Command-line entry point for unitree-sonic-quest3-teleop (v1.1.0)."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any, List, Optional

from . import __version__
from .io_safety import InputValidationError
from .preflight import audit_sonic_deploy_file
from .protocol import Pose6D, Quest3TeleopFrame, TeleopSafetyBridge, decode_zmq_envelope, encode_zmq_envelope
from .transport_bridge import run_loopback_demo
from .urdf_limits import parse_urdf_limits_file


def _emit_json(payload: Any) -> None:
    print(json.dumps(payload, indent=2, ensure_ascii=True, allow_nan=False))


def _emit_error(code: str, message: str) -> int:
    _emit_json({"passed": False, "error_code": code, "error": message})
    return 2


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        prog="sonic-quest3-teleop",
        description="Zero-dependency local UDP loopback teleop safety bridge, runtime watchdog, URDF per-joint limiter, and SONIC pre-flight validator.",
    )
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_pre = sub.add_parser("preflight", help="Validate a declarative SONIC deployment JSON config fail-closed.")
    p_pre.add_argument("--config", type=Path, required=True, help="Path to SONIC deployment config JSON")
    p_pre.add_argument("--bundle-dir", type=Path, default=None, help="Optional bundle directory to check for weight leaks")
    p_pre.add_argument("--root", type=Path, default=None, help="Optional workspace root containment directory (applies to both --config and --bundle-dir)")

    sub.add_parser("simulate-bridge", help="Run a deterministic in-memory serialized Quest 3 framing + E-stop simulation.")

    p_urdf = sub.add_parser("check-urdf", help="Parse and validate a standard URDF XML file and compute exact 0.90x soft limits.")
    p_urdf.add_argument("urdf_file", type=Path, help="Path to local URDF XML file")
    p_urdf.add_argument("--safety-scale", type=str, default="0.90", help="Exact decimal soft-limit scale in (0, 1.0] (default: 0.90)")
    p_urdf.add_argument("--root", type=Path, default=None, help="Optional workspace root containment directory")
    p_urdf.add_argument("--strict", action="store_true", help="Fail closed with non-zero exit code on validation errors (enabled by default)")

    p_loop = sub.add_parser("loopback-demo", help="Run a real 127.0.0.1 UDP loopback teleop demo with URDF clamping and dropout -> DAMPING_ESTOP.")
    p_loop.add_argument("--urdf", type=Path, default=None, help="Optional local URDF XML file (defaults to bundled synthetic G1 29-DoF URDF)")
    p_loop.add_argument("--hz", type=int, default=50, help="Loopback stream frequency in [30, 120] Hz (default: 50)")
    p_loop.add_argument("--frames", type=int, default=12, help="Number of frames before injected dropout in [3, 200] (default: 12)")
    p_loop.add_argument("--watchdog-ms", type=int, default=60, help="Dead-man/stream dropout timeout in ms (default: 60)")
    p_loop.add_argument("--dropout-ms", type=int, default=140, help="Injected dropout silence in ms (> watchdog-ms, default: 140)")
    p_loop.add_argument("--max-clock-skew-ms", type=int, default=100, help="Max allowed frame clock skew in ms (default: 100)")
    p_loop.add_argument("--max-rate-hz", type=int, default=120, help="Max sliding-window arrival rate in Hz (>= hz, default: 120)")
    p_loop.add_argument("--safety-scale", type=str, default="0.90", help="Exact decimal URDF soft-limit scale in (0, 1.0] (default: 0.90)")
    p_loop.add_argument("--root", type=Path, default=None, help="Optional workspace root containment directory when --urdf is given")
    p_loop.add_argument("--strict", action="store_true", help="Fail closed with non-zero exit code on demo failure (enabled by default)")

    args = parser.parse_args(argv)

    try:
        if args.cmd == "preflight":
            rep = audit_sonic_deploy_file(args.config, bundle_dir=args.bundle_dir, root_dir=args.root)
            _emit_json(rep)
            return 0 if rep["passed"] else 1

        if args.cmd == "simulate-bridge":
            bridge = TeleopSafetyBridge()
            frame = Quest3TeleopFrame(
                seq=1,
                timestamp_ms=1000,
                head=Pose6D(0.0, 0.0, 0.5),
                left_hand=Pose6D(0.30, 0.25, 0.10),
                right_hand=Pose6D(0.30, -0.25, 0.10),
                deadman_pressed=True,
                root_vx=0.25,
            )
            decoded = decode_zmq_envelope(encode_zmq_envelope(frame))
            res_ok = bridge.process_frame(decoded, now_ms=1020)
            res_estop = bridge.process_frame(
                Quest3TeleopFrame(
                    seq=2,
                    timestamp_ms=1040,
                    head=frame.head,
                    left_hand=frame.left_hand,
                    right_hand=frame.right_hand,
                    deadman_pressed=True,
                    estop_requested=True,
                ),
                now_ms=1045,
            )
            _emit_json({"forward_step": res_ok, "estop_step": res_estop})
            return 0 if (res_ok["forward"] and res_estop["estop_latched"]) else 1

        if args.cmd == "check-urdf":
            table = parse_urdf_limits_file(args.urdf_file, safety_scale=args.safety_scale, root_dir=args.root)
            out = table.summary()
            out["passed"] = True
            out["joints"] = [table.joints[n].to_summary_dict() for n in table.actuated_joint_names]
            _emit_json(out)
            return 0

        if args.cmd == "loopback-demo":
            table = None
            if args.urdf is not None:
                table = parse_urdf_limits_file(args.urdf, safety_scale=args.safety_scale, root_dir=args.root)
            rep = run_loopback_demo(
                urdf_table=table,
                hz=args.hz,
                frames=args.frames,
                watchdog_ms=args.watchdog_ms,
                dropout_ms=args.dropout_ms,
                max_clock_skew_ms=args.max_clock_skew_ms,
                max_rate_hz=args.max_rate_hz,
                safety_scale=args.safety_scale,
            )
            _emit_json(rep)
            return 0 if rep["passed"] else 1

        return 2
    except InputValidationError as exc:
        return _emit_error(exc.code, exc.message)
    except OSError as exc:
        return _emit_error("OS_ERROR", f"Local I/O or loopback socket error ({exc.__class__.__name__}).")


if __name__ == "__main__":
    sys.exit(main())
