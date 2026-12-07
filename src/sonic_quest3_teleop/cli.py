"""Command-line entry point for unitree-sonic-quest3-teleop."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import List, Optional

from .preflight import audit_sonic_deploy_file
from .protocol import Pose6D, Quest3TeleopFrame, TeleopSafetyBridge, decode_zmq_envelope, encode_zmq_envelope


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Read-only declarative SONIC pre-flight validator & serialized Quest 3 frame simulator.")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_pre = sub.add_parser("preflight", help="Validate a declarative SONIC deployment JSON config fail-closed.")
    p_pre.add_argument("--config", type=Path, required=True, help="Path to SONIC deployment config JSON")
    p_pre.add_argument("--bundle-dir", type=Path, default=None, help="Optional bundle directory to check for weight leaks")

    sub.add_parser("simulate-bridge", help="Run a deterministic in-memory serialized Quest 3 framing + E-stop simulation.")

    args = parser.parse_args(argv)
    if args.cmd == "preflight":
        rep = audit_sonic_deploy_file(args.config, bundle_dir=args.bundle_dir)
        print(json.dumps(rep, indent=2))
        return 0 if rep["passed"] else 1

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
    print(json.dumps({"forward_step": res_ok, "estop_step": res_estop}, indent=2))
    return 0 if (res_ok["forward"] and res_estop["estop_latched"]) else 1


if __name__ == "__main__":
    sys.exit(main())
