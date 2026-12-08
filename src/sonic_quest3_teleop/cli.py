"""Command-line entry point for unitree-sonic-quest3-teleop (v2.0.0)."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any, List, Optional

from . import __version__
from .backends import MujocoBackend, Sdk2ArmBackend, SimBackend, TeleopBackend
from .ik_retargeter import G1DualArmRetargeter, rpy_to_quat
from .io_safety import InputValidationError
from .preflight import audit_sonic_deploy_file
from .protocol import Pose6D, Quest3TeleopFrame, TeleopSafetyBridge, decode_zmq_envelope, encode_zmq_envelope
from .transport_bridge import run_loopback_demo
from .urdf_limits import parse_urdf_limits_file
from .web_teleop_server import TeleopSessionController, create_teleop_http_server, run_sim_demo


def _emit_json(payload: Any) -> None:
    print(json.dumps(payload, indent=2, ensure_ascii=True, allow_nan=False))


def _emit_error(code: str, message: str) -> int:
    _emit_json({"passed": False, "error_code": code, "error": message})
    return 2


def _parse_xyz(raw: str) -> Pose6D:
    parts = [float(p.strip()) for p in raw.split(",")]
    if len(parts) == 3:
        return Pose6D(parts[0], parts[1], parts[2])
    if len(parts) == 6:
        qx, qy, qz, qw = rpy_to_quat(parts[3], parts[4], parts[5])
        return Pose6D(parts[0], parts[1], parts[2], qx, qy, qz, qw).normalized()
    if len(parts) == 7:
        return Pose6D(parts[0], parts[1], parts[2], parts[3], parts[4], parts[5], parts[6]).normalized()
    raise ValueError("Expected 'x,y,z', 'x,y,z,roll,pitch,yaw', or 'x,y,z,qx,qy,qz,qw'")


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        prog="sonic-quest3-teleop",
        description="Unitree G1/H2-X WebXR & browser teleop stack with 7-DoF dual-arm IK, URDF 0.90x clamping, watchdog E-stop, MuJoCo & unitree_sdk2_python backends.",
    )
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    sub = parser.add_subparsers(dest="cmd", required=True)

    # v2.0.0 real runnable commands
    p_srv = sub.add_parser("serve", help="Start the live interactive browser / Meta Quest 3 WebXR teleop server.")
    p_srv.add_argument("--backend", choices=["sim", "mujoco", "sdk2"], default="sim", help="Execution backend (default: sim)")
    p_srv.add_argument("--host", type=str, default="127.0.0.1", help="Bind address (default: 127.0.0.1)")
    p_srv.add_argument("--port", type=int, default=8766, help="HTTP port (default: 8766)")
    p_srv.add_argument("--mjcf", type=Path, default=None, help="Optional MuJoCo G1 29-DoF MJCF path (for --backend mujoco)")
    p_srv.add_argument("--headless", action="store_true", help="Run MuJoCo backend without GUI viewer")
    p_srv.add_argument("--iface", type=str, default="eth0", help="Robot-facing NIC for --backend sdk2 (default: eth0)")
    p_srv.add_argument("--domain-id", type=int, default=0, help="CycloneDDS domain ID for --backend sdk2 (default: 0)")
    p_srv.add_argument("--i-have-hardware-estop", action="store_true", help="Required safety confirmation to enable live --backend sdk2 rt/arm_sdk publishing")
    p_srv.add_argument("--watchdog-ms", type=int, default=500, help="Watchdog silence timeout in ms (default: 500)")

    p_ik = sub.add_parser("solve-ik", help="Solve 7-DoF dual-arm IK for pelvis-frame left/right wrist targets and clamp to 0.90x URDF limits.")
    p_ik.add_argument("--left", type=str, default="0.28,0.22,0.20", help="Left wrist target 'x,y,z[,r,p,y]' in pelvis frame")
    p_ik.add_argument("--right", type=str, default="0.28,-0.22,0.20", help="Right wrist target 'x,y,z[,r,p,y]' in pelvis frame")
    p_ik.add_argument("--waist-yaw", type=float, default=0.0, help="Waist yaw in radians (default: 0.0)")
    p_ik.add_argument("--urdf", type=Path, default=None, help="Optional URDF XML file (defaults to bundled G1 29-DoF URDF)")
    p_ik.add_argument("--safety-scale", type=str, default="0.90", help="URDF soft-limit scale (default: 0.90)")

    p_sim = sub.add_parser("sim-demo", help="Run an end-to-end headless dual-arm trajectory (IK -> URDF -> Watchdog -> Sim/MuJoCo -> E-stop).")
    p_sim.add_argument("--backend", choices=["sim", "mujoco"], default="sim", help="Physics backend (default: sim)")
    p_sim.add_argument("--steps", type=int, default=35, help="Trajectory steps at 50 Hz (default: 35)")
    p_sim.add_argument("--mjcf", type=Path, default=None, help="Optional custom MuJoCo G1 MJCF XML path")

    # v1.1.0 backward-compatible commands
    p_pre = sub.add_parser("preflight", help="Validate a declarative SONIC deployment JSON config.")
    p_pre.add_argument("--config", type=Path, required=True, help="Path to SONIC deployment config JSON")
    p_pre.add_argument("--bundle-dir", type=Path, default=None, help="Optional bundle directory to check for weight leaks")
    p_pre.add_argument("--root", type=Path, default=None, help="Optional workspace root containment directory")

    sub.add_parser("simulate-bridge", help="Run a deterministic in-memory serialized Quest 3 framing + E-stop simulation.")

    p_urdf = sub.add_parser("check-urdf", help="Parse and validate a standard URDF XML file and compute exact 0.90x soft limits.")
    p_urdf.add_argument("urdf_file", type=Path, help="Path to local URDF XML file")
    p_urdf.add_argument("--safety-scale", type=str, default="0.90", help="Exact decimal soft-limit scale in (0, 1.0] (default: 0.90)")
    p_urdf.add_argument("--root", type=Path, default=None, help="Optional workspace root containment directory")
    p_urdf.add_argument("--strict", action="store_true", help="Return non-zero exit code on validation errors")

    p_loop = sub.add_parser("loopback-demo", help="Run a real 127.0.0.1 UDP loopback teleop demo with URDF clamping and dropout -> DAMPING_ESTOP.")
    p_loop.add_argument("--urdf", type=Path, default=None, help="Optional local URDF XML file")
    p_loop.add_argument("--hz", type=int, default=50, help="Loopback stream frequency in [30, 120] Hz (default: 50)")
    p_loop.add_argument("--frames", type=int, default=12, help="Frames before injected dropout in [3, 200] (default: 12)")
    p_loop.add_argument("--watchdog-ms", type=int, default=60, help="Dead-man/stream dropout timeout in ms (default: 60)")
    p_loop.add_argument("--dropout-ms", type=int, default=140, help="Injected dropout silence in ms (default: 140)")
    p_loop.add_argument("--max-clock-skew-ms", type=int, default=100, help="Max allowed frame clock skew in ms (default: 100)")
    p_loop.add_argument("--max-rate-hz", type=int, default=120, help="Max sliding-window arrival rate in Hz (default: 120)")
    p_loop.add_argument("--safety-scale", type=str, default="0.90", help="Exact decimal URDF soft-limit scale (default: 0.90)")
    p_loop.add_argument("--root", type=Path, default=None, help="Optional workspace root containment directory")
    p_loop.add_argument("--strict", action="store_true", help="Return non-zero exit code on demo failure")

    args = parser.parse_args(argv)

    try:
        if args.cmd == "serve":
            retargeter = G1DualArmRetargeter()
            if args.backend == "sim":
                backend: TeleopBackend = SimBackend(initial_positions=retargeter.default_29dof_targets())
            elif args.backend == "mujoco":
                backend = MujocoBackend(mjcf_path=args.mjcf, headless=args.headless)
            else:
                backend = Sdk2ArmBackend(
                    interface=args.iface,
                    domain_id=args.domain_id,
                    i_have_hardware_estop=args.i_have_hardware_estop,
                )
            ctrl = TeleopSessionController(backend=backend, retargeter=retargeter, watchdog_ms=args.watchdog_ms)
            ctrl.start()
            import secrets as _secrets
            session_guard = _secrets.token_urlsafe(24) if (args.backend == "sdk2" or args.host not in ("127.0.0.1", "localhost", "::1")) else None
            srv = create_teleop_http_server(ctrl, host=args.host, port=args.port, auth_token=session_guard)
            print(f"Unitree G1 Upper-Body WebXR Teleop Server listening on http://{args.host}:{args.port} (backend={args.backend}, auth_required={session_guard is not None})", flush=True)
            try:
                srv.serve_forever()
            except KeyboardInterrupt:
                pass
            finally:
                srv.server_close()
                ctrl.stop()
            return 0

        if args.cmd == "solve-ik":
            limits = parse_urdf_limits_file(args.urdf, safety_scale=args.safety_scale) if args.urdf else None
            retargeter = G1DualArmRetargeter(urdf_limits=limits, safety_scale=args.safety_scale)
            res = retargeter.solve_dual_arm(
                left_target=_parse_xyz(args.left),
                right_target=_parse_xyz(args.right),
                waist_yaw=args.waist_yaw,
            )
            converged = bool(res["metrics"]["left_converged"] and res["metrics"]["right_converged"])
            _emit_json({
                "passed": converged,
                "metrics": res["metrics"],
                "left_fk": res["left_fk"],
                "right_fk": res["right_fk"],
                "joint_targets": {k: round(v, 5) for k, v in res["joint_targets"].items()},
            })
            return 0 if converged else 1

        if args.cmd == "sim-demo":
            rep = run_sim_demo(backend_name=args.backend, steps=args.steps, mjcf_path=str(args.mjcf) if args.mjcf else None)
            _emit_json(rep)
            return 0 if rep["passed"] else 1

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

        return _emit_error("UNKNOWN_COMMAND", f"Unknown command: {args.cmd}")
    except InputValidationError as exc:
        return _emit_error(exc.code, exc.message)
    except (ValueError, RuntimeError, FileNotFoundError) as exc:
        return _emit_error("RUNTIME_ERROR", str(exc))
    except OSError as exc:
        return _emit_error("OS_ERROR", f"Local I/O or loopback socket error ({exc.__class__.__name__}).")


if __name__ == "__main__":
    sys.exit(main())
