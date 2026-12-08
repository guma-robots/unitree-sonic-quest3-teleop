"""v2.0.0 tests: 7-DoF DLS IK, SimBackend, real MuJoCo physics, mock SDK2 rt/arm_sdk, and WebXR HTTP server."""

from __future__ import annotations

import importlib.util
import io
import json
import math
import sys
import threading
import time
import unittest
import urllib.error
import urllib.request
from contextlib import redirect_stdout
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from sonic_quest3_teleop.backends import MujocoBackend, Sdk2ArmBackend, SimBackend, default_g1_mjcf_path
from sonic_quest3_teleop.cli import main as cli_main
from sonic_quest3_teleop.ik_retargeter import (
    G1_29DOF_JOINT_NAMES,
    G1_ARM_SDK_WEIGHT_INDEX,
    G1_JOINT_INDEX,
    LEFT_ARM_JOINTS,
    RIGHT_ARM_JOINTS,
    G1DualArmRetargeter,
    fk_arm_chain,
    rpy_to_quat,
)
from sonic_quest3_teleop.io_safety import InputValidationError
from sonic_quest3_teleop.protocol import Pose6D
from sonic_quest3_teleop.watchdog import STATE_ACTIVE, STATE_DAMPING_ESTOP, STATE_SAFE_HOLD
from sonic_quest3_teleop.web_teleop_server import TeleopSessionController, create_teleop_http_server, run_sim_demo

HAS_MUJOCO = importlib.util.find_spec("mujoco") is not None


class _MockMotorCmd:
    def __init__(self) -> None:
        self.q = 0.0
        self.dq = 0.0
        self.tau = 0.0
        self.kp = 0.0
        self.kd = 0.0


class _MockLowCmd:
    def __init__(self) -> None:
        self.motor_cmd = [_MockMotorCmd() for _ in range(35)]
        self.crc = 0


class _MockMotorState:
    def __init__(self, q: float = 0.0) -> None:
        self.q = q


class _MockLowState:
    def __init__(self, q_val: float = 0.0) -> None:
        self.motor_state = [_MockMotorState(q_val) for _ in range(35)]


class _MockPublisher:
    def __init__(self, write_return: bool = True) -> None:
        self.messages = []
        self.closed = False
        self.write_return = write_return

    def Write(self, msg) -> bool:
        self.messages.append(msg)
        return self.write_return

    def Close(self) -> None:
        self.closed = True


class _MockSubscriber:
    def __init__(self, cb) -> None:
        self.cb = cb
        self.closed = False

    def Close(self) -> None:
        self.closed = True


class _MockCRC:
    def __init__(self) -> None:
        self.calls = 0

    def Crc(self, cmd) -> int:
        self.calls += 1
        return 0xCAFE0000 + self.calls


class _MockSdk2Adapter:
    def __init__(self) -> None:
        self.pubs = {}
        self.subs = {}
        self.crc = _MockCRC()
        self.low_cmd_factory = _MockLowCmd

    def create_publisher(self, topic: str) -> _MockPublisher:
        pub = _MockPublisher()
        self.pubs[topic] = pub
        return pub

    def create_subscriber(self, topic: str, cb) -> _MockSubscriber:
        sub = _MockSubscriber(cb)
        self.subs[topic] = sub
        return sub


class TestIkRetargeter(unittest.TestCase):
    def test_fk_ik_roundtrip_and_soft_limits(self) -> None:
        ret = G1DualArmRetargeter()
        l_target = Pose6D(0.27, 0.21, 0.19, *rpy_to_quat(0.0, -0.20, 0.10))
        r_target = Pose6D(0.26, -0.22, 0.17, *rpy_to_quat(0.0, -0.15, -0.10))
        out = ret.solve_dual_arm(l_target, r_target, waist_yaw=0.22)

        m = out["metrics"]
        self.assertTrue(m["left_converged"], f"Left IK did not converge: {m}")
        self.assertTrue(m["right_converged"], f"Right IK did not converge: {m}")
        self.assertLess(m["left_pos_err_mm"], 2.5)
        self.assertLess(m["right_pos_err_mm"], 2.5)
        self.assertLess(m["left_ori_err_rad"], 0.03)
        self.assertLess(m["right_ori_err_rad"], 0.03)

        # Verify all 29 joints are present and strictly within 0.90x soft limits
        targets = out["joint_targets"]
        self.assertEqual(len(targets), 29)
        for jname in G1_29DOF_JOINT_NAMES:
            jlim = ret.urdf_limits.joints[jname]
            val = targets[jname]
            self.assertTrue(math.isfinite(val))
            if jlim.soft_lower is not None:
                self.assertGreaterEqual(val, float(jlim.soft_lower) - 1e-6)
            if jlim.soft_upper is not None:
                self.assertLessEqual(val, float(jlim.soft_upper) + 1e-6)

    def test_half_turn_180_deg_does_not_falsely_converge(self) -> None:
        # Regression test: 180-degree flipped wrist orientation at exact same position must NOT falsely converge at iter 1
        from sonic_quest3_teleop.ik_retargeter import _orientation_error, quat_to_mat3

        # Direct SO(3) log check at exact pi rotation (skew part vanishes, diagonal recovery must give norm == pi)
        e_pi = _orientation_error(quat_to_mat3(0.0, 0.0, 0.0, 1.0), quat_to_mat3(1.0, 0.0, 0.0, 0.0))
        self.assertAlmostEqual(math.sqrt(e_pi[0] ** 2 + e_pi[1] ** 2 + e_pi[2] ** 2), math.pi, places=4)

        ret = G1DualArmRetargeter()
        l_base = Pose6D(0.27, 0.21, 0.19)
        r_base = Pose6D(0.27, -0.21, 0.19)
        sol = ret.solve_dual_arm(l_base, r_base)
        q_l = [sol["joint_targets"][n] for n in LEFT_ARM_JOINTS]
        flipped = Pose6D(0.27, 0.21, 0.19, 1.0, 0.0, 0.0, 0.0)
        res = ret.solve_arm("left", flipped, q_init=q_l)
        self.assertGreater(res.iterations, 1, "180-deg flipped orientation falsely converged in 1 iter!")
        self.assertLess(res.ori_err_rad, 1.0)

    def test_unreachable_pose_bounded_within_limits(self) -> None:
        ret = G1DualArmRetargeter()
        far_l = Pose6D(2.5, 1.5, 2.0)
        far_r = Pose6D(-1.5, -2.0, -1.0)
        out = ret.solve_dual_arm(far_l, far_r, waist_yaw=5.0)
        for jname, val in out["joint_targets"].items():
            self.assertTrue(math.isfinite(val))
            jlim = ret.urdf_limits.joints[jname]
            if jlim.soft_lower is not None:
                self.assertGreaterEqual(val, float(jlim.soft_lower) - 1e-6)
            if jlim.soft_upper is not None:
                self.assertLessEqual(val, float(jlim.soft_upper) + 1e-6)

    def test_velocity_slew_clamping_enforced(self) -> None:
        ret = G1DualArmRetargeter()
        prev = ret.urdf_limits.clamp_joint_targets(ret.default_29dof_targets())["clamped_exact"]
        out = ret.solve_dual_arm(
            Pose6D(0.32, 0.25, 0.35, *rpy_to_quat(0.0, -0.4, 0.0)),
            Pose6D(0.32, -0.25, 0.35, *rpy_to_quat(0.0, -0.4, 0.0)),
            waist_yaw=0.8,
            prev_positions=prev,
            dt_s=0.01,
        )
        # With dt=0.01s, waist_yaw must be slew-rate clamped well below 0.8 rad
        self.assertLess(abs(out["joint_targets"]["waist_yaw_joint"]), 0.25)
        self.assertTrue(any("velocity_soft_limit" in ev.get("reasons", []) for ev in out["clamped_events"]))
        # Post-clamp metrics must reflect slew-clamped state (not pre-clamp convergence)
        self.assertFalse(out["metrics"]["left_converged"])


class TestSimBackend(unittest.TestCase):
    def test_sim_backend_tracks_and_estops(self) -> None:
        ret = G1DualArmRetargeter()
        sim = SimBackend(initial_positions=ret.default_29dof_targets())
        sim.connect()
        targets = ret.default_29dof_targets()
        targets["left_elbow_joint"] = 0.9
        for _ in range(25):
            st = sim.apply_targets(targets, active=True, dt_s=0.02)
        self.assertGreater(st["arm_sdk_weight"], 0.1)
        self.assertAlmostEqual(st["joint_positions"]["left_elbow_joint"], 0.9, places=2)

        est = sim.damping_estop()
        self.assertTrue(est["damping_active"])
        self.assertEqual(est["arm_sdk_weight"], 0.0)
        self.assertEqual(est["joint_velocities"]["left_elbow_joint"], 0.0)
        sim.close()


@unittest.skipUnless(HAS_MUJOCO, "optional mujoco package not installed in this Python")
class TestMujocoBackendRealPhysics(unittest.TestCase):
    def test_fk_matches_real_mujoco_geometry_sub_millimeter(self) -> None:
        import mujoco  # type: ignore

        mj = MujocoBackend(mjcf_path=default_g1_mjcf_path(), headless=True)
        mj.connect()
        try:
            waist_yaw = 0.27
            q_left = [-0.45, 0.35, 0.20, 0.72, -0.30, 0.25, -0.18]
            q_right = [-0.38, -0.42, -0.25, 0.65, 0.28, -0.22, 0.15]

            mj._data.qpos[mj._joint_qpos_adr["waist_yaw_joint"]] = waist_yaw
            for name, val in zip(LEFT_ARM_JOINTS, q_left):
                mj._data.qpos[mj._joint_qpos_adr[name]] = val
            for name, val in zip(RIGHT_ARM_JOINTS, q_right):
                mj._data.qpos[mj._joint_qpos_adr[name]] = val

            mujoco.mj_forward(mj._model, mj._data)
            st = mj.read_state()

            fk_l, _, _, _ = fk_arm_chain("left", q_left, waist_rpy=(0.0, 0.0, waist_yaw))
            fk_r, _, _, _ = fk_arm_chain("right", q_right, waist_rpy=(0.0, 0.0, waist_yaw))
            mj_l = st["mujoco_sites"]["ee_left_pelvis"]
            mj_r = st["mujoco_sites"]["ee_right_pelvis"]

            err_l = math.sqrt(sum((fk_l[i] - mj_l[i]) ** 2 for i in range(3)))
            err_r = math.sqrt(sum((fk_r[i] - mj_r[i]) ** 2 for i in range(3)))
            self.assertLess(err_l, 0.0005, f"Left FK vs MuJoCo mismatch: {err_l:.6f} m")
            self.assertLess(err_r, 0.0005, f"Right FK vs MuJoCo mismatch: {err_r:.6f} m")
        finally:
            mj.close()

    def test_real_mujoco_sim_demo_end_to_end(self) -> None:
        rep = run_sim_demo(backend_name="mujoco", steps=40)
        self.assertTrue(rep["passed"], f"MuJoCo sim-demo failed: {rep}")
        self.assertEqual(rep["backend"], "mujoco")
        self.assertEqual(rep["final_estop_state"], STATE_DAMPING_ESTOP)
        self.assertTrue(rep["estop_latched"])
        self.assertLess(rep["ik_metrics"]["left_pos_err_mm"], 2.5)
        self.assertLess(rep["ik_metrics"]["right_pos_err_mm"], 2.5)

        sites = rep["active_backend_state"]["mujoco_sites"]
        self.assertIn("ee_left_pelvis", sites)
        self.assertIn("ee_right_pelvis", sites)
        # Verify real MuJoCo physics moved both end-effectors near goal (0.28, +/-0.22, 0.20)
        l_err = math.sqrt(
            (sites["ee_left_pelvis"][0] - 0.28) ** 2
            + (sites["ee_left_pelvis"][1] - 0.22) ** 2
            + (sites["ee_left_pelvis"][2] - 0.20) ** 2
        )
        r_err = math.sqrt(
            (sites["ee_right_pelvis"][0] - 0.28) ** 2
            + (sites["ee_right_pelvis"][1] + 0.22) ** 2
            + (sites["ee_right_pelvis"][2] - 0.20) ** 2
        )
        self.assertLess(l_err, 0.035, f"MuJoCo left EE tracking error too large: {l_err:.4f} m")
        self.assertLess(r_err, 0.035, f"MuJoCo right EE tracking error too large: {r_err:.4f} m")


class TestSdk2ArmBackend(unittest.TestCase):
    def test_refuses_without_hardware_estop(self) -> None:
        with self.assertRaises(InputValidationError) as ctx:
            Sdk2ArmBackend(interface="eth0", i_have_hardware_estop=False)
        self.assertEqual(ctx.exception.code, "HARDWARE_ESTOP_REQUIRED")

    def test_mock_sdk2_refuses_without_low_state_and_publishes_when_fresh(self) -> None:
        adapter = _MockSdk2Adapter()
        sdk = Sdk2ArmBackend(
            interface="eth0",
            domain_id=0,
            i_have_hardware_estop=True,
            kp=60.0,
            kd=1.5,
            weight_rate=0.2,
            sdk2_adapter=adapter,
        )
        sdk.connect()
        try:
            ret = G1DualArmRetargeter()
            targets = ret.default_29dof_targets()
            targets["left_elbow_joint"] = 0.55
            targets["right_elbow_joint"] = 0.65

            # Must refuse to arm without fresh rt/lowstate feedback!
            with self.assertRaises(RuntimeError):
                sdk.apply_targets(targets, active=True, dt_s=0.05)

            # Inject fresh LowState -> now arming & smooth weight ramp succeed
            adapter.subs["rt/lowstate"].cb(_MockLowState(0.1))
            pub = adapter.pubs["rt/arm_sdk"]
            pub.messages.clear()
            adapter.crc.calls = 0

            sdk.apply_targets(targets, active=True, dt_s=0.05)
            sdk.apply_targets(targets, active=True, dt_s=0.05)

            self.assertEqual(len(pub.messages), 2)
            # Weight ramps at <= 0.2/s: 0.05s -> 0.01, 0.10s -> 0.02
            self.assertAlmostEqual(pub.messages[0].motor_cmd[G1_ARM_SDK_WEIGHT_INDEX].q, 0.01, places=5)
            self.assertAlmostEqual(pub.messages[1].motor_cmd[G1_ARM_SDK_WEIGHT_INDEX].q, 0.02, places=5)
            self.assertAlmostEqual(pub.messages[1].motor_cmd[G1_JOINT_INDEX["left_elbow_joint"]].q, 0.55, places=5)
            self.assertAlmostEqual(pub.messages[1].motor_cmd[G1_JOINT_INDEX["right_elbow_joint"]].q, 0.65, places=5)
            self.assertEqual(pub.messages[1].motor_cmd[G1_JOINT_INDEX["left_elbow_joint"]].kp, 60.0)
            self.assertEqual(pub.messages[1].motor_cmd[G1_JOINT_INDEX["left_elbow_joint"]].kd, 1.5)
            self.assertEqual(pub.messages[1].motor_cmd[G1_JOINT_INDEX["left_elbow_joint"]].dq, 0.0)
            self.assertEqual(adapter.crc.calls, 2)

            # Dead-man release immediately drops arm_sdk weight to 0.0
            st_rel = sdk.apply_targets(targets, active=False, dt_s=0.05)
            self.assertTrue(st_rel["arm_sdk_released"])
            self.assertEqual(st_rel["arm_sdk_weight"], 0.0)

            # Failed DDS write raises and latches release
            pub.write_return = False
            with self.assertRaises(RuntimeError):
                sdk.apply_targets(targets, active=True, dt_s=0.05)
            self.assertFalse(sdk.last_write_confirmed)
            pub.write_return = True

            sdk.damping_estop()
            last = pub.messages[-1]
            self.assertEqual(last.motor_cmd[G1_ARM_SDK_WEIGHT_INDEX].q, 0.0)
            self.assertEqual(last.motor_cmd[G1_JOINT_INDEX["left_elbow_joint"]].kp, 0.0)
            self.assertEqual(last.motor_cmd[G1_JOINT_INDEX["left_elbow_joint"]].kd, 8.0)
        finally:
            sdk.close()
        self.assertTrue(adapter.pubs["rt/arm_sdk"].closed)

    def test_rejects_non_finite_joint_target(self) -> None:
        adapter = _MockSdk2Adapter()
        sdk = Sdk2ArmBackend(i_have_hardware_estop=True, sdk2_adapter=adapter)
        sdk.connect()
        adapter.subs["rt/lowstate"].cb(_MockLowState(0.0))
        try:
            with self.assertRaises(InputValidationError):
                sdk.apply_targets({"left_elbow_joint": float("nan")}, active=True, dt_s=0.02)
        finally:
            sdk.close()


class TestWebTeleopServer(unittest.TestCase):
    def _req(self, url: str, method: str = "GET", body: bytes | None = None, headers: dict | None = None):
        req = urllib.request.Request(url, data=body, method=method)
        if body is not None:
            req.add_header("Content-Type", "application/json")
        if headers:
            for k, v in headers.items():
                req.add_header(k, v)
        with urllib.request.urlopen(req, timeout=3.0) as resp:
            return resp.status, resp.read()

    def test_auth_token_gates_pose_but_never_estop(self) -> None:
        ctrl = TeleopSessionController(watchdog_ms=250)
        ctrl.start()
        srv = create_teleop_http_server(ctrl, host="127.0.0.1", port=0, auth_token="secret-test-token")
        port = srv.server_address[1]
        base = f"http://127.0.0.1:{port}"
        th = threading.Thread(target=srv.serve_forever, daemon=True)
        th.start()
        try:
            pose_body = json.dumps({
                "deadman_pressed": True,
                "left_hand": {"x": 0.27, "y": 0.21, "z": 0.19},
                "right_hand": {"x": 0.27, "y": -0.21, "z": 0.19},
            }).encode("utf-8")
            with self.assertRaises(urllib.error.HTTPError) as err:
                self._req(f"{base}/api/v1/pose", method="POST", body=pose_body)
            self.assertEqual(err.exception.code, 401)

            # With valid token -> 200 ACTIVE
            code, raw = self._req(f"{base}/api/v1/pose", method="POST", body=pose_body, headers={"X-Teleop-Token": "secret-test-token"})
            self.assertEqual(code, 200)
            self.assertEqual(json.loads(raw)["watchdog_state"], STATE_ACTIVE)

            # E-stop MUST succeed with NO token!
            code, raw = self._req(f"{base}/api/v1/estop", method="POST", body=b"")
            self.assertEqual(code, 200)
            self.assertEqual(json.loads(raw)["watchdog_state"], STATE_DAMPING_ESTOP)
        finally:
            srv.shutdown()
            srv.server_close()
            ctrl.stop()

    def test_http_ui_pose_estop_reset_and_watchdog_timeout(self) -> None:
        ctrl = TeleopSessionController(watchdog_ms=140)
        ctrl.start()
        srv = create_teleop_http_server(ctrl, host="127.0.0.1", port=0)
        port = srv.server_address[1]
        base = f"http://127.0.0.1:{port}"
        th = threading.Thread(target=srv.serve_forever, daemon=True)
        th.start()
        try:
            # 1. HTML UI loads
            code, html = self._req(f"{base}/")
            self.assertEqual(code, 200)
            self.assertIn(b"Connect Meta Quest 3 WebXR", html)
            self.assertIn(b"EMERGENCY DAMPING STOP", html)

            # 2. Initial state is SAFE_HOLD
            code, raw = self._req(f"{base}/api/v1/state")
            self.assertEqual(code, 200)
            self.assertEqual(json.loads(raw)["watchdog_state"], STATE_SAFE_HOLD)

            # 3. Active pose tracking over 50 Hz stream (respecting URDF 0.90x velocity slew limits)
            pose_body = json.dumps({
                "deadman_pressed": True,
                "estop_requested": False,
                "waist_yaw": 0.15,
                "left_hand": {"x": 0.27, "y": 0.21, "z": 0.19, "roll": 0.0, "pitch": -0.2, "yaw": 0.0},
                "right_hand": {"x": 0.27, "y": -0.21, "z": 0.19, "roll": 0.0, "pitch": -0.2, "yaw": 0.0},
            }).encode("utf-8")
            st = {}
            for _ in range(15):
                code, raw = self._req(f"{base}/api/v1/pose", method="POST", body=pose_body)
                self.assertEqual(code, 200)
                st = json.loads(raw)
                time.sleep(0.02)
            self.assertEqual(st["watchdog_state"], STATE_ACTIVE)
            self.assertLess(st["ik_metrics"]["left_pos_err_mm"], 2.5)

            # 4. Malformed bool coordinate rejected with HTTP 400
            bad_body = json.dumps({
                "deadman_pressed": True,
                "left_hand": {"x": True, "y": 0.2, "z": 0.15},
            }).encode("utf-8")
            with self.assertRaises(urllib.error.HTTPError) as http_err:
                self._req(f"{base}/api/v1/pose", method="POST", body=bad_body)
            self.assertEqual(http_err.exception.code, 400)

            # 5. Unconditional E-stop succeeds even with malformed body
            code, raw = self._req(f"{base}/api/v1/estop", method="POST", body=b"{not-json")
            self.assertEqual(code, 200)
            st = json.loads(raw)
            self.assertEqual(st["watchdog_state"], STATE_DAMPING_ESTOP)
            self.assertTrue(st["estop_latched"])

            # 6. Explicit reset + deadman release re-arm -> ACTIVE
            reset_body = json.dumps({"operator_confirmed": True, "deadman_released": True}).encode("utf-8")
            code, raw = self._req(f"{base}/api/v1/reset", method="POST", body=reset_body)
            self.assertEqual(code, 200)
            self.assertTrue(json.loads(raw)["reset_accepted"])
            time.sleep(0.13)  # > max_clock_skew_ms (100 ms)

            rel_body = json.dumps({"deadman_pressed": False, "estop_requested": False}).encode("utf-8")
            code, raw = self._req(f"{base}/api/v1/pose", method="POST", body=rel_body)
            self.assertEqual(json.loads(raw)["watchdog_state"], STATE_SAFE_HOLD)

            code, raw = self._req(f"{base}/api/v1/pose", method="POST", body=pose_body)
            self.assertEqual(json.loads(raw)["watchdog_state"], STATE_ACTIVE)

            # 7. Silence timeout auto-latches DAMPING_ESTOP via background watchdog
            time.sleep(0.24)
            code, raw = self._req(f"{base}/api/v1/state")
            st = json.loads(raw)
            self.assertEqual(st["watchdog_state"], STATE_DAMPING_ESTOP)
            self.assertTrue(st["estop_latched"])
        finally:
            srv.shutdown()
            srv.server_close()
            ctrl.stop()


class TestCliV2(unittest.TestCase):
    def test_cli_solve_ik_and_sim_demo(self) -> None:
        buf = io.StringIO()
        with redirect_stdout(buf):
            rc = cli_main(["solve-ik", "--left", "0.27,0.21,0.19", "--right", "0.27,-0.21,0.19", "--waist-yaw", "0.1"])
        self.assertEqual(rc, 0)
        out = json.loads(buf.getvalue())
        self.assertTrue(out["passed"])
        self.assertLess(out["metrics"]["left_pos_err_mm"], 2.5)
        self.assertEqual(len(out["joint_targets"]), 29)

        buf2 = io.StringIO()
        with redirect_stdout(buf2):
            rc2 = cli_main(["sim-demo", "--backend", "sim", "--steps", "10"])
        self.assertEqual(rc2, 0)
        out2 = json.loads(buf2.getvalue())
        self.assertTrue(out2["passed"])
        self.assertEqual(out2["final_estop_state"], STATE_DAMPING_ESTOP)

    def test_cli_serve_sdk2_refuses_without_estop_flag(self) -> None:
        buf = io.StringIO()
        with redirect_stdout(buf):
            rc = cli_main(["serve", "--backend", "sdk2", "--iface", "eth0"])
        self.assertEqual(rc, 2)
        out = json.loads(buf.getvalue())
        self.assertEqual(out["error_code"], "HARDWARE_ESTOP_REQUIRED")


if __name__ == "__main__":
    unittest.main()
