import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from sonic_quest3_teleop.cli import main as cli_main
from sonic_quest3_teleop.preflight import audit_sonic_deploy_bundle
from sonic_quest3_teleop.protocol import (
    Pose6D,
    Quest3TeleopFrame,
    TeleopSafetyBridge,
    decode_zmq_envelope,
    encode_zmq_envelope,
)


def _valid_frame(seq: int = 1, ts: int = 1000, deadman: bool = True, estop: bool = False) -> Quest3TeleopFrame:
    return Quest3TeleopFrame(
        seq=seq,
        timestamp_ms=ts,
        head=Pose6D(0.0, 0.0, 0.55),
        left_hand=Pose6D(0.30, 0.22, 0.12),
        right_hand=Pose6D(0.30, -0.22, 0.12),
        deadman_pressed=deadman,
        estop_requested=estop,
        root_vx=0.4,
        root_vy=0.1,
        root_vyaw=0.2,
    )


def _valid_config(profile: str = "g1_29dof") -> dict:
    dof = 29 if profile == "g1_29dof" else 31
    return {
        "robot_profile": profile,
        "dds_interface": "enp3s0",
        "quest3_zmq_endpoint": "tcp://127.0.0.1:5555",
        "estop_max_latency_ms": 20.0,
        "fall_tilt_grav_z": -0.5,
        "handover_blend_s": 0.5,
        "neutral_stance_rad": [0.0] * dof,
        "joint_abs_limits_rad": [2.0] * dof,
    }


class TestSonicQuest3Teleop(unittest.TestCase):
    def test_01_zmq_envelope_roundtrip(self):
        frame = _valid_frame()
        parts = encode_zmq_envelope(frame)
        self.assertEqual(len(parts), 2)
        decoded = decode_zmq_envelope(parts)
        self.assertEqual(decoded.seq, frame.seq)
        self.assertAlmostEqual(decoded.left_hand.x, 0.30)

    def test_02_wrong_zmq_topic_rejected(self):
        parts = encode_zmq_envelope(_valid_frame(), topic="other.topic")
        with self.assertRaises(ValueError):
            decode_zmq_envelope(parts, expected_topic="quest3.teleop.v1")

    def test_03_valid_frame_forwards_and_clamps_workspace(self):
        bridge = TeleopSafetyBridge()
        frame = Quest3TeleopFrame(
            seq=1,
            timestamp_ms=1000,
            head=Pose6D(0.0, 0.0, 0.55),
            left_hand=Pose6D(1.50, 0.20, 0.10),
            right_hand=Pose6D(0.30, -0.20, 0.10),
            deadman_pressed=True,
            root_vx=1.8,
        )
        res = bridge.process_frame(frame, now_ms=1025)
        self.assertTrue(res["forward"])
        self.assertTrue(res["clamped"])
        self.assertEqual(res["left_hand"]["x"], 0.65)
        self.assertEqual(res["root_vel"][0], 0.6)

    def test_04_deadman_released_holds_safely(self):
        bridge = TeleopSafetyBridge()
        res = bridge.process_frame(_valid_frame(deadman=False), now_ms=1010)
        self.assertFalse(res["forward"])
        self.assertEqual(res["action"], "SAFE_HOLD")

    def test_05_stale_frame_rejected_fail_closed(self):
        bridge = TeleopSafetyBridge(max_age_ms=80)
        res = bridge.process_frame(_valid_frame(ts=1000), now_ms=1200)
        self.assertFalse(res["forward"])
        self.assertIn("stale_frame", res["reason"])

    def test_06_estop_unconditional_and_latched(self):
        bridge = TeleopSafetyBridge()
        res = bridge.process_frame(_valid_frame(seq=1, ts=0, deadman=False, estop=True), now_ms=99999)
        self.assertTrue(res["estop_latched"])
        self.assertEqual(res["action"], "ESTOP_HOLD")
        res2 = bridge.process_frame(_valid_frame(seq=2, ts=100000, deadman=True, estop=False), now_ms=100010)
        self.assertFalse(res2["forward"])
        self.assertTrue(res2["estop_latched"])
        self.assertFalse(bridge.clear_estop(operator_confirmed=True, deadman_released=False))
        self.assertTrue(bridge.clear_estop(operator_confirmed=True, deadman_released=True))

    def test_07_non_unit_quaternion_rejected(self):
        bridge = TeleopSafetyBridge()
        bad = Quest3TeleopFrame(
            seq=1,
            timestamp_ms=1000,
            head=Pose6D(0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0),
            left_hand=Pose6D(0.3, 0.2, 0.1),
            right_hand=Pose6D(0.3, -0.2, 0.1),
            deadman_pressed=True,
        )
        res = bridge.process_frame(bad, now_ms=1010)
        self.assertFalse(res["forward"])
        self.assertIn("unit-norm", res["reason"])

    def test_08_preflight_passes_clean_g1_and_h2x(self):
        self.assertTrue(audit_sonic_deploy_bundle(_valid_config("g1_29dof"))["passed"])
        self.assertTrue(audit_sonic_deploy_bundle(_valid_config("h2x_31dof"))["passed"])

    def test_09_preflight_rejects_soft_limit_violation(self):
        cfg = _valid_config("g1_29dof")
        cfg["neutral_stance_rad"][3] = 1.90
        rep = audit_sonic_deploy_bundle(cfg)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("0.90x soft limit" in e for e in rep["errors"]))

    def test_10_preflight_rejects_auto_nic_and_slow_estop(self):
        cfg = _valid_config("g1_29dof")
        cfg["dds_interface"] = "auto"
        cfg["estop_max_latency_ms"] = 120.0
        rep = audit_sonic_deploy_bundle(cfg)
        self.assertFalse(rep["passed"])
        self.assertGreaterEqual(len(rep["errors"]), 2)

    def test_11_preflight_blocks_bundled_weights(self):
        with tempfile.TemporaryDirectory() as td:
            p = Path(td)
            (p / "policy.onnx").write_bytes(b"stub")
            rep = audit_sonic_deploy_bundle(_valid_config("g1_29dof"), bundle_dir=p)
            self.assertFalse(rep["passed"])
            self.assertIn("policy.onnx", rep["weight_files_found"])

    def test_12_cli_preflight_and_simulate_bridge_exit_zero(self):
        sample = Path(__file__).resolve().parents[1] / "examples" / "sample_sonic_deploy_config.json"
        self.assertEqual(cli_main(["preflight", "--config", str(sample)]), 0)
        self.assertEqual(cli_main(["simulate-bridge"]), 0)

    # --- Regression tests from independent security audit ---
    def test_13_string_deadman_and_unsupported_schema_rejected(self):
        raw = _valid_frame().to_dict()
        raw["deadman_pressed"] = "false"
        with self.assertRaises(ValueError):
            Quest3TeleopFrame.from_dict(raw)

        raw2 = _valid_frame().to_dict()
        raw2["schema"] = "unknown/9.9"
        with self.assertRaises(ValueError):
            Quest3TeleopFrame.from_dict(raw2)

        bridge = TeleopSafetyBridge()
        f_bad_deadman = Quest3TeleopFrame(
            seq=1, timestamp_ms=1000, head=Pose6D(0, 0, 0.5), left_hand=Pose6D(0.3, 0.2, 0.1),
            right_hand=Pose6D(0.3, -0.2, 0.1), deadman_pressed="true",  # type: ignore[arg-type]
        )
        res = bridge.process_frame(f_bad_deadman, now_ms=1010)
        self.assertFalse(res["forward"])
        self.assertEqual(res["reason"], "invalid_deadman_type")

    def test_14_non_finite_root_velocity_rejected_fail_closed(self):
        bridge = TeleopSafetyBridge()
        for bad_val in (math.nan, math.inf, -math.inf):
            f = Quest3TeleopFrame(
                seq=1, timestamp_ms=1000, head=Pose6D(0, 0, 0.5), left_hand=Pose6D(0.3, 0.2, 0.1),
                right_hand=Pose6D(0.3, -0.2, 0.1), deadman_pressed=True, root_vx=bad_val,
            )
            res = bridge.process_frame(f, now_ms=1010)
            self.assertFalse(res["forward"])
            self.assertEqual(res["root_vel"], [0.0, 0.0, 0.0])

    def test_15_preflight_rejects_nan_latency_tilt_blend(self):
        cfg = _valid_config("g1_29dof")
        cfg["estop_max_latency_ms"] = math.nan
        cfg["fall_tilt_grav_z"] = math.nan
        cfg["handover_blend_s"] = math.inf
        rep = audit_sonic_deploy_bundle(cfg)
        self.assertFalse(rep["passed"])
        self.assertGreaterEqual(len(rep["errors"]), 3)

    def test_16_preflight_rejects_null_nic_and_empty_tcp_endpoint(self):
        cfg = _valid_config("g1_29dof")
        cfg["dds_interface"] = None
        cfg["quest3_zmq_endpoint"] = "tcp://"
        rep = audit_sonic_deploy_bundle(cfg)
        self.assertFalse(rep["passed"])
        self.assertGreaterEqual(len(rep["errors"]), 2)

    def test_17_preflight_rejects_regular_file_as_bundle_dir(self):
        with tempfile.TemporaryDirectory() as td:
            fp = Path(td) / "not_a_dir.txt"
            fp.write_text("hi", encoding="utf-8")
            rep = audit_sonic_deploy_bundle(_valid_config("g1_29dof"), bundle_dir=fp)
            self.assertFalse(rep["passed"])
            self.assertTrue(any("must be a directory" in e for e in rep["errors"]))

    def test_18_preflight_rejects_unhashable_list_robot_profile(self):
        cfg = _valid_config("g1_29dof")
        cfg["robot_profile"] = ["g1_29dof"]
        rep = audit_sonic_deploy_bundle(cfg)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("robot_profile" in e for e in rep["errors"]))


if __name__ == "__main__":
    unittest.main()
