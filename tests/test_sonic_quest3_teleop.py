import decimal
import io
import json
import math
import socket
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from fractions import Fraction
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from sonic_quest3_teleop import __version__
from sonic_quest3_teleop.cli import main as cli_main
from sonic_quest3_teleop.io_safety import InputValidationError, read_text_bounded, validate_safety_scale
from sonic_quest3_teleop.preflight import audit_sonic_deploy_bundle
from sonic_quest3_teleop.protocol import (
    Pose6D,
    Quest3TeleopFrame,
    TeleopSafetyBridge,
    decode_zmq_envelope,
    encode_zmq_envelope,
)
from sonic_quest3_teleop.transport_bridge import (
    LOOPBACK_HOST,
    LoopbackUdpReceiver,
    LoopbackUdpSender,
    decode_udp_packet,
    encode_udp_packet,
    run_loopback_demo,
)
from sonic_quest3_teleop.urdf_limits import (
    DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML,
    parse_urdf_limits_file,
    parse_urdf_limits_xml,
)
from sonic_quest3_teleop.watchdog import (
    STATE_ACTIVE,
    STATE_DAMPING_ESTOP,
    STATE_SAFE_HOLD,
    TeleopRuntimeWatchdog,
    TeleopWatchdogConfig,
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
    # --- Preserved v1.0.0 tests (01..18) ---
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
            p = Path(td).resolve()
            (p / "policy.onnx").write_bytes(b"stub")
            rep = audit_sonic_deploy_bundle(_valid_config("g1_29dof"), bundle_dir=p)
            self.assertFalse(rep["passed"])
            self.assertIn("policy.onnx", rep["weight_files_found"])

    def test_12_cli_preflight_and_simulate_bridge_exit_zero(self):
        sample = Path(__file__).resolve().parents[1] / "examples" / "sample_sonic_deploy_config.json"
        with redirect_stdout(io.StringIO()):
            self.assertEqual(cli_main(["preflight", "--config", str(sample)]), 0)
            self.assertEqual(cli_main(["simulate-bridge"]), 0)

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
            fp = Path(td).resolve() / "not_a_dir.txt"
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

    # --- New v1.1.0 & zero-trust hardening tests (19..48) ---
    def test_19_version_and_exact_safety_scale(self):
        self.assertEqual(__version__, "1.1.0")
        self.assertEqual(validate_safety_scale("0.90"), Fraction(9, 10))
        self.assertEqual(validate_safety_scale(0.90), Fraction(9, 10))
        with self.assertRaises(InputValidationError):
            validate_safety_scale("0")
        with self.assertRaises(InputValidationError):
            validate_safety_scale("1.05")

    def test_20_urdf_parses_g1_29dof_and_h2x_31dof_fixtures(self):
        root = Path(__file__).resolve().parents[1] / "examples"
        g1 = parse_urdf_limits_file(root / "g1_29dof_synthetic.urdf", safety_scale="0.90", root_dir=root)
        h2x = parse_urdf_limits_file(root / "h2x_31dof_synthetic.urdf", safety_scale="0.90", root_dir=root)
        self.assertEqual(len(g1.actuated_joint_names), 29)
        self.assertEqual(len(h2x.actuated_joint_names), 31)
        self.assertEqual(g1.joints["left_hip_pitch_joint"].soft_upper, Fraction(198, 100))
        knee = g1.joints["left_knee_joint"]
        self.assertEqual(knee.soft_lower, Fraction(12, 100))
        self.assertEqual(knee.soft_upper, Fraction(228, 100))
        self.assertFalse(g1.joints["imu_fixed_joint"].actuated)
        # Immutable MappingProxyType enforcement
        with self.assertRaises(TypeError):
            g1.joints["injected"] = knee  # type: ignore[index]

    def test_21_urdf_rejects_xml_dtd_xxe_and_lone_surrogate(self):
        evil_xml = '<?xml version="1.0"?><!DOCTYPE robot [<!ENTITY x "boom">]><robot name="r"><joint name="j" type="revolute"><limit lower="-1" upper="1" velocity="1" effort="1"/></joint></robot>'
        with self.assertRaises(InputValidationError) as ctx:
            parse_urdf_limits_xml(evil_xml)
        self.assertEqual(ctx.exception.code, "XML_DTD_REJECTED")
        with self.assertRaises(InputValidationError) as c2:
            parse_urdf_limits_xml("<robot name='\ud800'/>")
        self.assertEqual(c2.exception.code, "INVALID_UNICODE_SURROGATE")

    def test_22_urdf_rejects_bad_limits_duplicate_limit_and_bad_identifiers(self):
        bad_range = '<robot name="r"><joint name="j1" type="revolute"><limit lower="1.0" upper="1.0" velocity="2" effort="5"/></joint></robot>'
        with self.assertRaises(InputValidationError):
            parse_urdf_limits_xml(bad_range)
        bad_ws = '<robot name="r"><joint name="j 1" type="revolute"><limit lower="-1" upper="1" velocity="2" effort="5"/></joint></robot>'
        with self.assertRaises(InputValidationError):
            parse_urdf_limits_xml(bad_ws)
        dup_lim = '<robot name="r"><joint name="j1" type="revolute"><limit lower="-1" upper="1" velocity="2" effort="5"/><limit lower="-2" upper="2" velocity="2" effort="5"/></joint></robot>'
        with self.assertRaises(InputValidationError) as ctx:
            parse_urdf_limits_xml(dup_lim)
        self.assertEqual(ctx.exception.code, "DUPLICATE_URDF_LIMIT")

    def test_23_urdf_clamps_soft_position_velocity_and_inward_float(self):
        table = parse_urdf_limits_xml(DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML, safety_scale="0.90")
        res_pos = table.clamp_joint_targets({"left_hip_pitch_joint": 2.15})
        self.assertTrue(res_pos["any_clamped"])
        # Delivered float MUST never exceed exact soft_upper
        delivered = res_pos["clamped_positions"]["left_hip_pitch_joint"]
        self.assertLessEqual(Fraction(delivered), table.joints["left_hip_pitch_joint"].soft_upper)
        self.assertEqual(res_pos["clamped_exact"]["left_hip_pitch_joint"], Fraction(delivered))

        res_vel = table.clamp_joint_targets(
            {"left_hip_pitch_joint": 1.0},
            prev_positions={"left_hip_pitch_joint": Fraction(0)},
            dt_s="0.02",
        )
        self.assertTrue(res_vel["any_clamped"])
        self.assertLessEqual(Fraction(res_vel["clamped_positions"]["left_hip_pitch_joint"]), Fraction(252, 1000))

    def test_24_urdf_rejects_unknown_fixed_missing_baseline_and_disjoint_envelope(self):
        table = parse_urdf_limits_xml(DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML)
        with self.assertRaises(InputValidationError) as c1:
            table.clamp_joint_targets({"nonexistent_joint": 0.1})
        self.assertEqual(c1.exception.code, "UNKNOWN_JOINT")
        with self.assertRaises(InputValidationError) as c2:
            table.clamp_joint_targets({"imu_fixed_joint": 0.1})
        self.assertEqual(c2.exception.code, "NON_ACTUATED_JOINT")
        with self.assertRaises(InputValidationError) as c3:
            table.clamp_joint_targets({"left_hip_pitch_joint": 0.1}, prev_positions={}, dt_s="0.02")
        self.assertEqual(c3.exception.code, "MISSING_VELOCITY_BASELINE")
        # Previous position way outside soft_upper such that velocity step cannot reach soft_upper
        with self.assertRaises(InputValidationError) as c4:
            table.clamp_joint_targets(
                {"left_hip_pitch_joint": 1.0},
                prev_positions={"left_hip_pitch_joint": Fraction(5, 1)},
                dt_s="0.01",
            )
        self.assertEqual(c4.exception.code, "DISJOINT_LIMIT_ENVELOPE")

    def test_25_watchdog_dropout_timeout_latches_damping_estop(self):
        wd = TeleopRuntimeWatchdog(config=TeleopWatchdogConfig(watchdog_ms=50))
        r1 = wd.ingest_frame(_valid_frame(seq=1, ts=1000), now_ms=1005)
        self.assertTrue(r1["forward"])
        self.assertEqual(r1["state"], STATE_ACTIVE)
        r2 = wd.check_timeout(now_ms=1080)
        self.assertEqual(r2["state"], STATE_DAMPING_ESTOP)
        self.assertTrue(wd.estop_latched)
        self.assertIn("watchdog_timeout_ms=75", wd.latch_reason or "")
        r3 = wd.ingest_frame(_valid_frame(seq=2, ts=1090), now_ms=1095)
        self.assertFalse(r3["forward"])
        self.assertEqual(r3["state"], STATE_DAMPING_ESTOP)

    def test_26_watchdog_replay_and_out_of_order_seq_latches_damping_estop(self):
        wd = TeleopRuntimeWatchdog()
        self.assertTrue(wd.ingest_frame(_valid_frame(seq=5, ts=1000), now_ms=1005)["forward"])
        r_dup = wd.ingest_frame(_valid_frame(seq=5, ts=1020), now_ms=1025)
        self.assertEqual(r_dup["state"], STATE_DAMPING_ESTOP)
        self.assertIn("replay_or_out_of_order", r_dup["reason"])

    def test_27_watchdog_clock_skew_and_negative_clock_latch_damping_estop(self):
        wd = TeleopRuntimeWatchdog(config=TeleopWatchdogConfig(max_clock_skew_ms=40))
        r_future = wd.ingest_frame(_valid_frame(seq=1, ts=1200), now_ms=1000)
        self.assertEqual(r_future["state"], STATE_DAMPING_ESTOP)
        self.assertIn("clock_skew_exceeded", r_future["reason"])
        wd2 = TeleopRuntimeWatchdog()
        r_neg = wd2.ingest_frame(_valid_frame(seq=1, ts=-5), now_ms=-5)
        self.assertEqual(r_neg["state"], STATE_DAMPING_ESTOP)

    def test_28_watchdog_rate_limit_flood_and_unusable_config_rejected(self):
        with self.assertRaises(InputValidationError):
            TeleopWatchdogConfig(max_rate_hz=1, rate_window_ms=100)
        wd = TeleopRuntimeWatchdog(config=TeleopWatchdogConfig(watchdog_ms=500, max_rate_hz=10, rate_window_ms=1000))
        for seq in range(1, 11):
            r = wd.ingest_frame(_valid_frame(seq=seq, ts=1000 + seq * 10), now_ms=1000 + seq * 10)
            self.assertTrue(r["forward"])
        r_flood = wd.ingest_frame(_valid_frame(seq=11, ts=1110), now_ms=1110)
        self.assertEqual(r_flood["state"], STATE_DAMPING_ESTOP)
        self.assertIn("rate_limit_exceeded", r_flood["reason"])

    def test_29_watchdog_strict_clear_estop_and_post_reset_rearm_gate(self):
        wd = TeleopRuntimeWatchdog(config=TeleopWatchdogConfig(watchdog_ms=200, max_clock_skew_ms=100))
        # clear_estop returns False when NOT latched
        self.assertFalse(wd.clear_estop(operator_confirmed=True, deadman_released=True))
        r_hold = wd.ingest_frame(_valid_frame(seq=1, ts=1000, deadman=False), now_ms=1005)
        self.assertEqual(r_hold["state"], STATE_SAFE_HOLD)
        wd.trigger_damping_estop("test_estop")
        self.assertFalse(wd.clear_estop(operator_confirmed=1, deadman_released=True))  # type: ignore[arg-type]
        self.assertFalse(wd.clear_estop(operator_confirmed=True, deadman_released=False))
        self.assertTrue(wd.clear_estop(operator_confirmed=True, deadman_released=True))
        self.assertEqual(wd.state, STATE_SAFE_HOLD)
        # Two-arg reset anchors on first observation (now=1025); pre-window deadman=True stays SAFE_HOLD
        r_queued = wd.ingest_frame(_valid_frame(seq=2, ts=1020, deadman=True), now_ms=1025)
        self.assertFalse(r_queued["forward"])
        self.assertEqual(r_queued["reason"], "awaiting_post_reset_deadman_release")
        # Release frame still within anchor+max_clock_skew_ms (1025+100=1125) is ignored for rearm
        r_lead = wd.ingest_frame(_valid_frame(seq=3, ts=1120, deadman=False), now_ms=1125)
        self.assertEqual(r_lead["reason"], "pre_reset_frame_ignored_for_rearm")
        # Fresh post-reset deadman=False beyond anchor+max_clock_skew_ms (ts=1140 > 1125) clears gate
        self.assertEqual(wd.ingest_frame(_valid_frame(seq=4, ts=1140, deadman=False), now_ms=1145)["reason"], "deadman_released")
        self.assertTrue(wd.ingest_frame(_valid_frame(seq=5, ts=1160, deadman=True), now_ms=1165)["forward"])

    def test_30_udp_packet_codec_roundtrip_and_malformed_rejection(self):
        raw = encode_udp_packet(_valid_frame(seq=7, ts=2000), joint_targets={"left_knee_joint": 1.2})
        frame, jt = decode_udp_packet(raw)
        self.assertEqual(frame.seq, 7)
        self.assertEqual(float(jt["left_knee_joint"]), 1.2)
        with self.assertRaises(InputValidationError):
            decode_udp_packet(b'{"packet_schema":"guma_quest3_udp_packet/1.1","frame":{"a":NaN}}')
        with self.assertRaises(InputValidationError):
            decode_udp_packet(b'{"a":1,"a":2}')

    def test_31_udp_transport_rejects_non_loopback_hosts(self):
        with self.assertRaises(InputValidationError) as c1:
            LoopbackUdpReceiver(host="0.0.0.0", port=0)
        self.assertEqual(c1.exception.code, "NON_LOOPBACK_HOST_REJECTED")
        with self.assertRaises(InputValidationError) as c2:
            LoopbackUdpSender(target_port=5555, host="203.0.113.10")
        self.assertEqual(c2.exception.code, "NON_LOOPBACK_HOST_REJECTED")

    def test_32_real_udp_loopback_socket_send_recv_and_urdf_clamp(self):
        table = parse_urdf_limits_xml(DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML, safety_scale="0.90")
        with LoopbackUdpReceiver(
            urdf_limits=table,
            host=LOOPBACK_HOST,
            port=0,
            poll_timeout_s=0.1,
            initial_joint_positions={"left_hip_pitch_joint": Fraction(190, 100)},
        ) as rx:
            with LoopbackUdpSender(target_port=rx.port, host=LOOPBACK_HOST) as tx:
                tx.send_frame(_valid_frame(seq=1, ts=5000), joint_targets={"left_hip_pitch_joint": 2.18})
            res = rx.poll_once(now_ms=5005)
            self.assertTrue(res["forward"])
            self.assertTrue(res["urdf_clamped"])
            self.assertLessEqual(Fraction(res["urdf_joint_targets"]["left_hip_pitch_joint"]), Fraction(198, 100))

    def test_33_end_to_end_loopback_demo_trips_damping_estop_on_dropout(self):
        rep = run_loopback_demo(hz=50, frames=10, watchdog_ms=50, dropout_ms=130)
        self.assertTrue(rep["passed"], msg=json.dumps(rep))
        self.assertEqual(rep["transport"]["bind_host"], "127.0.0.1")
        self.assertEqual(rep["transport"]["frames_sent"], 10)
        self.assertEqual(rep["transport"]["frames_forwarded"], 10)
        self.assertGreaterEqual(rep["urdf_limiter"]["position_clamped_events"], 1)
        self.assertEqual(rep["watchdog"]["final_state"], STATE_DAMPING_ESTOP)
        self.assertTrue(rep["watchdog"]["estop_latched"])
        self.assertTrue(rep["teardown"]["sender_thread_joined"])

    def test_34_cli_check_urdf_and_loopback_demo_exit_zero(self):
        examples = Path(__file__).resolve().parents[1] / "examples"
        buf_u = io.StringIO()
        with redirect_stdout(buf_u):
            rc_u = cli_main(["check-urdf", str(examples / "g1_29dof_synthetic.urdf"), "--safety-scale", "0.90", "--strict"])
        self.assertEqual(rc_u, 0)
        parsed_u = json.loads(buf_u.getvalue())
        self.assertEqual(parsed_u["actuated_joints"], 29)

        buf_l = io.StringIO()
        with redirect_stdout(buf_l):
            rc_l = cli_main(["loopback-demo", "--hz", "50", "--frames", "8", "--watchdog-ms", "50", "--dropout-ms", "130", "--strict"])
        self.assertEqual(rc_l, 0)
        parsed_l = json.loads(buf_l.getvalue())
        self.assertTrue(parsed_l["passed"])
        self.assertEqual(parsed_l["watchdog"]["final_state"], STATE_DAMPING_ESTOP)

    def test_35_cli_rejects_unsafe_paths_and_invalid_args_exit_2(self):
        with redirect_stdout(io.StringIO()):
            self.assertEqual(cli_main(["check-urdf", "/dev/null"]), 2)
            self.assertEqual(cli_main(["loopback-demo", "--hz", "10"]), 2)
            self.assertEqual(cli_main(["loopback-demo", "--watchdog-ms", "100", "--dropout-ms", "50"]), 2)
            self.assertEqual(cli_main(["loopback-demo", "--hz", "60", "--max-rate-hz", "40"]), 2)

    def test_36_root_containment_blocks_escape_on_urdf_and_bundle_dir(self):
        with tempfile.TemporaryDirectory() as td:
            base = Path(td).resolve()
            root = base / "workspace"
            root.mkdir()
            outside = base / "outside.urdf"
            outside.write_text(DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML, encoding="utf-8")
            with self.assertRaises(InputValidationError) as ctx:
                parse_urdf_limits_file(outside, root_dir=root)
            self.assertEqual(ctx.exception.code, "PATH_OUTSIDE_ROOT")

            outside_dir = base / "outside_bundle"
            outside_dir.mkdir()
            rep = audit_sonic_deploy_bundle(_valid_config("g1_29dof"), bundle_dir=outside_dir, root_dir=root)
            self.assertFalse(rep["passed"])
            self.assertTrue(any("PATH_OUTSIDE_ROOT" in e for e in rep["errors"]))

    def test_37_preflight_cli_rejects_duplicate_json_key_and_decimal_profile_serializes(self):
        with tempfile.TemporaryDirectory() as td:
            base = Path(td).resolve()
            bad = base / "dup.json"
            bad.write_text('{"robot_profile":"g1_29dof","robot_profile":"g1_29dof"}', encoding="utf-8")
            with redirect_stdout(io.StringIO()):
                self.assertEqual(cli_main(["preflight", "--config", str(bad)]), 2)

            bad_prof = base / "dec_prof.json"
            bad_prof.write_text('{"robot_profile": 1.5}', encoding="utf-8")
            buf = io.StringIO()
            with redirect_stdout(buf):
                rc = cli_main(["preflight", "--config", str(bad_prof)])
            self.assertEqual(rc, 1)
            rep = json.loads(buf.getvalue())
            self.assertFalse(rep["passed"])

    def test_38_continuous_joint_urdf_requires_velocity_and_effort(self):
        xml_ok = '<robot name="wheel_bot"><joint name="wheel_joint" type="continuous"><limit velocity="10.0" effort="5.0"/></joint></robot>'
        t = parse_urdf_limits_xml(xml_ok, safety_scale="0.90")
        self.assertEqual(t.joints["wheel_joint"].soft_velocity, Fraction(9, 1))
        self.assertIsNone(t.joints["wheel_joint"].soft_lower)
        xml_missing = '<robot name="wheel_bot"><joint name="wheel_joint" type="continuous"/></robot>'
        with self.assertRaises(InputValidationError) as ctx:
            parse_urdf_limits_xml(xml_missing)
        self.assertEqual(ctx.exception.code, "MISSING_URDF_LIMIT")

    def test_39_oversized_udp_datagram_latches_damping_estop_cleanly(self):
        with LoopbackUdpReceiver(host=LOOPBACK_HOST, port=0, poll_timeout_s=0.1) as rx:
            raw_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                raw_sock.sendto(b"x" * 9000, (LOOPBACK_HOST, rx.port))
            finally:
                raw_sock.close()
            res = rx.poll_once(now_ms=1000)
            self.assertEqual(res["state"], STATE_DAMPING_ESTOP)
            self.assertTrue(rx.watchdog.estop_latched)

    def test_40_rejected_source_traffic_still_enforces_watchdog_timeout(self):
        import threading
        import time

        wd = TeleopRuntimeWatchdog(config=TeleopWatchdogConfig(watchdog_ms=55))
        with LoopbackUdpReceiver(watchdog=wd, host=LOOPBACK_HOST, port=0, poll_timeout_s=0.015) as rx:
            with LoopbackUdpSender(target_port=rx.port, host=LOOPBACK_HOST) as tx_good:
                rx.expected_sender_port = tx_good.local_port
                now0 = int(time.perf_counter_ns() // 1_000_000)
                tx_good.send_frame(_valid_frame(seq=1, ts=now0))
                self.assertTrue(rx.poll_once()["forward"])

                # Keep tx_good open while binding tx_other so OS guarantees distinct ephemeral local ports!
                stop = threading.Event()
                with LoopbackUdpSender(target_port=rx.port, host=LOOPBACK_HOST) as tx_other:
                    def _spam_rejected():
                        seq = 2
                        while not stop.is_set():
                            tx_other.send_frame(_valid_frame(seq=seq, ts=int(time.perf_counter_ns() // 1_000_000)))
                            seq += 1
                            stop.wait(0.012)

                    th = threading.Thread(target=_spam_rejected, daemon=True)
                    th.start()
                    try:
                        deadline = time.perf_counter() + 0.4
                        last_res = None
                        while time.perf_counter() < deadline:
                            last_res = rx.poll_once()
                            if last_res.get("state") == STATE_DAMPING_ESTOP:
                                break
                    finally:
                        stop.set()
                        th.join(timeout=1.0)
                    self.assertIsNotNone(last_res)
                    self.assertGreaterEqual(rx.non_loopback_dropped, 1)
                    self.assertEqual(last_res["state"], STATE_DAMPING_ESTOP)
                    self.assertTrue(wd.estop_latched)

    def test_41_sparse_joint_targets_preserve_velocity_baseline_across_frames(self):
        table = parse_urdf_limits_xml(DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML, safety_scale="0.90")
        with LoopbackUdpReceiver(urdf_limits=table, host=LOOPBACK_HOST, port=0, poll_timeout_s=0.1) as rx:
            with LoopbackUdpSender(target_port=rx.port, host=LOOPBACK_HOST) as tx:
                tx.send_frame(_valid_frame(seq=1, ts=1000), joint_targets={"left_hip_pitch_joint": 0.1})
                self.assertTrue(rx.poll_once(now_ms=1005)["forward"])
                # Frame 2 sends empty targets (must NOT wipe left_hip_pitch_joint baseline!)
                tx.send_frame(_valid_frame(seq=2, ts=1020), joint_targets={})
                self.assertTrue(rx.poll_once(now_ms=1025)["forward"])
                # Frame 3 jumps left_hip_pitch_joint to 1.5 in 40ms -> velocity limit must clamp!
                tx.send_frame(_valid_frame(seq=3, ts=1040), joint_targets={"left_hip_pitch_joint": 1.5})
                r3 = rx.poll_once(now_ms=1045)
                self.assertTrue(r3["forward"])
                self.assertTrue(r3["urdf_clamped"])
                self.assertLess(r3["urdf_joint_targets"]["left_hip_pitch_joint"], 0.7)

    def test_42_atomic_urdf_rejection_never_increments_frames_forwarded(self):
        table = parse_urdf_limits_xml(DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML, safety_scale="0.90")
        with LoopbackUdpReceiver(urdf_limits=table, host=LOOPBACK_HOST, port=0, poll_timeout_s=0.1) as rx:
            with LoopbackUdpSender(target_port=rx.port, host=LOOPBACK_HOST) as tx:
                tx.send_frame(_valid_frame(seq=1, ts=1000), joint_targets={"bogus_joint": 0.1})
                res = rx.poll_once(now_ms=1005)
                self.assertEqual(res["state"], STATE_DAMPING_ESTOP)
                self.assertEqual(rx.watchdog.frames_forwarded, 0)

    def test_43_preflight_exact_decimal_threshold_and_nan_soft_limit_ratio(self):
        cfg = _valid_config("g1_29dof")
        cfg["estop_max_latency_ms"] = decimal.Decimal("50.000000000000000001")
        rep = audit_sonic_deploy_bundle(cfg)
        self.assertFalse(rep["passed"])
        rep_nan = audit_sonic_deploy_bundle(_valid_config("g1_29dof"), soft_limit_ratio=math.nan)
        self.assertFalse(rep_nan["passed"])

    def test_44_zmq_codec_rejects_duplicate_keys_and_nan(self):
        with self.assertRaises(ValueError):
            decode_zmq_envelope([b"quest3.teleop.v1", b'{"schema":"guma_quest3_teleop_frame/1.0","deadman_pressed":false,"deadman_pressed":true}'])
        with self.assertRaises(ValueError):
            decode_zmq_envelope([b"quest3.teleop.v1", b'{"schema":"guma_quest3_teleop_frame/1.0","root_vel":[NaN,0,0]}'])

    def test_45_watchdog_unrounded_root_velocity_never_exceeds_custom_ceiling(self):
        cfg = TeleopWatchdogConfig(max_vx=0.12344)
        wd = TeleopRuntimeWatchdog(config=cfg)
        f = Quest3TeleopFrame(
            seq=1, timestamp_ms=1000,
            head=Pose6D(0, 0, 0.5), left_hand=Pose6D(0.3, 0.2, 0.1), right_hand=Pose6D(0.3, -0.2, 0.1),
            deadman_pressed=True, root_vx=0.5,
        )
        res = wd.ingest_frame(f, now_ms=1005)
        self.assertLessEqual(res["root_vel"][0], 0.12344)

    def test_46_watchdog_malformed_python_pose_latches_instead_of_raising(self):
        wd = TeleopRuntimeWatchdog()
        bad = Quest3TeleopFrame(
            seq=1, timestamp_ms=1000,
            head=None, left_hand=Pose6D(0.3, 0.2, 0.1), right_hand=Pose6D(0.3, -0.2, 0.1),  # type: ignore[arg-type]
            deadman_pressed=True,
        )
        res = wd.ingest_frame(bad, now_ms=1005)
        self.assertEqual(res["state"], STATE_DAMPING_ESTOP)

    def test_47_io_safety_rejects_dotdot_and_bad_max_bytes(self):
        with self.assertRaises(InputValidationError) as c1:
            read_text_bounded(Path("../secret.json"))
        self.assertEqual(c1.exception.code, "UNSAFE_PATH_REJECTED")
        with self.assertRaises(InputValidationError) as c2:
            read_text_bounded(Path("a.json"), max_bytes=0)
        self.assertEqual(c2.exception.code, "INVALID_CONFIG")

    def test_48_same_timestamp_joint_update_fails_closed(self):
        table = parse_urdf_limits_xml(DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML, safety_scale="0.90")
        with LoopbackUdpReceiver(urdf_limits=table, host=LOOPBACK_HOST, port=0, poll_timeout_s=0.1) as rx:
            with LoopbackUdpSender(target_port=rx.port, host=LOOPBACK_HOST) as tx:
                tx.send_frame(_valid_frame(seq=1, ts=1000), joint_targets={"left_hip_pitch_joint": 0.1})
                self.assertTrue(rx.poll_once(now_ms=1005)["forward"])
                tx.send_frame(_valid_frame(seq=2, ts=1000), joint_targets={"left_hip_pitch_joint": 0.15})
                r2 = rx.poll_once(now_ms=1005)
                self.assertEqual(r2["state"], STATE_DAMPING_ESTOP)

    def test_49_huge_finite_quaternion_latches_without_overflow_error(self):
        wd = TeleopRuntimeWatchdog()
        huge = Quest3TeleopFrame(
            seq=1, timestamp_ms=1000,
            head=Pose6D(0.0, 0.0, 0.5, 1e200, 0.0, 0.0, 1.0),
            left_hand=Pose6D(0.3, 0.2, 0.1),
            right_hand=Pose6D(0.3, -0.2, 0.1),
            deadman_pressed=True,
        )
        res = wd.ingest_frame(huge, now_ms=1005)
        self.assertEqual(res["state"], STATE_DAMPING_ESTOP)
        self.assertTrue(wd.estop_latched)

    def test_50_reentrant_post_authorize_stop_and_stop_reset_cannot_authorize(self):
        wd = TeleopRuntimeWatchdog()

        def _cb_stop(res):
            wd.trigger_damping_estop("reentrant_stop")
            return res

        out = wd.ingest_frame(_valid_frame(seq=1, ts=1000), now_ms=1005, post_authorize=_cb_stop)
        self.assertEqual(out["state"], STATE_DAMPING_ESTOP)
        self.assertFalse(out["forward"])
        self.assertEqual(wd.frames_forwarded, 0)

        wd2 = TeleopRuntimeWatchdog()

        def _cb_stop_reset(res):
            wd2.trigger_damping_estop("reentrant_stop")
            wd2.clear_estop(operator_confirmed=True, deadman_released=True, reset_ms=1005)
            return res

        out2 = wd2.ingest_frame(_valid_frame(seq=1, ts=1000), now_ms=1005, post_authorize=_cb_stop_reset)
        self.assertEqual(out2["state"], STATE_DAMPING_ESTOP)
        self.assertFalse(out2["forward"])
        self.assertEqual(wd2.frames_forwarded, 0)

    def test_51_queued_pre_reset_and_skew_lead_release_cannot_clear_rearm_gate(self):
        wd = TeleopRuntimeWatchdog(config=TeleopWatchdogConfig(watchdog_ms=300, max_clock_skew_ms=100))
        self.assertTrue(wd.ingest_frame(_valid_frame(seq=1, ts=1000, deadman=True), now_ms=1005)["forward"])
        wd.trigger_damping_estop("fault")
        self.assertTrue(wd.clear_estop(operator_confirmed=True, deadman_released=True, reset_ms=1050))
        # Pre-reset frame with max allowed +100ms sender clock lead (ts=1150 == 1050+100) MUST NOT unlock rearm!
        r_lead = wd.ingest_frame(_valid_frame(seq=2, ts=1150, deadman=False), now_ms=1100)
        self.assertEqual(r_lead["reason"], "pre_reset_frame_ignored_for_rearm")
        r_press = wd.ingest_frame(_valid_frame(seq=3, ts=1155, deadman=True), now_ms=1120)
        self.assertFalse(r_press["forward"])
        self.assertEqual(r_press["reason"], "awaiting_post_reset_deadman_release")
        # Fresh post-reset deadman=False strictly past 1050+100=1150 (ts=1160) clears gate, then deadman=True enters ACTIVE
        self.assertEqual(wd.ingest_frame(_valid_frame(seq=4, ts=1160, deadman=False), now_ms=1165)["reason"], "deadman_released")
        self.assertTrue(wd.ingest_frame(_valid_frame(seq=5, ts=1180, deadman=True), now_ms=1185)["forward"])

    def test_52_urdf_defensive_copy_and_trailing_newline_identifier_rejected(self):
        from types import MappingProxyType
        from sonic_quest3_teleop.urdf_limits import UrdfLimitTable

        base = parse_urdf_limits_xml(DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML)
        backing = dict(base.joints)
        t = UrdfLimitTable("bot", Fraction(9, 10), MappingProxyType(backing), base.actuated_joint_names)
        backing.clear()
        self.assertEqual(len(t.joints), len(base.joints))

        bad_nl = '<robot name="r"><joint name="j1&#10;" type="revolute"><limit lower="-1" upper="1" velocity="2" effort="5"/></joint></robot>'
        with self.assertRaises(InputValidationError):
            parse_urdf_limits_xml(bad_nl)

    def test_53_zmq_topic_cap_and_nul_rejected(self):
        with self.assertRaises(ValueError):
            encode_zmq_envelope(_valid_frame(), topic="a\x00b")
        with self.assertRaises(ValueError):
            decode_zmq_envelope([b"x" * 200, b"{}"])

    def test_54_loopback_demo_passes_at_scale_1_0_and_rejects_continuous_only_urdf(self):
        rep = run_loopback_demo(hz=50, frames=6, watchdog_ms=50, dropout_ms=130, safety_scale="1.0")
        self.assertTrue(rep["passed"], msg=json.dumps(rep))
        cont = parse_urdf_limits_xml('<robot name="w"><joint name="j" type="continuous"><limit velocity="5" effort="5"/></joint></robot>')
        with self.assertRaises(InputValidationError) as ctx:
            run_loopback_demo(urdf_table=cont)
        self.assertEqual(ctx.exception.code, "UNSUPPORTED_DEMO_URDF")

    def test_55_decimal_workspace_bounds_never_expand_on_float_output(self):
        from sonic_quest3_teleop.protocol import WorkspaceBounds

        wb = WorkspaceBounds(x_min=decimal.Decimal("-0.1"), x_max=decimal.Decimal("0.1"))  # type: ignore[arg-type]
        clamped_pose, was_clamped = wb.clamp(Pose6D(0.5, 0.0, 0.0))
        self.assertTrue(was_clamped)
        self.assertLessEqual(Fraction(clamped_pose.to_dict()["x"]), Fraction(1, 10))

    def test_56_encoder_rejects_sub_1e_300_exponent_matching_decoder(self):
        tiny = Quest3TeleopFrame(
            seq=1, timestamp_ms=1000,
            head=Pose6D(1e-301, 0.0, 0.5), left_hand=Pose6D(0.3, 0.2, 0.1), right_hand=Pose6D(0.3, -0.2, 0.1),
            deadman_pressed=True,
        )
        with self.assertRaises(ValueError):
            encode_zmq_envelope(tiny)
        with self.assertRaises(ValueError):
            encode_udp_packet(tiny)

    def test_57_preflight_rejects_trailing_newline_in_nic_and_endpoint(self):
        cfg = _valid_config("g1_29dof")
        cfg["dds_interface"] = "enp3s0\n"
        cfg["quest3_zmq_endpoint"] = "tcp://127.0.0.1:5555\n"
        rep = audit_sonic_deploy_bundle(cfg)
        self.assertFalse(rep["passed"])
        self.assertGreaterEqual(len(rep["errors"]), 2)

    def test_58_large_equal_quaternion_normalizes_without_overflow(self):
        p = Pose6D(0.0, 0.0, 0.5, 1e308, 1e308, 1e308, 1e308).normalized()
        self.assertAlmostEqual(p.qx, 0.5, places=6)
        self.assertAlmostEqual(p.qw, 0.5, places=6)

    def test_59_near_floor_quaternion_normalization_and_serialization_stay_safe(self):
        wd = TeleopRuntimeWatchdog()
        f = Quest3TeleopFrame(
            seq=1, timestamp_ms=1000,
            head=Pose6D(0.0, 0.0, 0.5),
            left_hand=Pose6D(0.3, 0.2, 0.1, 1e-300, 0.0, 0.0, 1.005),
            right_hand=Pose6D(0.3, -0.2, 0.1),
            deadman_pressed=True,
        )
        res = wd.ingest_frame(f, now_ms=1005)
        self.assertTrue(res["forward"])
        self.assertEqual(res["left_hand"]["qx"], 0.0)

    def test_60_reentrant_ingest_deadman_release_inside_callback_latches_estop(self):
        wd = TeleopRuntimeWatchdog()

        def _cb_reentrant_release(res):
            wd.ingest_frame(_valid_frame(seq=2, ts=1010, deadman=False), now_ms=1012)
            return res

        out = wd.ingest_frame(_valid_frame(seq=1, ts=1000, deadman=True), now_ms=1005, post_authorize=_cb_reentrant_release)
        self.assertEqual(out["state"], STATE_DAMPING_ESTOP)
        self.assertFalse(out["forward"])
        self.assertEqual(wd.frames_forwarded, 0)
        self.assertEqual(wd.frames_received, 2)
        self.assertEqual(wd.frames_rejected, 2)

    def test_61_skew_rejected_max_clock_timestamp_does_not_poison_rearm(self):
        from sonic_quest3_teleop.watchdog import MAX_CLOCK_MS

        wd = TeleopRuntimeWatchdog(config=TeleopWatchdogConfig(watchdog_ms=300, max_clock_skew_ms=100))
        self.assertTrue(wd.ingest_frame(_valid_frame(seq=1, ts=1000, deadman=True), now_ms=1005)["forward"])
        # Spoofed MAX_CLOCK_MS timestamp latches on skew, MUST NOT poison _max_seen_ts_ms!
        r_bad = wd.ingest_frame(_valid_frame(seq=2, ts=MAX_CLOCK_MS, deadman=True), now_ms=1020)
        self.assertEqual(r_bad["state"], STATE_DAMPING_ESTOP)
        self.assertTrue(wd.clear_estop(operator_confirmed=True, deadman_released=True, reset_ms=1050))
        self.assertEqual(wd.ingest_frame(_valid_frame(seq=3, ts=1160, deadman=False), now_ms=1165)["reason"], "deadman_released")
        self.assertTrue(wd.ingest_frame(_valid_frame(seq=4, ts=1180, deadman=True), now_ms=1185)["forward"])

    def test_62_rejected_source_branch_directly_enforces_timeout_and_fraction_bounds(self):
        from unittest.mock import patch
        from sonic_quest3_teleop.protocol import WorkspaceBounds

        wb = WorkspaceBounds(x_min=Fraction(-1, 10), x_max=Fraction(1, 10))  # type: ignore[arg-type]
        cp, _ = wb.clamp(Pose6D(0.5, 0.0, 0.0))
        self.assertLessEqual(Fraction(cp.x), Fraction(1, 10))

        # Keep tx_good open while binding tx_other so OS guarantees distinct ephemeral local ports!
        wd = TeleopRuntimeWatchdog(config=TeleopWatchdogConfig(watchdog_ms=50))
        with LoopbackUdpReceiver(watchdog=wd, host=LOOPBACK_HOST, port=0, poll_timeout_s=0.1) as rx:
            with LoopbackUdpSender(target_port=rx.port, host=LOOPBACK_HOST) as tx_good:
                rx.expected_sender_port = tx_good.local_port
                tx_good.send_frame(_valid_frame(seq=1, ts=1000))
                self.assertTrue(rx.poll_once(now_ms=1005)["forward"])
                with LoopbackUdpSender(target_port=rx.port, host=LOOPBACK_HOST) as tx_other:
                    tx_other.send_frame(_valid_frame(seq=2, ts=1050))
                    # First perf_counter_ns() (pre_ms) is 1040ms (within deadline), second (post-recvfrom t_ms) is 1070ms (past deadline)!
                    ticks = iter([1040 * 1_000_000, 1070 * 1_000_000])
                    with patch("sonic_quest3_teleop.transport_bridge.time.perf_counter_ns", side_effect=lambda: next(ticks)):
                        res = rx.poll_once()
                    self.assertEqual(rx.non_loopback_dropped, 1)
                    self.assertEqual(res["state"], STATE_DAMPING_ESTOP)
                    self.assertTrue(wd.estop_latched)

    def test_63_exhausted_seq_blocks_reset_and_unrepresentable_singleton_bounds_rejected(self):
        from sonic_quest3_teleop.protocol import WorkspaceBounds
        from sonic_quest3_teleop.watchdog import MAX_CLOCK_MS

        with self.assertRaises(ValueError):
            WorkspaceBounds(x_min=Fraction(1, 10), x_max=Fraction(1, 10))  # type: ignore[arg-type]

        wd = TeleopRuntimeWatchdog()
        self.assertTrue(wd.ingest_frame(_valid_frame(seq=MAX_CLOCK_MS - 1, ts=1000, deadman=True), now_ms=1005)["forward"])
        wd.trigger_damping_estop("exhausted_explicit")
        self.assertFalse(wd.clear_estop(operator_confirmed=True, deadman_released=True, reset_ms=1050))

        wd2 = TeleopRuntimeWatchdog()
        self.assertTrue(wd2.ingest_frame(_valid_frame(seq=MAX_CLOCK_MS - 2, ts=1000, deadman=True), now_ms=1005)["forward"])
        wd2.trigger_damping_estop("exhausted_implicit")
        # 2-arg reset needs 3-sequence headroom (anchor + release + active), so MAX_CLOCK_MS - 2 must return False
        self.assertFalse(wd2.clear_estop(operator_confirmed=True, deadman_released=True))

        # Float rounding to 1e300 is rejected by BOTH ZMQ encoder and UDP joint-target encoder
        near_top = Quest3TeleopFrame(
            seq=1, timestamp_ms=1000,
            head=Pose6D(decimal.Decimal("9.9999999999999999e299"), 0.0, 0.5),  # type: ignore[arg-type]
            left_hand=Pose6D(0.3, 0.2, 0.1), right_hand=Pose6D(0.3, -0.2, 0.1),
        )
        with self.assertRaises(ValueError):
            encode_zmq_envelope(near_top)
        with self.assertRaises(InputValidationError):
            encode_udp_packet(_valid_frame(), joint_targets={"left_hip_pitch_joint": decimal.Decimal("9.9999999999999999e299")})  # type: ignore[dict-item]

    def test_64_exact_float_baseline_step_wire_floor_and_malformed_udp_release(self):
        from sonic_quest3_teleop.io_safety import fraction_to_inward_float
        from sonic_quest3_teleop.watchdog import MAX_CLOCK_MS

        # Exact float baseline 0.3 with tiny step 5e-17 must NOT step by 5.55e-17!
        table = parse_urdf_limits_xml(
            '<robot name="b"><joint name="j" type="revolute"><limit lower="-1" upper="1" velocity="1e-15" effort="1"/></joint></robot>',
            safety_scale="1.0",
        )
        res = table.clamp_joint_targets({"j": 0.5}, prev_positions={"j": 0.3}, dt_s="0.05")
        self.assertLessEqual(abs(Fraction(res["clamped_positions"]["j"]) - Fraction(0.3)), Fraction(5, 10 ** 17))

        # Feasible wire-floor interval [5e-301, 1.5e-300] resolves cleanly to 1e-300
        f_floor, ex_floor = fraction_to_inward_float(
            Fraction(5, 10 ** 301), Fraction(5, 10 ** 301), Fraction(15, 10 ** 301), "j"
        )
        self.assertEqual(f_floor, 1e-300)
        self.assertEqual(ex_floor, Fraction(1e-300))

        # Malformed Boolean joint target in UDP release frame rejected at decode time
        bad_udp = json.dumps({
            "packet_schema": "guma_quest3_udp_packet/1.1",
            "frame": _valid_frame(seq=1, ts=1000, deadman=False).to_dict(),
            "joint_targets": {"left_hip_pitch_joint": True},
        }).encode("utf-8")
        with self.assertRaises(InputValidationError) as ctx:
            decode_udp_packet(bad_udp)
        self.assertEqual(ctx.exception.code, "INVALID_TARGETS")

        # Implicit 2-arg reset rejects when retained clock watermark already leaves no headroom
        wd = TeleopRuntimeWatchdog(config=TeleopWatchdogConfig(watchdog_ms=300, max_clock_skew_ms=100))
        self.assertTrue(wd.ingest_frame(_valid_frame(seq=1, ts=MAX_CLOCK_MS - 50, deadman=True), now_ms=MAX_CLOCK_MS - 50)["forward"])
        wd.trigger_damping_estop("high_clock")
        self.assertFalse(wd.clear_estop(operator_confirmed=True, deadman_released=True))

    def test_65_strict_udp_fields_exact_float_dt_neutral_floor_and_key_parity(self):
        # 1. UDP packet missing deadman_pressed or having joint_targets: null must fail decode & latch receiver
        f_no_dm = _valid_frame(seq=1, ts=1000).to_dict()
        del f_no_dm["deadman_pressed"]
        raw_no_dm = json.dumps({"packet_schema": "guma_quest3_udp_packet/1.1", "frame": f_no_dm}).encode("utf-8")
        with self.assertRaises(InputValidationError):
            decode_udp_packet(raw_no_dm)

        raw_null_jt = json.dumps({
            "packet_schema": "guma_quest3_udp_packet/1.1",
            "frame": _valid_frame(seq=1, ts=1000, deadman=False).to_dict(),
            "joint_targets": None,
        }).encode("utf-8")
        with self.assertRaises(InputValidationError):
            decode_udp_packet(raw_null_jt)

        # Receiver-level malformed release latches DAMPING_ESTOP
        with LoopbackUdpReceiver(host=LOOPBACK_HOST, port=0, poll_timeout_s=0.1) as rx:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                s.sendto(raw_null_jt, (LOOPBACK_HOST, rx.port))
            finally:
                s.close()
            r_bad = rx.poll_once(now_ms=1005)
            self.assertEqual(r_bad["state"], STATE_DAMPING_ESTOP)

        # 2. Exact binary64 float dt_s=0.03 with soft_velocity=9/10 must not exceed 9/10 * Fraction(0.03)
        t_dt = parse_urdf_limits_xml(
            '<robot name="dt"><joint name="j" type="revolute"><limit lower="-1" upper="1" velocity="1.0" effort="1.0"/></joint></robot>',
            safety_scale="0.90",
        )
        r_dt = t_dt.clamp_joint_targets({"j": 0.5}, prev_positions={"j": 0.0}, dt_s=0.03)
        self.assertLessEqual(Fraction(r_dt["clamped_positions"]["j"]), Fraction(9, 10) * Fraction(0.03))

        # 3. Neutral position for [0, 1e-300] snaps cleanly into wire domain (never sub-floor 5e-301)
        t_tiny = parse_urdf_limits_xml(
            '<robot name="tiny"><joint name="j" type="revolute"><limit lower="0" upper="1e-300" velocity="1" effort="1"/></joint></robot>',
            safety_scale="1.0",
        )
        self.assertIn(t_tiny.default_neutral_positions()["j"], (Fraction(0), Fraction(1e-300)))

        # 4. Encoder enforces same key length/non-empty rule as decoder
        with self.assertRaises(InputValidationError):
            encode_udp_packet(_valid_frame(), joint_targets={"": 0.1})
        with self.assertRaises(InputValidationError):
            encode_udp_packet(_valid_frame(), joint_targets={"a" * 129: 0.1})

    def test_66_release_unknown_joint_preflight_str_surrogate_key_and_unrepresentable_urdf(self):
        # 1a. Unknown joint & known non-actuated joint on deadman=False release latch BEFORE watchdog clears rearm!
        table = parse_urdf_limits_xml(DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML, safety_scale="0.90")
        for bad_joint in ("bogus_joint", "imu_fixed_joint"):
            wd = TeleopRuntimeWatchdog(config=TeleopWatchdogConfig(watchdog_ms=300, max_clock_skew_ms=100))
            with LoopbackUdpReceiver(watchdog=wd, urdf_limits=table, host=LOOPBACK_HOST, port=0, poll_timeout_s=0.1) as rx:
                with LoopbackUdpSender(target_port=rx.port, host=LOOPBACK_HOST) as tx:
                    wd.trigger_damping_estop("pre_fault")
                    self.assertTrue(wd.clear_estop(operator_confirmed=True, deadman_released=True, reset_ms=1000))
                    tx.send_frame(_valid_frame(seq=1, ts=1150, deadman=False), joint_targets={bad_joint: 0.1})
                    res = rx.poll_once(now_ms=1155)
                    self.assertEqual(res["state"], STATE_DAMPING_ESTOP)
                    self.assertTrue(wd.estop_latched)

        # 1b. Default receiver (urdf_limits=None) rejects nonempty joint_targets on release frame!
        wd_no_urdf = TeleopRuntimeWatchdog(config=TeleopWatchdogConfig(watchdog_ms=300, max_clock_skew_ms=100))
        with LoopbackUdpReceiver(watchdog=wd_no_urdf, host=LOOPBACK_HOST, port=0, poll_timeout_s=0.1) as rx_none:
            with LoopbackUdpSender(target_port=rx_none.port, host=LOOPBACK_HOST) as tx_none:
                wd_no_urdf.trigger_damping_estop("pre_fault")
                self.assertTrue(wd_no_urdf.clear_estop(operator_confirmed=True, deadman_released=True, reset_ms=1000))
                tx_none.send_frame(_valid_frame(seq=1, ts=1150, deadman=False), joint_targets={"left_hip_pitch_joint": 0.1})
                res_none = rx_none.poll_once(now_ms=1155)
                self.assertEqual(res_none["state"], STATE_DAMPING_ESTOP)
                self.assertIn("NO_URDF_LIMITER_CONFIGURED", wd_no_urdf.latch_reason or "")

        # 2. Preflight rejects quoted numeric strings (preserving v1.0.0 strict JSON types)
        cfg = _valid_config("g1_29dof")
        cfg["estop_max_latency_ms"] = "20.0"
        self.assertFalse(audit_sonic_deploy_bundle(cfg)["passed"])

        # 3. Both UDP encoder and decoder reject lone UTF-16 surrogate joint keys
        with self.assertRaises(InputValidationError) as c_sur:
            encode_udp_packet(_valid_frame(), joint_targets={"\ud800": 0.1})
        self.assertEqual(c_sur.exception.code, "INVALID_UNICODE_SURROGATE")
        raw_sur = (
            '{"packet_schema":"guma_quest3_udp_packet/1.1","frame":'
            + json.dumps(_valid_frame().to_dict())
            + ',"joint_targets":{"\\ud800":0.1}}'
        ).encode("utf-8")
        with self.assertRaises(InputValidationError) as c_dec_sur:
            decode_udp_packet(raw_sur)
        self.assertEqual(c_dec_sur.exception.code, "INVALID_UNICODE_SURROGATE")

        # 4. URDF [0, 1e-300] at 0.90x and <mimic> joints fail closed at parse time
        with self.assertRaises(InputValidationError) as c_urdf:
            parse_urdf_limits_xml(
                '<robot name="tiny"><joint name="j" type="revolute"><limit lower="0" upper="1e-300" velocity="1" effort="1"/></joint></robot>',
                safety_scale="0.90",
            )
        self.assertEqual(c_urdf.exception.code, "UNREPRESENTABLE_INTERVAL")

        mimic_xml = (
            '<robot name="m">'
            '<joint name="j1" type="revolute"><limit lower="-1" upper="1" velocity="2" effort="5"/></joint>'
            '<joint name="j2" type="revolute"><limit lower="-1" upper="1" velocity="2" effort="5"/><mimic joint="j1" multiplier="1"/></joint>'
            '</robot>'
        )
        with self.assertRaises(InputValidationError) as c_mimic:
            parse_urdf_limits_xml(mimic_xml)
        self.assertEqual(c_mimic.exception.code, "UNSUPPORTED_URDF_MIMIC")

    def test_67_stalled_poll_before_commit_latches_damping_estop(self):
        from unittest.mock import patch

        table = parse_urdf_limits_xml(DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML, safety_scale="0.90")

        # 1. First-frame skew stall (default clock)
        wd1 = TeleopRuntimeWatchdog(config=TeleopWatchdogConfig(watchdog_ms=60, max_clock_skew_ms=100))
        with LoopbackUdpReceiver(watchdog=wd1, urdf_limits=table, host=LOOPBACK_HOST, port=0, poll_timeout_s=0.1) as rx:
            with LoopbackUdpSender(target_port=rx.port, host=LOOPBACK_HOST) as tx:
                tx.send_frame(_valid_frame(seq=1, ts=1000, deadman=True), joint_targets={"left_hip_pitch_joint": 0.1})
                ticks = iter([1005 * 1_000_000, 1005 * 1_000_000, 1250 * 1_000_000])
                with patch("sonic_quest3_teleop.transport_bridge.time.perf_counter_ns", side_effect=lambda: next(ticks)):
                    res = rx.poll_once()
                self.assertEqual(res["state"], STATE_DAMPING_ESTOP)
                self.assertFalse(res["forward"])
                self.assertEqual(wd1.frames_forwarded, 0)
                self.assertIn("STALE_COMMIT_CLOCK_SKEW", wd1.latch_reason or "")

        # 2. Established-stream watchdog stall (default clock)
        wd2 = TeleopRuntimeWatchdog(config=TeleopWatchdogConfig(watchdog_ms=50, max_clock_skew_ms=200))
        with LoopbackUdpReceiver(watchdog=wd2, urdf_limits=table, host=LOOPBACK_HOST, port=0, poll_timeout_s=0.1) as rx:
            with LoopbackUdpSender(target_port=rx.port, host=LOOPBACK_HOST) as tx:
                tx.send_frame(_valid_frame(seq=1, ts=1000, deadman=True), joint_targets={"left_hip_pitch_joint": 0.1})
                self.assertTrue(rx.poll_once(now_ms=1005)["forward"])
                tx.send_frame(_valid_frame(seq=2, ts=1025, deadman=True), joint_targets={"left_hip_pitch_joint": 0.12})
                # pre_ms=1030, recv=1030 (25ms gap OK), commit=1075 (70ms > 50ms watchdog!)
                ticks2 = iter([1030 * 1_000_000, 1030 * 1_000_000, 1075 * 1_000_000])
                with patch("sonic_quest3_teleop.transport_bridge.time.perf_counter_ns", side_effect=lambda: next(ticks2)):
                    r2 = rx.poll_once()
                self.assertEqual(r2["state"], STATE_DAMPING_ESTOP)
                self.assertIn("STALE_COMMIT_WATCHDOG_TIMEOUT", wd2.latch_reason or "")

        # 3. Monotonic clock regression before commit
        wd3 = TeleopRuntimeWatchdog(config=TeleopWatchdogConfig(watchdog_ms=60, max_clock_skew_ms=100))
        with LoopbackUdpReceiver(watchdog=wd3, urdf_limits=table, host=LOOPBACK_HOST, port=0, poll_timeout_s=0.1) as rx:
            with LoopbackUdpSender(target_port=rx.port, host=LOOPBACK_HOST) as tx:
                tx.send_frame(_valid_frame(seq=1, ts=1000, deadman=True), joint_targets={"left_hip_pitch_joint": 0.1})
                ticks3 = iter([1005 * 1_000_000, 1005 * 1_000_000, 1004 * 1_000_000])
                with patch("sonic_quest3_teleop.transport_bridge.time.perf_counter_ns", side_effect=lambda: next(ticks3)):
                    r3 = rx.poll_once()
                self.assertEqual(r3["state"], STATE_DAMPING_ESTOP)
                self.assertIn("NON_MONOTONIC_COMMIT_CLOCK", wd3.latch_reason or "")

        # 4. Stall detection ALSO applies when now_ms override is passed!
        wd4 = TeleopRuntimeWatchdog(config=TeleopWatchdogConfig(watchdog_ms=60, max_clock_skew_ms=100))
        with LoopbackUdpReceiver(watchdog=wd4, urdf_limits=table, host=LOOPBACK_HOST, port=0, poll_timeout_s=0.1) as rx:
            with LoopbackUdpSender(target_port=rx.port, host=LOOPBACK_HOST) as tx:
                tx.send_frame(_valid_frame(seq=1, ts=1000, deadman=True), joint_targets={"left_hip_pitch_joint": 0.1})
                # recv_perf_ns=5000ms, commit now_perf_ns=5200ms -> 200ms stall added to now_ms=1005 -> commit_ms=1205!
                ticks4 = iter([5000 * 1_000_000, 5200 * 1_000_000])
                with patch("sonic_quest3_teleop.transport_bridge.time.perf_counter_ns", side_effect=lambda: next(ticks4)):
                    r4 = rx.poll_once(now_ms=1005)
                self.assertEqual(r4["state"], STATE_DAMPING_ESTOP)
                self.assertIn("STALE_COMMIT_CLOCK_SKEW", wd4.latch_reason or "")


if __name__ == "__main__":
    unittest.main()
