"""Unitree G1 / H2-X Quest 3 WebXR & Browser Teleoperation Stack (v2.0.0)."""

from .backends import MujocoBackend, Sdk2ArmBackend, SimBackend, TeleopBackend
from .ik_retargeter import (
    G1_29DOF_JOINT_NAMES,
    G1_ARM_SDK_WEIGHT_INDEX,
    G1_JOINT_INDEX,
    G1DualArmRetargeter,
    fk_arm_chain,
    fk_arm_links,
    quat_to_mat3,
    rpy_to_quat,
)
from .io_safety import InputValidationError
from .preflight import audit_sonic_deploy_bundle, audit_sonic_deploy_file
from .protocol import (
    EXPECTED_FRAME_SCHEMA,
    Pose6D,
    Quest3TeleopFrame,
    TeleopSafetyBridge,
    WorkspaceBounds,
    decode_zmq_envelope,
    encode_zmq_envelope,
)
from .transport_bridge import (
    LOOPBACK_HOST,
    LoopbackUdpReceiver,
    LoopbackUdpSender,
    decode_udp_packet,
    encode_udp_packet,
    run_loopback_demo,
)
from .urdf_limits import (
    DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML,
    JointLimit,
    UrdfLimitTable,
    parse_urdf_limits_file,
    parse_urdf_limits_xml,
)
from .watchdog import (
    STATE_ACTIVE,
    STATE_DAMPING_ESTOP,
    STATE_SAFE_HOLD,
    TeleopRuntimeWatchdog,
    TeleopWatchdogConfig,
)
from .web_teleop_server import TeleopSessionController, create_teleop_http_server, run_sim_demo

__version__ = "2.0.0"
__all__ = [
    "__version__",
    "InputValidationError",
    "EXPECTED_FRAME_SCHEMA",
    "Pose6D",
    "Quest3TeleopFrame",
    "WorkspaceBounds",
    "TeleopSafetyBridge",
    "encode_zmq_envelope",
    "decode_zmq_envelope",
    "audit_sonic_deploy_bundle",
    "audit_sonic_deploy_file",
    "STATE_SAFE_HOLD",
    "STATE_ACTIVE",
    "STATE_DAMPING_ESTOP",
    "TeleopWatchdogConfig",
    "TeleopRuntimeWatchdog",
    "DEFAULT_G1_29DOF_SYNTHETIC_URDF_XML",
    "JointLimit",
    "UrdfLimitTable",
    "parse_urdf_limits_xml",
    "parse_urdf_limits_file",
    "LOOPBACK_HOST",
    "encode_udp_packet",
    "decode_udp_packet",
    "LoopbackUdpSender",
    "LoopbackUdpReceiver",
    "run_loopback_demo",
    "G1_29DOF_JOINT_NAMES",
    "G1_ARM_SDK_WEIGHT_INDEX",
    "G1_JOINT_INDEX",
    "G1DualArmRetargeter",
    "fk_arm_chain",
    "fk_arm_links",
    "quat_to_mat3",
    "rpy_to_quat",
    "TeleopBackend",
    "SimBackend",
    "MujocoBackend",
    "Sdk2ArmBackend",
    "TeleopSessionController",
    "create_teleop_http_server",
    "run_sim_demo",
]
