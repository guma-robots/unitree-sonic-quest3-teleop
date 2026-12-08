"""Unitree SONIC Pre-Flight, Loopback UDP Bridge, Runtime Watchdog & URDF Per-Joint Limiter (MIT)."""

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

__version__ = "1.1.0"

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
]
