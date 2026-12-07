"""Read-only offline declarative SONIC deployment config validator (Unitree G1 29-DOF & H2-X 31-DOF)."""

from __future__ import annotations

import json
import math
import re
from pathlib import Path
from typing import Any, Dict, List, Optional

ROBOT_DOF_PROFILES: Dict[str, int] = {
    "g1_29dof": 29,
    "h2x_31dof": 31,
}

FORBIDDEN_WEIGHT_SUFFIXES = {".pt", ".pth", ".ckpt", ".onnx", ".safetensors"}
TCP_ENDPOINT_RE = re.compile(r"^tcp://([A-Za-z0-9._-]+):(\d{1,5})$")
NIC_NAME_RE = re.compile(r"^[A-Za-z0-9_.:-]+$")


def _is_finite_real(val: Any) -> bool:
    return (not isinstance(val, bool)) and isinstance(val, (int, float)) and math.isfinite(float(val))


def audit_sonic_deploy_bundle(
    config: Dict[str, Any],
    bundle_dir: Optional[Path] = None,
    soft_limit_ratio: float = 0.90,
) -> Dict[str, Any]:
    """Validate declarative SONIC deployment parameters and optional bundle directory fail-closed."""
    errors: List[str] = []
    warnings: List[str] = []

    if not isinstance(config, dict):
        return {
            "schema": "guma_sonic_preflight/1.0.0",
            "robot_profile": None,
            "expected_dof": 0,
            "soft_limit_ratio": soft_limit_ratio,
            "weight_files_found": [],
            "passed": False,
            "errors": ["Configuration must be a JSON object"],
            "warnings": [],
        }

    profile = config.get("robot_profile")
    if not isinstance(profile, str) or profile not in ROBOT_DOF_PROFILES:
        errors.append(f"Unsupported robot_profile {profile!r}; expected one of {sorted(ROBOT_DOF_PROFILES)}")
        expected_dof = 0
    else:
        expected_dof = ROBOT_DOF_PROFILES[profile]

    # Strict wired NIC string check (reject None, non-str, empty, 'auto')
    raw_nic = config.get("dds_interface")
    if not isinstance(raw_nic, str) or not raw_nic.strip() or raw_nic.strip().lower() in ("auto", "none", "null") or not NIC_NAME_RE.match(raw_nic.strip()):
        errors.append(f"dds_interface must be a non-empty explicit wired NIC string (e.g., enp3s0), got {raw_nic!r}")

    # Strict TCP endpoint check (host + valid port 1..65535)
    raw_ep = config.get("quest3_zmq_endpoint")
    if not isinstance(raw_ep, str):
        errors.append(f"quest3_zmq_endpoint must be a tcp://host:port string, got {type(raw_ep).__name__}")
    else:
        m_ep = TCP_ENDPOINT_RE.match(raw_ep.strip())
        if not m_ep or not (1 <= int(m_ep.group(2)) <= 65535):
            errors.append(f"quest3_zmq_endpoint must match tcp://<host>:<1..65535>, got {raw_ep!r}")

    # Declared safety parameter finiteness & bounds checks
    estop_ms = config.get("estop_max_latency_ms")
    if not _is_finite_real(estop_ms) or float(estop_ms) <= 0.0 or float(estop_ms) > 50.0:
        errors.append(f"estop_max_latency_ms must be a finite number in (0, 50.0], got {estop_ms!r}")

    tilt_grav_z = config.get("fall_tilt_grav_z")
    if not _is_finite_real(tilt_grav_z) or float(tilt_grav_z) >= -0.35 or float(tilt_grav_z) < -0.98:
        errors.append(f"fall_tilt_grav_z must be a finite number in [-0.98, -0.35), got {tilt_grav_z!r}")

    blend_s = config.get("handover_blend_s")
    if not _is_finite_real(blend_s) or float(blend_s) < 0.3 or float(blend_s) > 3.0:
        errors.append(f"handover_blend_s must be a finite number in [0.3, 3.0] seconds, got {blend_s!r}")

    # Neutral stance vs 0.90x soft joint limits
    stance = config.get("neutral_stance_rad")
    limits = config.get("joint_abs_limits_rad")
    if expected_dof > 0:
        if not isinstance(stance, list) or len(stance) != expected_dof:
            errors.append(f"neutral_stance_rad length must equal {expected_dof}, got {len(stance) if isinstance(stance, list) else type(stance).__name__}")
        if not isinstance(limits, list) or len(limits) != expected_dof:
            errors.append(f"joint_abs_limits_rad length must equal {expected_dof}, got {len(limits) if isinstance(limits, list) else type(limits).__name__}")
        if isinstance(stance, list) and isinstance(limits, list) and len(stance) == expected_dof and len(limits) == expected_dof:
            for idx, (q, lim) in enumerate(zip(stance, limits)):
                if not (_is_finite_real(q) and _is_finite_real(lim)):
                    errors.append(f"Joint {idx} has non-finite or non-numeric stance/limit value")
                    continue
                if float(lim) <= 0.0:
                    errors.append(f"Joint {idx} abs limit must be positive, got {lim}")
                    continue
                soft_max = float(lim) * soft_limit_ratio
                if abs(float(q)) > soft_max:
                    errors.append(f"Joint {idx} neutral stance |{float(q):.3f}| exceeds {soft_limit_ratio:.2f}x soft limit {soft_max:.3f} rad")

    # Refuse regular file or missing dir or bundled weight files in open config directory
    weight_files_found: List[str] = []
    if bundle_dir is not None:
        bdir = Path(bundle_dir)
        if not bdir.exists():
            errors.append(f"bundle_dir does not exist: {bdir}")
        elif not bdir.is_dir():
            errors.append(f"bundle_dir must be a directory, got file: {bdir}")
        else:
            for fp in sorted(bdir.rglob("*")):
                if fp.is_file() and fp.suffix.lower() in FORBIDDEN_WEIGHT_SUFFIXES:
                    weight_files_found.append(fp.relative_to(bdir).as_posix())
            if weight_files_found:
                errors.append(f"Non-commercial/proprietary weight files must not be committed to open bundles: {weight_files_found}")

    return {
        "schema": "guma_sonic_preflight/1.0.0",
        "robot_profile": profile,
        "expected_dof": expected_dof,
        "soft_limit_ratio": soft_limit_ratio,
        "weight_files_found": weight_files_found,
        "passed": len(errors) == 0,
        "errors": errors,
        "warnings": warnings,
    }


def audit_sonic_deploy_file(config_path: Path, bundle_dir: Optional[Path] = None) -> Dict[str, Any]:
    data = json.loads(Path(config_path).read_text(encoding="utf-8"))
    return audit_sonic_deploy_bundle(data, bundle_dir=bundle_dir)
