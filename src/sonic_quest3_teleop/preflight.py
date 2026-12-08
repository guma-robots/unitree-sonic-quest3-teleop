"""Read-only offline declarative SONIC deployment config validator (Unitree G1 29-DOF & H2-X 31-DOF).

Enforces exact Decimal -> Fraction safety thresholds (zero binary float rounding drift),
validated soft_limit_ratio in (0, 1], JSON-safe error reporting, and bounded contained
directory traversal for optional bundle_dir weight-filename screening.
"""

from __future__ import annotations

import re
from fractions import Fraction
from pathlib import Path
from typing import Any, Dict, List, Optional

from .io_safety import (
    InputValidationError,
    list_files_bounded_contained,
    load_json_exact,
    to_exact_fraction,
    validate_safety_scale,
)

ROBOT_DOF_PROFILES: Dict[str, int] = {
    "g1_29dof": 29,
    "h2x_31dof": 31,
}

FORBIDDEN_WEIGHT_SUFFIXES = {".pt", ".pth", ".ckpt", ".onnx", ".safetensors"}
TCP_ENDPOINT_RE = re.compile(r"^tcp://([A-Za-z0-9._-]+):(\d{1,5})$")
NIC_NAME_RE = re.compile(r"^[A-Za-z0-9_.:-]+$")

_MAX_ESTOP_MS = Fraction(50)
_MIN_FALL_TILT = Fraction(-98, 100)
_MAX_FALL_TILT = Fraction(-35, 100)
_MIN_BLEND_S = Fraction(3, 10)
_MAX_BLEND_S = Fraction(3)


def _json_safe_profile(val: Any) -> Any:
    if val is None or isinstance(val, (str, bool, int)):
        return val
    if isinstance(val, float):
        return val if val == val and abs(val) != float("inf") else str(val)
    return str(val)


def _try_exact_fraction(val: Any) -> Optional[Fraction]:
    if isinstance(val, (bool, str)):
        return None
    try:
        return to_exact_fraction(val)
    except InputValidationError:
        return None


def audit_sonic_deploy_bundle(
    config: Dict[str, Any],
    bundle_dir: Optional[Path] = None,
    soft_limit_ratio: Any = 0.90,
    root_dir: Optional[Path] = None,
) -> Dict[str, Any]:
    """Validate declarative SONIC deployment parameters and optional bundle directory fail-closed."""
    errors: List[str] = []
    warnings: List[str] = []

    try:
        scale_frac = validate_safety_scale(soft_limit_ratio, name="soft_limit_ratio")
        scale_out: Any = float(scale_frac)
    except InputValidationError as exc:
        scale_frac = None
        scale_out = str(soft_limit_ratio)
        errors.append(f"Invalid soft_limit_ratio: {exc.message}")

    if not isinstance(config, dict):
        errors.append("Configuration must be a JSON object")
        return {
            "schema": "guma_sonic_preflight/1.0.0",
            "robot_profile": None,
            "expected_dof": 0,
            "soft_limit_ratio": scale_out,
            "weight_files_found": [],
            "passed": False,
            "errors": errors,
            "warnings": [],
        }

    profile = config.get("robot_profile")
    if not isinstance(profile, str) or profile not in ROBOT_DOF_PROFILES:
        errors.append(f"Unsupported robot_profile {profile!r}; expected one of {sorted(ROBOT_DOF_PROFILES)}")
        expected_dof = 0
    else:
        expected_dof = ROBOT_DOF_PROFILES[profile]

    raw_nic = config.get("dds_interface")
    if not isinstance(raw_nic, str) or not raw_nic or raw_nic.lower() in ("auto", "none", "null") or not NIC_NAME_RE.fullmatch(raw_nic):
        errors.append(f"dds_interface must be a non-empty explicit wired NIC string (e.g., enp3s0), got {raw_nic!r}")

    raw_ep = config.get("quest3_zmq_endpoint")
    if not isinstance(raw_ep, str):
        errors.append(f"quest3_zmq_endpoint must be a tcp://host:port string, got {type(raw_ep).__name__}")
    else:
        m_ep = TCP_ENDPOINT_RE.fullmatch(raw_ep)
        if not m_ep or not (1 <= int(m_ep.group(2)) <= 65535):
            errors.append(f"quest3_zmq_endpoint must match tcp://<host>:<1..65535>, got {raw_ep!r}")

    estop_f = _try_exact_fraction(config.get("estop_max_latency_ms"))
    if estop_f is None or estop_f <= 0 or estop_f > _MAX_ESTOP_MS:
        errors.append(f"estop_max_latency_ms must be a finite number in (0, 50.0], got {config.get('estop_max_latency_ms')!r}")

    tilt_f = _try_exact_fraction(config.get("fall_tilt_grav_z"))
    if tilt_f is None or tilt_f >= _MAX_FALL_TILT or tilt_f < _MIN_FALL_TILT:
        errors.append(f"fall_tilt_grav_z must be a finite number in [-0.98, -0.35), got {config.get('fall_tilt_grav_z')!r}")

    blend_f = _try_exact_fraction(config.get("handover_blend_s"))
    if blend_f is None or blend_f < _MIN_BLEND_S or blend_f > _MAX_BLEND_S:
        errors.append(f"handover_blend_s must be a finite number in [0.3, 3.0] seconds, got {config.get('handover_blend_s')!r}")

    stance = config.get("neutral_stance_rad")
    limits = config.get("joint_abs_limits_rad")
    if expected_dof > 0 and scale_frac is not None:
        if not isinstance(stance, list) or len(stance) != expected_dof:
            errors.append(f"neutral_stance_rad length must equal {expected_dof}, got {len(stance) if isinstance(stance, list) else type(stance).__name__}")
        if not isinstance(limits, list) or len(limits) != expected_dof:
            errors.append(f"joint_abs_limits_rad length must equal {expected_dof}, got {len(limits) if isinstance(limits, list) else type(limits).__name__}")
        if isinstance(stance, list) and isinstance(limits, list) and len(stance) == expected_dof and len(limits) == expected_dof:
            for idx, (q, lim) in enumerate(zip(stance, limits)):
                qf = _try_exact_fraction(q)
                lf = _try_exact_fraction(lim)
                if qf is None or lf is None:
                    errors.append(f"Joint {idx} has non-finite or non-numeric stance/limit value")
                    continue
                if lf <= 0:
                    errors.append(f"Joint {idx} abs limit must be positive, got {lim}")
                    continue
                soft_max = lf * scale_frac
                if abs(qf) > soft_max:
                    errors.append(
                        f"Joint {idx} neutral stance |{float(qf):.3f}| exceeds {float(scale_frac):.2f}x soft limit {float(soft_max):.3f} rad"
                    )

    weight_files_found: List[str] = []
    if bundle_dir is not None:
        try:
            rel_files = list_files_bounded_contained(Path(str(bundle_dir)), root_dir=root_dir)
        except InputValidationError as exc:
            if exc.code == "DIR_NOT_FOUND":
                errors.append(f"bundle_dir does not exist: {bundle_dir}")
            elif exc.code == "NOT_A_DIRECTORY":
                errors.append(f"bundle_dir must be a directory, got file: {bundle_dir}")
            else:
                errors.append(f"bundle_dir rejected ({exc.code}): {exc.message}")
        else:
            for rel_posix in rel_files:
                if Path(rel_posix).suffix.lower() in FORBIDDEN_WEIGHT_SUFFIXES:
                    weight_files_found.append(rel_posix)
            if weight_files_found:
                errors.append(f"Non-commercial/proprietary weight files must not be committed to open bundles: {weight_files_found}")

    return {
        "schema": "guma_sonic_preflight/1.0.0",
        "robot_profile": _json_safe_profile(profile),
        "expected_dof": expected_dof,
        "soft_limit_ratio": scale_out,
        "weight_files_found": weight_files_found,
        "passed": len(errors) == 0,
        "errors": errors,
        "warnings": warnings,
    }


def audit_sonic_deploy_file(
    config_path: Path,
    bundle_dir: Optional[Path] = None,
    root_dir: Optional[Path] = None,
) -> Dict[str, Any]:
    data = load_json_exact(Path(str(config_path)), root_dir=root_dir)
    return audit_sonic_deploy_bundle(data, bundle_dir=bundle_dir, root_dir=root_dir)
