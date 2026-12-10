<div align="center">
  <h1>Unitree G1 Upper-Body Teleop &amp; SONIC Safety Stack</h1>
  <p><strong>Real-time Browser &amp; Meta Quest 3 WebXR upper-body teleoperation for Unitree G1 (29-DoF): pure-Python 7-DoF dual-arm IK (<code>&lt; 1 ms</code> on reachable targets), URDF <code>0.90x</code> soft clamping, latched E-stop watchdog, real MuJoCo physics, and <code>unitree_sdk2_python</code> <code>rt/arm_sdk</code> integration (plus G1/H2-X URDF &amp; SONIC preflight tools).</strong></p>
  <p>
    <span>🌎 <strong>English</strong></span> |
    <a href="README_zh.md">🇨🇳 简体中文</a>
  </p>
  <p>
    <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-2563EB?style=flat-square" alt="MIT License"></a>
    <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3.10+-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python 3.10+"></a>
    <img src="https://img.shields.io/badge/Version-v2.0.0-16A34A?style=flat-square" alt="v2.0.0">
    <img src="https://img.shields.io/badge/Robots-Unitree_G1_29DoF%20%7C%20H2--X_31DoF-0F172A?style=flat-square" alt="Unitree G1 and H2-X">
    <a href="https://github.com/guma-robots/guma-unitree-devkit"><img src="https://img.shields.io/badge/Part_of-GUMA_Unitree_Toolkit-F59E0B?style=flat-square" alt="Part of GUMA Unitree Toolkit"></a>
  </p>
  <p>
    <sub><strong>Systems &amp; Benchmarks:</strong> <a href="https://github.com/guma-robots/guma-motion-studio"><code>guma-motion-studio</code></a> (50 Hz SONIC Anti-Jitter + <a href="https://github.com/guma-robots/guma-motion-studio/blob/main/tools/audit_seam_continuity.py"><code>audit_seam_continuity.py</code></a>) &middot; <a href="https://github.com/guma-robots/guma-robots-studio"><code>guma-robots-studio</code></a> (Zero-Teleop Brain + <a href="https://github.com/guma-robots/guma-robots-studio/blob/main/tools/validate_semantic_map.py"><code>validate_semantic_map.py</code></a>) &middot; <a href="https://www.lllrobots.com/studio-demo/">Interactive 3D Studio Sandbox</a> &middot; <a href="https://www.lllrobots.com/en/opensource-hub.html">Open-Source Stack Benchmarks</a></sub>
  </p>
</div>

## 🎬 Live Humanoid Teleop &amp; Balance Demos

> Click either GIF to view the full **1080p MP4** clip.

<table>
  <tr>
    <td align="center" width="50%">
      <a href="https://www.lllrobots.com/assets/github-media/vid_g1_teleop_sonic_1080p.mp4"><img src="https://www.lllrobots.com/assets/github-media/gif_g1_teleop_sonic.gif" width="100%" alt="Unitree G1 Quest 3 + SONIC Whole-Body Teleoperation"></a><br>
      <strong>Quest 3 + SONIC Whole-Body Tracking</strong><br><sub>Real-time operator-to-Unitree G1 tracking workflow (click for 1080p)</sub>
    </td>
    <td align="center" width="50%">
      <a href="https://www.lllrobots.com/assets/github-media/vid_g1_sim2real_robustness_1080p.mp4"><img src="https://www.lllrobots.com/assets/github-media/gif_g1_sim2real_robustness.gif" width="100%" alt="Unitree G1 Push Recovery and MuJoCo Alignment"></a><br>
      <strong>Unitree G1 Balance &amp; MuJoCo Verification</strong><br><sub>Disturbance recovery &amp; simulation alignment before live teleop (click for 1080p)</sub>
    </td>
  </tr>
</table>

## ⚡ 30-Second Quickstart (`v2.0.0`)

Core solver, browser/WebXR UI, URDF limiter, and kinematic simulator run on **pure Python `3.10+` with zero external dependencies**. Install optional `mujoco` for real 500 Hz physics simulation, or `unitree_sdk2_python` for real Unitree G1 `rt/arm_sdk` deployment:

```bash
# 1. Install
pip install git+https://github.com/guma-robots/unitree-sonic-quest3-teleop.git

# 2. Launch the interactive Browser & Meta Quest 3 WebXR Teleop UI
#    (Desktop browsers work immediately at http://127.0.0.1:8766 via interactive sliders;
#     Meta Quest 3 WebXR immersive-vr requires serving over HTTPS / Secure Context on your LAN)
sonic-quest3-teleop serve --backend sim --port 8766

# 3. Solve 7-DoF dual-arm IK in pelvis frame (< 1 mm on reachable targets, clamped to 0.90x URDF limits)
sonic-quest3-teleop solve-ik --left 0.27,0.21,0.19 --right 0.27,-0.21,0.19 --waist-yaw 0.15

# 4. Run real 500 Hz MuJoCo physics teleop trajectory (with optional: pip install mujoco)
sonic-quest3-teleop sim-demo --backend mujoco --steps 40

# 5. Live Unitree G1 rt/arm_sdk upper-body deployment (requires fresh rt/lowstate, auth token & hardware E-stop)
sonic-quest3-teleop serve --backend sdk2 --iface eth0 --i-have-hardware-estop
```

<p align="center"><img src="https://www.lllrobots.com/assets/github-media/quickstart_terminal_preview.png" width="90%" alt="CLI Quickstart Preview"></p>

## ✨ What's New in `v2.0.0`

| Component | Module | What It Does |
| --- | --- | --- |
| **Browser &amp; Quest 3 WebXR Teleop UI** | `web_teleop_server.py` | Zero-dep HTTP server (`127.0.0.1:8766`) with live HTML5 Canvas G1 front/side FK visualizer, dual-hand 6-DoF sliders, WebXR (`XRWebGLLayer` + viewer-relative origin + tracking-loss dead-man clear), per-session token auth on `--backend sdk2`/LAN, unconditional `POST /api/v1/estop` (`Space`), and background silence watchdog |
| **7-DoF Dual-Arm DLS IK Retargeter** | `ik_retargeter.py` | Pure-Python Damped-Least-Squares IK with true nullspace projection (`(I - J^+ J)`), singularity-free `SO(3)` logarithm at 180°, `< 1 ms` solve time on reachable targets within soft limits, official Unitree G1 29-DoF joint index ordering (`0..28` + weight slot `29`), and post-clamp `UrdfLimitTable` `0.90x` position &amp; slew-rate enforcement |
| **Pluggable Execution Backends** | `backends.py` | `--backend sim` (pure-Python PD kinematic integrator), `--backend mujoco` (real 500 Hz MuJoCo `3.x`/`4.x` physics using bundled synthetic `examples/g1_29dof_upperbody.xml` or custom `--mjcf`, verified `< 0.5 mm` FK agreement in pelvis frame), and `--backend sdk2` (official `unitree_sdk2_python` `rt/arm_sdk` requiring fresh `rt/lowstate` feedback, smooth `motor_cmd[29].q` weight ramp `<= 0.2/s`, `CRC`, write confirmation, and mandatory `--i-have-hardware-estop` safety interlock) |
| **Loopback UDP Bridge, Watchdog &amp; URDF Limiter** | `transport_bridge.py`, `watchdog.py`, `urdf_limits.py`, `preflight.py` | Full `v1.1.0` backward compatibility: `loopback-demo`, `check-urdf`, `preflight`, and `simulate-bridge` |

## 🏗️ Pipeline Architecture

```text
Meta Quest 3 WebXR / Browser Sliders / UDP Frame
        │  6-DoF left & right wrist poses (pelvis frame, xyzw quat or RPY) + waist_yaw
        ▼
G1DualArmRetargeter (ik_retargeter.py)
        │  7-DoF DLS IK + nullspace projection (< 1 ms) -> 29-DoF targets
        ▼
UrdfLimitTable (urdf_limits.py)
        │  Exact 0.90x soft position & velocity slew clamping
        ▼
TeleopRuntimeWatchdog (watchdog.py)
        │  Dead-man gating, monotonic seq, silence timeout -> latched DAMPING_ESTOP
        ▼
Pluggable Backend (backends.py)
        ├── --backend sim    : Pure-Python 29-DoF PD kinematic simulator (zero deps)
        ├── --backend mujoco : Real 500 Hz MuJoCo physics + bundled G1 29-DoF MJCF
        └── --backend sdk2   : Real unitree_sdk2_python rt/arm_sdk (--i-have-hardware-estop)
```

<p align="center"><img src="https://www.lllrobots.com/assets/github-media/arch_guma_unitree_stack.png" width="100%" alt="GUMA Unitree Full-Stack Architecture"></p>

Part of the open-source **[GUMA Unitree Toolkit (`guma-unitree-devkit`)](https://github.com/guma-robots/guma-unitree-devkit)**.

## ⚠️ Hardware Safety Notice

- **`--backend sdk2` is hard-locked** behind `--i-have-hardware-estop`, requires fresh finite `rt/lowstate` feedback before arming (seeding from measured joints), checks DDS `Write()` return status, and auto-enables `X-Teleop-Token` authentication on `/api/v1/pose` and `/api/v1/reset`.
- Emergency stop (`POST /api/v1/estop`, `Space` key, or watchdog timeout) is **unconditional and never auth-gated**: it immediately latches `DAMPING_ESTOP` and releases `rt/arm_sdk` override (`motor_cmd[29].q = 0.0`, `kp = 0.0`, `kd = 8.0`). Note that releasing `rt/arm_sdk` returns control to the robot's onboard controller — it is **not** a substitute for a physical hardware E-stop switch.
- The bundled `examples/g1_29dof_upperbody.xml` uses a simplified synthetic G1 upper-body kinematic chain for rapid testing; verify exact SKU link transforms/limits against official Unitree URDFs and operate physical humanoids with a wired hardware E-stop and overhead gantry.

<details>
<summary><strong>🛠️ Development, Offline Install &amp; Test Suite</strong></summary>

```bash
# Offline install in a clean venv
pip install --no-build-isolation --no-deps .

# Backward-compatible v1.1.0 CLI commands
sonic-quest3-teleop loopback-demo --hz 50 --frames 12 --watchdog-ms 60 --dropout-ms 140
sonic-quest3-teleop check-urdf examples/g1_29dof_synthetic.urdf --safety-scale 0.90
sonic-quest3-teleop preflight --config examples/sample_sonic_deploy_config.json
sonic-quest3-teleop simulate-bridge

# Run full unit + HTTP + mock-SDK2 + real-MuJoCo test suite (81 tests)
python3 -IB -m unittest discover -s tests -v
```

</details>

## 📄 License &amp; Maintainer

Licensed under the **MIT License** ([`LICENSE`](LICENSE)). See [`SECURITY.md`](SECURITY.md) for security reporting.
Maintained by [GUMA Robots](https://www.lllrobots.com/) — commercial fleet &amp; motion tools: GUMA Robots Studio &amp; GUMA Motion Studio.
