> ⭐ **Part of the All-in-One [GUMA Unitree Toolkit (`guma-unitree-devkit`)](https://github.com/guma-robots/guma-unitree-devkit)** — star our flagship monorepo to get the complete open-source Unitree G1 / H2-X / As2-W / B2-Ex robotics stack in one install!

<div align="center">
  <h1>Unitree SONIC &amp; Quest 3 Whole-Body Teleop</h1>
  <p><strong>Real-time local UDP loopback teleoperation bridge (30–120 Hz), URDF per-joint <code>0.90x</code> position/velocity clamping, and latched E-stop watchdog for Unitree G1 (29-DoF) &amp; H2-X (31-DoF) humanoids.</strong></p>
  <p>
    <span>🌎 <strong>English</strong></span> |
    <a href="README_zh.md">🇨🇳 简体中文</a>
  </p>
  <p>
    <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-2563EB?style=flat-square" alt="MIT License"></a>
    <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3.10+-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python 3.10+"></a>
    <img src="https://img.shields.io/badge/Robots-Unitree_G1_29DoF%20%7C%20H2--X_31DoF-0F172A?style=flat-square" alt="Unitree G1 and H2-X">
    <a href="https://github.com/guma-robots/guma-unitree-devkit"><img src="https://img.shields.io/badge/Part_of-GUMA_Unitree_Toolkit-F59E0B?style=flat-square" alt="Part of GUMA Unitree Toolkit"></a>
    <a href="https://www.lllrobots.com/studio-demo/?lang=en&utm_source=github&utm_medium=readme&utm_campaign=unitree-sonic-quest3-teleop"><img src="https://img.shields.io/badge/3D_Sandbox-Try_Free_Online-16A34A?style=flat-square" alt="3D Sandbox"></a>
  </p>
</div>

## 🎬 Live Humanoid Teleop &amp; Robustness Demos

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

## ⚡ 3-Step Quickstart (Runs Locally on `127.0.0.1`)

Runs cleanly on standard Python `3.10+` with no external runtime packages required:

```bash
# 1. Install into a clean virtual environment
pip install --no-deps git+https://github.com/guma-robots/unitree-sonic-quest3-teleop.git

# 2. Run the live 50 Hz 127.0.0.1 UDP loopback demo (streams Quest 3 frames, clamps 0.90x URDF joint targets,
#    injects a real packet dropout > watchdog timeout, and proves latched DAMPING_ESTOP)
sonic-quest3-teleop loopback-demo --hz 50 --frames 12 --watchdog-ms 60 --dropout-ms 140

# 3. Inspect exact 0.90x soft position & velocity limits from a standard URDF XML file
sonic-quest3-teleop check-urdf examples/g1_29dof_synthetic.urdf --safety-scale 0.90
```

<p align="center"><img src="https://www.lllrobots.com/assets/github-media/quickstart_terminal_preview.png" width="90%" alt="CLI Quickstart Preview"></p>

## ✨ Key Capabilities (`v1.1.0`)

| Component | What It Does |
| --- | --- |
| **Loopback UDP Transport Bridge** (`transport_bridge.py`) | Real `127.0.0.1` UDP sender/receiver (`30–120 Hz`) with jitter telemetry, bounded datagrams, and socket-error E-stop latching |
| **Runtime Safety Watchdog** (`watchdog.py`) | Dead-man &amp; dropout timeout, monotonic sequence replay protection, clock-skew bounds, flood rate limiter, and post-reset dead-man release rearm gating |
| **Standard URDF XML Per-Joint Limiter** (`urdf_limits.py`) | Parses standard `<robot><joint><limit/></joint></robot>` XML and enforces exact `0.90x` soft position &amp; velocity clamping for Unitree G1 (`29-DoF`) and H2-X (`31-DoF`) |
| **Deployment Config Checker** (`preflight.py`) | Checks explicit wired NICs, neutral stance margins, and zero bundled proprietary policy weights |

## 🏗️ Part of the GUMA Unitree Full Stack

<p align="center"><img src="https://www.lllrobots.com/assets/github-media/arch_guma_unitree_stack.png" width="100%" alt="GUMA Unitree Full-Stack Architecture"></p>

Looking for turnkey multi-robot navigation, choreography, or genuine Unitree hardware? Explore **[GUMA Unitree Toolkit](https://github.com/guma-robots/guma-unitree-devkit)**, **[GUMA Robots Studio](https://www.lllrobots.com/en/studio.html?utm_source=github&utm_medium=readme&utm_campaign=unitree-sonic-quest3-teleop)**, **[GUMA Motion Studio](https://www.lllrobots.com/en/motion-studio.html?utm_source=github&utm_medium=readme&utm_campaign=unitree-sonic-quest3-teleop)**, or our **[Zero-Login 3D Sandbox](https://www.lllrobots.com/studio-demo/?lang=en&utm_source=github&utm_medium=readme&utm_campaign=unitree-sonic-quest3-teleop)**.

- **Complete Unitree G1 EDU / H2-X Quotes (EXW / FOB / DDP)**: [Request Written Quote](https://www.lllrobots.com/en/contact.html?source=g1-edu&utm_source=github&utm_medium=readme&utm_campaign=unitree-sonic-quest3-teleop#rfq-form)
- **Overseas WhatsApp Business**: [+86 199 0379 9558](https://wa.me/8619903799558?text=Hi%20GUMA%20Robots%2C%20I%20found%20unitree-sonic-quest3-teleop%20on%20GitHub%20and%20would%20like%20a%20Unitree%20G1%20EDU%20quote.) · **Hotline**: `+86 400-160-6010`

## ⚠️ Hardware Safety Note

- `loopback-demo` runs real OS UDP sockets strictly over `127.0.0.1` loopback (`0` external LAN/WAN traffic or live motor writes) and uses synthetic conservative URDF fixtures (`examples/g1_29dof_synthetic.urdf`, `examples/h2x_31dof_synthetic.urdf`).
- This repository contains zero proprietary policy weights and does not measure live Meta Quest 3 OpenXR runtime or hardware E-stop latency.
- Always validate physical deployment against official Unitree SKU datasheets, `unitree_mujoco`, a wired hardware E-stop, and a load-rated overhead gantry.

<details>
<summary><strong>🛠️ Development, Offline Install &amp; Testing</strong></summary>

```bash
# Offline install in a venv with setuptools>=68 and wheel preinstalled
pip install --no-build-isolation --no-deps .

# Backward-compatible deployment check & in-memory ZMQ framing demo
sonic-quest3-teleop preflight --config examples/sample_sonic_deploy_config.json
sonic-quest3-teleop simulate-bridge

# Run the offline unit + real 127.0.0.1 UDP loopback test suite
python3 -IB -m unittest discover -s tests -v
```

Licensed under the **MIT License** ([`LICENSE`](LICENSE)). See [`SECURITY.md`](SECURITY.md) and [`COMMERCIAL_LICENSE.md`](COMMERCIAL_LICENSE.md) for details.

</details>
