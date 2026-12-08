# Unitree SONIC Pre-Flight, Loopback UDP Bridge & URDF Limiter (`v1.1.0`)

This repository directly provides **`unitree-sonic-quest3-teleop` (`v1.1.0`, MIT)**—a zero-dependency Python `3.10+` stdlib toolkit by **GUMA Robots** (Shanghai), builders of **GUMA Robots Studio** and **GUMA Motion Studio**—delivering a **runnable `127.0.0.1` UDP loopback teleop transport bridge (`30-120 Hz`)**, a **thread-safe runtime watchdog (`DAMPING_ESTOP` latching on dropout, sequence replay, clock-skew, or flood bursts)**, a **standard URDF XML per-joint `0.90x` soft position/velocity clamper (`29-DoF` Unitree G1 EDU & `31-DoF` H2-X fixtures)**, and a **declarative SONIC pre-flight validator**, backed by **67 offline unit and real loopback socket tests** and **4 CLI subcommands**.

## 1. Architecture, Safety Gate & Scope Diagrams

![Unitree SONIC Loopback UDP Bridge, Watchdog and URDF Limiter Pipeline](docs/arch_pipeline.svg)

![Fail-Closed Safety and Pre-Flight Boundary](docs/safety_gate_flow.svg)

![Open-Source Scope vs Commercial Studio Products](docs/opencore_scope.svg)

## 2. What Upgraded in `v1.1.0`

| Capability | `v1.0.0` Baseline | `v1.1.0` Upgrade (`MIT`, Pure Python Stdlib) |
| --- | --- | --- |
| **Transport Execution** | In-memory frame codec & ZMQ multipart envelope helper (`simulate-bridge`) | Added runnable `127.0.0.1` UDP loopback sender & receiver (`transport_bridge.py`, `30-120 Hz`, `8192 B` datagram cap, deadline-bounded polling, `WSAEMSGSIZE`/socket fault latching, and O(1) jitter telemetry) |
| **Runtime Safety Watchdog** | Frame staleness & monotonic sequence checks (`TeleopSafetyBridge`) | Added `TeleopRuntimeWatchdog` (`watchdog.py`): single-lock stop/reset/authorize serialization, dead-man/stream dropout timeout, clock-skew window, monotonic sequence replay guard, exact sliding-window rate-limit flood guard, latched `DAMPING_ESTOP`, and post-reset dead-man release rearm gate |
| **Per-Joint URDF Limits** | Flat JSON `joint_abs_limits_rad` array check | Added standard URDF XML parser & runtime clamper (`urdf_limits.py`) with DTD/XXE rejection, exact `Decimal -> Fraction` center-contracted `0.90x` position/velocity intersection, inward-safe IEEE-754 float delivery, persistent per-joint baselines, plus synthetic `29-DoF` G1 & `31-DoF` H2-X URDF fixtures |
| **End-to-End Local Demo** | `preflight`, `simulate-bridge` | Preserved both + added `--version`, `check-urdf`, and `loopback-demo` (real `127.0.0.1` UDP stream -> URDF clamp -> injected packet dropout -> `DAMPING_ESTOP`; exit `0` pass, `1` audit/demo fail, `2` validation JSON or CLI usage error) |

## 3. Quick Install & Runnable Loopback Verification (Zero External Dependencies)

The package declares `dependencies = []` (pure Python `3.10+` stdlib). Use a clean virtual environment with `setuptools>=68` and `wheel` preinstalled when running offline installs:

```bash
# 1. Install cleanly in an isolated virtual environment (zero third-party runtime deps)
pip install --no-build-isolation --no-deps .
sonic-quest3-teleop --version

# 2. Run all 67 offline unit + real 127.0.0.1 UDP loopback tests
python3 -IB -m unittest discover -s tests -v

# 3. End-to-end local UDP loopback demo (streams 50 Hz frames, clamps 0.90x URDF target,
#    injects 140 ms packet dropout > 60 ms watchdog, and proves DAMPING_ESTOP latch)
sonic-quest3-teleop loopback-demo --hz 50 --frames 12 --watchdog-ms 60 --dropout-ms 140 --strict

# 4. Validate standard URDF XML per-joint 0.90x soft limits (G1 29-DoF or H2-X 31-DoF)
sonic-quest3-teleop check-urdf examples/g1_29dof_synthetic.urdf --safety-scale 0.90 --strict
sonic-quest3-teleop check-urdf examples/h2x_31dof_synthetic.urdf --safety-scale 0.90 --strict

# 5. Backward-compatible declarative SONIC pre-flight & in-memory ZMQ framing simulation
sonic-quest3-teleop preflight --config examples/sample_sonic_deploy_config.json
sonic-quest3-teleop simulate-bridge
```

## 4. Open-Source Code (`MIT`) vs. Optional Commercial Software (`GUMA Robots`)

| Layer | Open-Source Repository (`MIT` — Commercial Use Permitted Under MIT) | Optional Commercial `GUMA Robots Studio` & `GUMA Motion Studio` (`Pro` / `Enterprise`) |
| --- | --- | --- |
| **Local Loopback Bridge, Watchdog & URDF Clamper** | Included: `127.0.0.1` UDP loopback bridge, `DAMPING_ESTOP` watchdog, exact rational `0.90x` URDF XML clamper, and declarative SONIC pre-flight validator | Commercial multi-robot fleet orchestration, teleoperation deployment onboarding, and recorded console integrations |
| **Hardware Bring-Up & Fleet Operations** | Offline & local loopback verification only (no live Meta Quest 3 OpenXR runtime or physical actuator writes) | Turnkey Unitree complete-robot supply, CAD/PDF floorplan alignment workflows, and engineering SLA support under written terms |

## 5. Honest Engineering & Safety Boundaries

- **Local Loopback, Trusted-Host Scope & Synthetic URDF QA Defaults**: `loopback-demo` exercises real OS UDP sockets strictly over `127.0.0.1` loopback (`0` external LAN/WAN packets), assuming a trusted local host (loopback provides address isolation only, not multi-tenant local process authentication). Bundled URDF files (`examples/g1_29dof_synthetic.urdf`, `examples/h2x_31dof_synthetic.urdf`) use synthetic conservative QA limits, not vendor-certified actuator ratings. No live Meta Quest 3 OpenXR runtime, physical robot DDS controller link, or hardware stop-chain latency was measured by this test suite.

- **Zero Non-Commercial Weights**: This repository contains zero neural policy checkpoints or non-commercial third-party weights.

- **Physical Deployment Prerequisite**: Real-robot deployment on **Unitree G1 EDU** or **H2-X** remains `PENDING` until validated on wired Ethernet with official Unitree SKU datasheets, `unitree_mujoco`, a load-rated overhead gantry, and a wired hardware emergency stop.

## 6. Commercial Licensing, Unitree Hardware Quotes & Live Demos

- **Open-Source License vs. Paid Products**: The MIT License governs use of this repository's open-source code, including commercial use. Separately, qualified complete Unitree robot orders (`Unitree G1 EDU`, `H2`, `R1`, `Go2 EDU`, `As2 EDU`, `B2`) may include complimentary Pro single-robot entitlements under approved written order terms—see [`COMMERCIAL_LICENSE.md`](COMMERCIAL_LICENSE.md).

- **Written Quote Within 1 Business Day (EXW / FOB / DDP)**: <https://www.lllrobots.com/en/contact.html?source=g1-edu&utm_source=github&utm_medium=readme&utm_campaign=unitree-sonic-quest3-teleop#rfq-form>

- **Zero-Login 25,645-Point 3D Virtual Sandbox**: <https://www.lllrobots.com/studio-demo/?lang=en&utm_source=github&utm_medium=readme&utm_campaign=unitree-sonic-quest3-teleop>

- **Unitree Robotics Experience Center Shanghai**: <https://www.lllrobots.com/en/shanghai-showroom.html?utm_source=github&utm_medium=readme&utm_campaign=unitree-sonic-quest3-teleop> (1F, Bldg 3, Zone B, Lane 188 Yizhou Rd, Shanghai)

- **Overseas WhatsApp Business Desk**: [+86 199 0379 9558](https://wa.me/8619903799558?text=Hi%20GUMA%20Robots%2C%20I%20found%20unitree-sonic-quest3-teleop%20on%20GitHub%20and%20would%20like%20a%20Unitree%20G1%2FH2%20EDU%20quote%20and%20commercial%20terms.) · **Direct Hotline**: `+86 400-160-6010`

## 7. License

All source code, schemas, documentation, tests, and original SVG diagrams (`docs/*.svg`) in this repository are licensed under the **MIT License** ([`LICENSE`](LICENSE)). Optional paid software products and hardware bundles are described separately in [`COMMERCIAL_LICENSE.md`](COMMERCIAL_LICENSE.md).
