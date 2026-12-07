# Unitree SONIC Pre-Flight & Serialized Quest 3 Frame Toolkit (`v1.0.0`)

This repository directly provides a **zero-dependency serialized Quest 3 teleoperation frame simulator and declarative SONIC deployment pre-flight validator** for **Unitree G1 EDU (29-DOF) and H2-X (31-DOF)** humanoids in 2026. Maintained by **GUMA Robots** (Shanghai)—builders of **GUMA Robots Studio** and **GUMA Motion Studio**—this MIT-licensed package ships **18 passing offline unit tests**, enforces strict schema/Boolean/finite-math checks on serialized frames, validates declared `0.90x` soft joint-limit margins and stop-latency settings, and contains **zero proprietary model weights**.

## 1. Architecture, Safety Gate & Scope Diagrams

![Unitree SONIC Pre-Flight and Quest 3 Serialized Frame Pipeline](docs/arch_pipeline.svg)

![Fail-Closed Safety and Pre-Flight Boundary](docs/safety_gate_flow.svg)

![Open-Source Scope vs Commercial Studio Products](docs/opencore_scope.svg)

## 2. Open-Source Code (`MIT`) vs. Optional Commercial Software (`GUMA Robots`)

| Capability | Open-Source Repository (`MIT` — Commercial Use Permitted Under MIT) | Optional Commercial `GUMA Robots Studio` & `GUMA Motion Studio` (`Pro` / `Enterprise`) |
| --- | --- | --- |
| **Serialized Quest 3 Frame Safety Bridge** | Included: offline schema `v1.0` framing, strict Boolean dead-man & E-stop checks, finite velocity guard, staleness watchdog, and workspace clamping | Full commercial teleoperation deployment support and recorded console integrations |
| **Declarative SONIC Pre-Flight Validator** | Included: offline validation of declared `29/31-DOF` neutral stances (`0.90x` margin), declared stop-latency bounds, explicit NIC/TCP settings, and zero weight files | Commercial multi-robot show orchestration, simulation-screened motion catalog, and engineering support under written SLA |
| **Hardware Bring-Up & Fleet Ops** | Offline config & frame validation only (no live Quest 3 transport, controller link, or hardware latency measurement) | Turnkey multi-robot workflows, recorded CAD/PDF floorplan alignment tooling, and 1-on-1 engineering onboarding |

## 3. Quick Usage (Zero External Dependencies)

The bundled `examples/sample_sonic_deploy_config.json` uses synthetic example joint limits (`2.2 rad`), an example wired NIC (`enp3s0`), and a local loopback endpoint (`tcp://127.0.0.1:5555`).

```bash
# 1. Run all 18 deterministic offline unit tests
python3 -m unittest discover -s tests -v

# 2. Validate the example declarative SONIC deployment config fail-closed (exit 1 on defect)
PYTHONPATH=src python3 -m sonic_quest3_teleop.cli preflight --config examples/sample_sonic_deploy_config.json

# 3. Run the deterministic in-memory serialized frame & E-stop latching simulation
PYTHONPATH=src python3 -m sonic_quest3_teleop.cli simulate-bridge
```

## 4. Honest Engineering & Safety Boundaries

- **Offline Simulation & Declarative Validation Only**: This repository validates serialized frames in memory and checks declarative deployment settings offline. No live Meta Quest 3 network transport, physical robot controller connection, or hardware stop-chain latency was measured by this test suite.

- **Zero Non-Commercial Weights**: This repository contains zero neural policy checkpoints or non-commercial third-party weights.

- **Physical Deployment Prerequisite**: Real-robot deployment on **Unitree G1 EDU** or **H2-X (25p9)** remains `PENDING` until validated on wired Ethernet with `unitree_mujoco`, a load-rated overhead gantry, and a hardware emergency stop. Unitree H2 / H2-X (25p9) targets full-size bipedal research and static display rather than commercial stage dancing.

## 5. Commercial Licensing, Unitree Hardware Quotes & Live Demos

- **Open-Source License vs. Paid Products**: The MIT License governs use of this repository's open-source code, including commercial use. Separately, qualified complete Unitree robot orders (`Unitree G1 EDU`, `H2`, `R1`, `Go2 EDU`, `As2 EDU`, `B2`) may include complimentary Pro single-robot entitlements under approved written order terms—see [`COMMERCIAL_LICENSE.md`](COMMERCIAL_LICENSE.md).

- **Written Quote Within 1 Business Day (EXW / FOB / DDP)**: <https://www.lllrobots.com/en/contact.html?source=g1-edu&utm_source=github&utm_medium=readme&utm_campaign=unitree-sonic-quest3-teleop#rfq-form>

- **Zero-Login 25,645-Point 3D Virtual Sandbox**: <https://www.lllrobots.com/studio-demo/?lang=en&utm_source=github&utm_medium=readme&utm_campaign=unitree-sonic-quest3-teleop>

- **Unitree Robotics Experience Center Shanghai**: <https://www.lllrobots.com/en/shanghai-showroom.html?utm_source=github&utm_medium=readme&utm_campaign=unitree-sonic-quest3-teleop> (1F, Bldg 3, Zone B, Lane 188 Yizhou Rd, Shanghai)

- **Overseas WhatsApp Business Desk**: [+86 199 0379 9558](https://wa.me/8619903799558?text=Hi%20GUMA%20Robots%2C%20I%20found%20unitree-sonic-quest3-teleop%20on%20GitHub%20and%20would%20like%20a%20Unitree%20G1%2FH2%20EDU%20quote%20and%20commercial%20terms.) · **Direct Hotline**: `+86 400-160-6010`

## 6. License

All source code, schemas, documentation, tests, and original SVG diagrams (`docs/*.svg`) in this repository are licensed under the **MIT License** ([`LICENSE`](LICENSE)). Optional paid software products and hardware bundles are described separately in [`COMMERCIAL_LICENSE.md`](COMMERCIAL_LICENSE.md).
