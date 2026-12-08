# Simulation-First Engineering Playbook

> **Operating Principle:** Run physics, kinematics, control policies, and electrical checks on screen before committing print hours or ordering actuators. As of **December 8, 2026**, **zero physical hardware has been built or purchased** across the portfolio—simulation is the active engineering gate ahead of every shopping cart.

**Related dossiers:** [Architectures & Lightweighting](./ARCHITECTURES_AND_LIGHTWEIGHTING.md) · [Total Kinematics Portfolio & Procurement Ledger](./TOTAL_KINEMATICS_PORTFOLIO.md) · [Repository Overview](../README.md)

---

## 1. Sim-vs-Hardware Honesty Boundary

Simulation eliminates gross errors early (clashes, torque shortfalls, bad wiring, unstable gait math), but **no simulator proves physical hardware readiness**. Every simulation pass carries explicit non-transferable limits that remain open until physical bench commissioning.

| Tool / Stack | Primary Role | What It Proves Pre-Hardware | What ONLY Physical Hardware Can Prove |
|---|---|---|---|
| **Steel 0.3.0** (Skild AI) | Native Apple Silicon RL & contact-rich manipulation sim | Fast local policy iteration on MacBook; contact-rich assembly policies; multi-environment throughput before hardware exists | Real actuator thermal derating, gear/capstan backlash & compliance, sensor noise/latency, printed structural fatigue, real-world sim-to-real transfer |
| **MuJoCo** (native macOS CPU / Python) | Deterministic physics, CI walking gates (`TK1`, `dog1`, `Stringman`), pre-trained model library | Joint torque/RMS margins, gait kinematics, CAD mass/inertia consistency, closed-loop policy tracking under synthetic disturbances | `1 mm` Dyneema rope stretch/slip (`dog1`), bus voltage sag & CAN jitter (`200–250 Hz`), real IMU drift, foot friction on real floors, `TK1` fall survivability (current `TK1` sim models foot contact only) |
| **BenchTwin** (browser) | Pre-flight wiring, GPIO current, and firmware checks for Arduino/ESP32 + PWM servos | Actual Arduino C++ execution, pinout validity, electrical overcurrent bugs (e.g., `300 mA` LED drive on a `20 mA` rated pin), MG996R walking geometry | Real servo stall current spikes, mechanical binding, brownout behavior on physical batteries, **and zero support for Feetech serial-bus servos** |
| **CAD Clash & Host Firmware Suites** (`CadQuery`, `trimesh`/`FCL`, `pytest`) | Static geometry, bolt circles, swept clash checks, host-compiled safety rules | Watertight prints fitting bed limits, joint-range collision clearance, e-stop/watchdog logic parity | Dimensional printer tolerance (why `SO-101` prints `STL/Gauges/` `24.700 mm` pockets first), fastener thread engagement, crimp pull strength, part creep |

### Apple Silicon Compute Baseline

Robot simulation historically required a dedicated Linux box with an NVIDIA GPU. Two shifts remove that bottleneck for local pre-hardware work on MacBook / M1 Mac mini (`8 GB`):

1. **CPU-vectorized MuJoCo already fits a laptop:** `TK1`'s full-scale PPO walking run (`2,048` parallel environments) peaks at **`613 MB` RAM** on Apple Silicon (~`1 hr` on M5 Pro, ~`2 hrs` on an M1 Mac mini—no Isaac Lab or Linux GPU workstation required).
2. **Native Apple Silicon GPU/accelerator sim is arriving via Steel 0.3.0:** Skild AI's native Apple Silicon path targets whole-body and contact-rich training directly on a MacBook, positioning `dog1` and `TK1` policy iteration to run locally months before motors are ordered.

---

## 2. Steel 0.3.0 (Skild AI) — Native Apple Silicon Guide

*Source context: Dec 4, 2026 carousel (reviewed Dec 7, 2026).*

**Steel** is Skild AI's open-source robot simulation framework. Its headline capability for this stack is **native Apple Silicon support**, bringing high-throughput policy training and contact-rich manipulation directly onto a MacBook without requiring an NVIDIA Linux rig.

### Published Benchmarks & Release Horizon

| Demo / Component | Reported Capability | Engineering Significance for This Portfolio |
|---|---|---|
| **ImitationLab** | Trains a **Unitree G1** whole-body policy in **10 minutes on a MacBook** | Direct benchmark for `TK1` whole-body locomotion/manipulation iteration speed on local Apple Silicon hardware |
| **AlphaNIST** | **Zero-shot NIST board assembly** | Validates contact-rich manipulation physics—directly relevant to `SO-101` / `TK1` peg-in-hole and tight-tolerance grasping |
| **Robotensor** | Runs **4,096 GPU cells** in parallel | High-parallelism RL throughput path for domain-randomized walking policies (`dog1`, `TK1`) |
| **Upcoming Major Release** | Lands within weeks of early Dec 2026; **explicitly backward-compatible** with `0.3.0` | Safe to evaluate and prototype against `0.3.0` immediately without throwaway API rewrites |

### Actionable Evaluation Protocol for `dog1` and `TK1` (Pre-Hardware)

Do not migrate working `MuJoCo` CI suites to Steel blindly—**"if it holds up"** is an explicit engineering gate. Run this five-stage evaluation on Apple Silicon before standardizing Steel for `dog1` and `TK1`:

1. **Stage 1 — Local Throughput & Thermal Baseline (MacBook)**
   - Install Steel `0.3.0` natively on Apple Silicon and reproduce the ImitationLab Unitree G1 benchmark.
   - Record: wall-clock time to stable walking convergence, peak unified memory usage, sustained env-steps/second after 10 minutes (checking for thermal throttling), and whether the upcoming backward-compatible release changes stability.
   - *Pass criterion:* Equal or faster wall-clock convergence than `TK1`'s existing MuJoCo CPU PPO (`~1–2 hr` full run, `613 MB` RAM) with deterministic seed reproducibility.

2. **Stage 2 — Asset & Kinematic Fidelity Check (`dog1` & `TK1`)**
   - Import `dog1` (`12` actuated joints, coaxial 5-bar legs, `7.53 kg` model mass, `9.6:1` capstan ratio) and `TK1` (`1.12 m`, `21.8 kg` on legs, `22` RobStride joints + `4` Feetech `STS3215` joints).
   - **Critical `dog1` check:** Confirm closed-chain kinematic constraints for `dog1`'s **coaxial 5-bar linkage** solve cleanly without drift or constraint explosions under high-rate stepping.
   - **Critical `TK1` check:** Verify body masses, inertias (including `0.45 kg` order-4 leg structure reserve), and `SO-101` gripper jaw contact geometry match `spec/robot.py` and `cad/` exports.

3. **Stage 3 — Realistic Actuator & Full-Body Contact Injection**
   - Configure actuator limits rather than idealized torque motors:
     - `dog1`: cap peak joint torque at `8.7–9.4 Nm` (tested `20.6 A` vs `Kt` rating), add `200 Hz` control discretization and observation delay, and randomize stiffness around `80 Nm/rad`.
     - `TK1`: enforce per-actuator peak/rated/standstill envelopes (`RS03`: `60/20/13 Nm`, `RS06`: `36/11/8 Nm`, `RS02`: `17/6/6 Nm`, `RS00`: `14/5/3.6 Nm`, `EL05`: `6/1.8/1.1 Nm`; arm supervisor caps `9/5/3 Nm`) and `50 Hz` policy over `250 Hz` control loop.
   - Test **full-body contact geometry** on `TK1`: existing `TK1` MuJoCo simulation models contact at the feet only, so falls cannot be evaluated in software. If Steel handles full-body collision meshes cleanly, use it to study fall-mitigation reflexes (still **never** removing the physical workshop hoist requirement until hardware fall tests pass!).

4. **Stage 4 — Contact-Rich Manipulation Trial (`SO-101` / `TK1` Grasping)**
   - Use AlphaNIST-style contact tasks as a template to stress-test `TK1`'s `SO-101` gripper jaws (`1–7 cm` objects up to `0.5 kg` at `0.5–0.6 m` table height) under varied friction and object placement before building the physical top half.

5. **Stage 5 — Cross-Engine Policy Verification (No Lock-In Gate)**
   - Export any Steel-trained policy (weights/ONNX) and replay it inside the **existing MuJoCo deterministic harnesses** (`TK1`'s `tools.walk_eval` + `--stress`; `dog1`'s `sim/dog1_sim.py --headless`).
   - *Go / No-Go Decision:*
     - **GO (Adopt for training):** Steel policy beats baseline gait speed/stability on Apple Silicon AND passes existing MuJoCo torque/RMS/disturbance gates without degrading sim-to-sim transfer.
     - **HOLD (Keep MuJoCo primary):** If 5-bar loop constraints, actuator dynamics, or cross-engine replay diverge, keep MuJoCo as the primary training + CI engine and re-evaluate when Steel's backward-compatible major release lands.

---

## 3. MuJoCo 114-Model Library & Apple Silicon `dog1` Workflow

*Source context: `@how.robots.think` post (reviewed Dec 7, 2026).*

### The 114-Model Library — Facts & Gating State

- **Scope:** **114 free MuJoCo robot models** aggregated across **three open sources**, several shipping with **pre-trained walking policies**, loadable in **one line of Python**, running directly on macOS / Apple Silicon.
- **Gated-link status (honest record):** The direct links to the three curated sources are **gated behind commenting `"ROBOTS"` on `@how.robots.think`'s post — offered, not yet posted**.
  - **Action required to unlock:** Post the `"ROBOTS"` comment on `@how.robots.think`'s post if you want the exact curated 3-source bundle link.
  - **Zero-wait fallback:** Do not block `dog1` simulation on a social-media comment reply. Native macOS MuJoCo (`pip`/`uv` wheel on Apple Silicon) plus `dog1`'s own existing `sim/` stack and standard public MuJoCo model collections run immediately today.

### Getting `dog1` Walking Pre-Hardware on Apple Silicon

`dog1`'s cheapest, highest-leverage engineering path is validating closed-loop locomotion in MuJoCo months before paying **`$729.60`** for the 12 MAD Components motors (currently **ON HOLD** as of Dec 7, 2026) or buying ODrive/XDrive drives.

#### Step 1 — Establish the Local MuJoCo Baseline (Today, `$0`)

Inside the `dog1` repository on macOS:

```sh
# 1. Verify CAD-derived MuJoCo model agrees with host-compiled Teensy firmware kinematics
uv run python -m sim.model --check

# 2. Run the 15-second headless trot acceptance benchmark (15,000 steps @ 1 ms)
uv run python sim/dog1_sim.py --headless

# 3. Run interactive browser teleop + virtual camera against the simulated robot
uv run python sim/sim_server.py            # ws://127.0.0.1:8765
node app/serve.mjs                         # http://127.0.0.1:8080/
```

Current baseline (`dog1` spec check 6): `2 Hz` trot achieving **`0.43 m/s`** at a `500 mm/s` command, tilt within `10 deg`, clearance `> 150 mm`, over `>= 5 m` (`15,000` steps).

#### Step 2 — Benchmark Against Reference Quadruped Models & Pre-Trained Policies

Once the `@how.robots.think` `"ROBOTS"` link bundle is unlocked (or using public MuJoCo quadruped references in the same `7–12 kg` class):

1. **Load a reference quadruped in one line of Python** on Apple Silicon to inspect its MJCF contact parameters (`condim`, `solref`, `solimp`, foot sphere friction, joint damping/armature) side by side with `dog1`'s `sim/model.py`.
2. **Audit pre-trained walking policy interfaces:** extract the observation vector (projected gravity, angular velocity, joint pos/vel, last action, velocity command), control frequency (`50 Hz` policy over `200 Hz` PD loop), and reward terms (base velocity tracking, foot air-time, torque penalty, action-rate smoothness).
3. **Retarget to `dog1`:** train a closed-loop locomotion policy for `dog1` that actually closes the loop on IMU orientation and foot-contact state—closing `dog1`'s current open gap where foot contacts are reported but unused for gait timing.

#### Step 3 — Close `dog1`'s Known Sim-to-Real Honesty Gaps Before Un-Holding Hardware

`dog1`'s current MuJoCo check (`D48`) explicitly warns that **"trots at `0.4 m/s`" remains open until real hardware does it**. Before releasing the `$729.60` MAD motor order, add these four realism perturbations in MuJoCo and verify the gait/policy still survives:

| Current Sim Simplification (`dog1` `D48`) | Pre-Hardware Sim Stress Test to Add | Target Pass Condition |
|---|---|---|
| Rigid `9.6:1` gear; zero `1 mm` Dyneema rope stretch or slip | Add series compliance / backlash jitter (`±2–3 deg` equivalent at joint) and stiffness sweep (`60–320 Nm/rad`, since `320 Nm/rad` currently fails `0.4 m/s`) | Stable trot with no divergence across full stiffness band |
| Ideal torque source; no motor torque-speed curve or bus sag | Clamp joint torque to `<= 8.7 Nm` (`Kt` conservative bound vs `9.4 Nm` peak at `20.6 A`) + linear back-EMF speed roll-off | Peak & RMS joint torque stay within thermal envelope |
| `1 ms` target updates vs real `200 Hz` shared CAN bus | Decimate commands to `200 Hz` (`5 ms`) with `1–2` cycle random transport delay | Zero roll-over or stride instability under `5–10 ms` latency |
| Perfect encoders & IMU; flat floor | Inject IMU gyro/accel bias noise, `±0.5 kg` mass shift, and friction sweep (`0.4–1.0`) | Completes `>= 5 m` trot at `>= 0.4 m/s` within `10 deg` tilt |

#### Other Portfolio MuJoCo Assets Already Available

- **`Stringman` (Neufangled Robotics):** Ships an official **MuJoCo simulation** plus a published teleoperation dataset (**`16` episodes, `30 fps`, four cameras**) for practicing room-scale cable-driven control and LeRobot policy pipelines before hanging anchors in Virginia (`Dec 17 – Jan 11`).
- **`TK1` (Total Kinematics):** Complete CAD-derived MuJoCo model across all three lower modules (`stand`, `wheels`, `legs`), with deterministic gates (`tools.walk_eval --stress`, `tests/test_grasp.py` on real `SO-101` jaw faces, and `KineBench` MCP agent benchmarks) running end-to-end on macOS.

---

## 4. BenchTwin Pre-Flight Guide

*Source context: BenchTwin reel (shared Dec 5, 2026).*

**BenchTwin** is a **free browser-based simulator** containing **9,500+ real electronic and mechanical parts** that executes **actual Arduino code** and verifies electrical circuits before purchase (*"build it before you buy it"*).

### Demonstrated Proof Points

- **Electrical fault detection:** In the demo build, BenchTwin automatically flagged a **`300 mA` LED drive against a `20 mA` component/pin rating**—exactly the class of silent smoke-on-first-power error that costs days of troubleshooting.
- **Full electromechanical walk test:** The **BenchTwin hexapod** (**`18× MG996R`** servos on a **`160 × 240 mm`** body) was both designed and **walk-tested** directly inside the browser before buying a single servo.

### Where BenchTwin Shines in This Portfolio

| Target Build | What to Pre-Flight in BenchTwin | Concrete Mistakes Caught Before Ordering |
|---|---|---|
| **Hexapods** (`18× MG996R` 18-DOF tripod/wave gaits) | Full `18`-servo PWM routing (e.g., dual `PCA9685` / Arduino Mega/ESP32), gait IK firmware, power rail current draw | Pin conflicts, inverted leg-mirror signs, tripod stance tipping, regulator overload when all 18 MG996Rs draw peak current |
| **Rocky Desk Robot** (`@casey.aicreates` ESP32 breadboard prototype) | ESP32 GPIO map, pan/tilt neck servos, OLED/TFT face screen, speaker amp, camera power rail | Over-driven GPIO pins, missing logic-level shifting, 3.3 V / 5 V rail collisions, brownout resets when servos move during speech |
| **`hand1` Electrical Sub-Checks** (RP2040 / Arduino-compatible PWM + `MG90S`/`MG996R`) | Breadboard sanity check of dual-`PCA9685` I2C addressing, `5.5 V` servo bus separation, logic/power ground wiring | I2C address collisions, accidental servo back-feeding into MCU logic rail, overcurrent branch wiring |

### Hard Technical Boundary (Strict Scope Limit)

> **CRITICAL LIMITATION:** BenchTwin **does NOT model Feetech serial-bus servos** (`STS3215`, `SCS0009`), half-duplex TTL bus protocols (STS/SCS), RobStride CAN actuators, or Hugging Face LeRobot camera-policy pipelines.

- **Use BenchTwin for:** Arduino / ESP32 + standard PWM hobby-servo builds (`Hexapods`, `Rocky` desk companion, discrete breadboard I/O checks).
- **Do NOT use BenchTwin for:** `SO-101`, `AmazingHand`, `XLeRobot`, `Stringman`, `TK1`, `glove1` (DYNAMIXEL Protocol 2.0), or `dog1` (FOC/CAN capstan drives). Use MuJoCo, Steel, CadQuery clash checks, and vendor-specific bench commissioning gates instead.

### 5-Step BenchTwin Pre-Flight Checklist (Arduino / ESP32 Builds)

1. **Select exact BOM parts** from the `9,500+` part library (do not substitute generic placeholders for voltage regulators, MOSFETs, or servos).
2. **Wire the full power tree** including battery/PSU rail, buck converters, fuses/switches, and shared star ground.
3. **Run the electrical rules check** and resolve every current-rating, voltage-mismatch, or floating-pin warning (e.g., `20 mA` GPIO limits) before writing motion code.
4. **Paste the real Arduino/ESP32 sketch** and step through power-on homing, single-joint sweeps, and full coordinated motion (e.g., 18-servo hexapod tripod gait or Rocky head commands: look left/right/up/center/sleep).
5. **Freeze the pin map and BOM** only after zero electrical warnings and clean motion in the browser—then order parts.

---

## 5. Portfolio-Wide Pre-Flight Decision Matrix

Use this routing table to pick the exact simulation and verification tool before placing any hardware order:

| Robot / Build | Physics / Policy Sim | Electrical / Wiring Pre-Flight | Mandatory First Hardware Gate |
|---|---|---|---|
| **SO-101** (leader + follower) | LeRobot / MuJoCo arm kinematics | Manual PSU (`5 V`) & Waveshare bus check (*not BenchTwin*) | Print `STL/Gauges/` (`24.700 mm` pocket) before 2-day arm print; verify `7.4 V` `C001`/`C044`/`C046` variants (never `12 V C047`) |
| **AmazingHand** | `rustypot` / kinematics | Manual `5 V` bus check (*not BenchTwin*) | Confirm single-axis `SCS0009` `C001` (never `C013`), `5 V` rail only (never `12 V`), distinct servo IDs for pairs |
| **Stringman** (Arpeggio) | Official **MuJoCo sim** + `16`-ep dataset | Neufangled `$55` pre-made PCBs-and-wires set | Stud-mounted corner anchors in VA (`Dec 17 – Jan 11`), verify `28 N` tension brake drop test |
| **XLeRobot** | LeRobot + SO-101 sim | Base drive + cart balance check | Complete `SO-101` teleop + ACT benchmark first |
| **Hexapods** (18-DOF) | **`hexapod_sim.py`** (gait/IK/stability/torque) → **BenchTwin** (walk-test `18× MG996R`) | **`hexapod_sim.py --preflight`** → **BenchTwin** (Arduino sketch + current check) | Bench current measurement at full stance before untethered battery run |
| **Rocky** (ESP32 desk companion) | **`rocky_eyes.h`** (host C++17 tests) + **`rocky_brain.py`** → **BenchTwin** (servo/screen/GPIO loop) | **`ROCKY-BUILD.md`** 5 V rail budget + **BenchTwin** (catch GPIO overcurrent) | Breadboard voice/face loop verification (`~$2.25/mo` cloud or local `Whisper`/`Gemma`/`XTTS`) |
| **TK1** (modular humanoid) | **MuJoCo** (CI PPO + `walk_eval`) → evaluate **Steel 0.3.0** | `tools/harness`, `lowlevel/safety.py` tests | Order 1 bench kit (`C1–C4`) + stand top-half (`C5–C7`) before legs; **workshop hoist mandatory** on every walk |
| **hand1** (18-DOF tendon hand) | `trimesh`/`FCL` clash + `app/main.py` sim | BenchTwin PWM sanity + `docs/wiring.md` meter checks | Pull-test crimped `0.8 mm` wrist tendon to `295 N`; verify MG90S/MG996R rotation direction before fitting spools |
| **glove1** (13-DOF wearable) | `app/main.py --sim` + host-compiled `controller.cpp` | Host firmware tests (`OpenRB-150` compiles) | **PRINT/WEAR HOLD** until 4 Dec 7 CAD blockers (`GLOVE1-CAD-1/4/5/10`) are redesigned; then measure XL330 current-torque curve |
| **dog1** (12-DOF quadruped) | **MuJoCo** (existing sim + 114-model refs) → evaluate **Steel 0.3.0** | `firmware/` PlatformIO + host C wrapper | Resolve motor shaft (`D36`, test 2 samples) & XDrive clash (`10/12` boards) before un-holding `$729.60` MAD motor order |
