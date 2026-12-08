# Reference Architectures, Lightweighting & Inspiration Shelf

> **Scope:** Architectural teardowns, kinematic and drive-train alternatives, quantitative simulation-first lightweighting transfer rules, and a structured inspiration shelf for `TK1`, `dog1`, `SO-101`, `hand1`, and companion builds. Every gated link, unresolved spec discrepancy, and simulation-only boundary is explicitly marked.

**Related dossiers:** [Simulation-First Engineering Playbook](./SIM_FIRST_PLAYBOOK.md) · [Total Kinematics Portfolio & Procurement Ledger](./TOTAL_KINEMATICS_PORTFOLIO.md) · [Repository Overview](../README.md)

---

## 1. Humanoid Reference Architecture: Roboto Origin (RoboParty) vs. TK1

*Source context: Roboto Origin shared Dec 6, 2026.*

**Roboto Origin** is a full-scale, high-dynamics open-source humanoid (`1.25 m`, `34 kg`, `23 DOF`, `120 Nm` leg torque) that walks, runs, and jumps with its entire stack published publicly. Nobody builds a `34 kg` running biped casually—its strategic value to Total Kinematics is as **`TK1`'s reference architecture**: showing what a serious open humanoid ships, how its subsystems scale, and in what order to adopt capabilities.

### Side-by-Side Architecture Comparison

| Dimension | Roboto Origin (RoboParty) | TK1 (Total Kinematics) | Architectural Delta & Takeaway |
|---|---|---|---|
| **Height** | `1.25 m` | `1.12 m` (`1.04 m` without iPhone 16 Pro face) | Similar child-scale silhouette; `TK1` is ~`10%` shorter and targets `0.5–0.6 m` table manipulation |
| **Total Mass** | `34 kg` | `21.8 kg` CAD on legs (`20.98 kg` parts + `0.78 kg` fasteners vs `21.88 kg` cap; `9.7 kg` top module alone) | `TK1` is **`35.9%` lighter**—lower inertia, safer workshop hoisting, lower cost, but far tighter structural/thermal mass margins |
| **Degrees of Freedom** | `23 DOF` | `22` RobStride body DOF (`12` legs + `10` arms) + `4` Feetech `STS3215` (`2` neck + `2` SO-101 grippers) = `26` actuated | Comparable body articulation; `TK1` trades `2` arm DOFs (5-DOF arms vs 6/7-DOF) and waist yaw for a rigid 4-bolt modular waist (`stand` / `wheels` / `legs`) |
| **Peak Leg Torque** | `120 Nm` | `60 Nm` peak (`RS03` at hip roll/pitch & knee; `20 Nm` rated, `13 Nm` standstill); `36 Nm` ankle pitch (`RS06`); `17 Nm` hip yaw (`RS02`); `14 Nm` ankle roll (`RS00`) | Roboto Origin has **2× peak leg torque** (`3.53 Nm/kg` vs `TK1`'s `2.75 Nm/kg`), enabling running and jumping; `TK1` is intentionally sized for `0.3 m/s` walking and static table manipulation |
| **Dynamic Envelope** | Walks, runs, jumps | Simulated `0.3 m/s` forward walk, `0.15 m/s` lateral, `0.6 rad/s` turn; `0.5 kg` grasp per hand | Do **not** chase running/jumping on `TK1` v1's `60 Nm` `RS03` legs (`hip_roll` already sits at `13.28 Nm` cyclic with `0.5 kg` carried vs `13.00 Nm` standstill) |
| **Structure & Materials** | Full custom metal/PCB humanoid airframe (CAD & PCBs public) | Modular plate yokes (`6061` machined brackets, laser-cut `6061` / bent `5052` sheet) + FDM/MJF (`PA6-CF` adapters/spacers, `PETG` mounts, `MJF PA12` head, `SO-101` grippers) | `TK1`'s bolted plate-yoke + FDM adapter approach avoids custom tube bonding and enables fast desktop iteration once the Bambu H2D (`#6702`) or PCBWay (`50%` off) pipeline activates |
| **Control & Middleware** | Firmware + **`ROS 2`** | Low-level `250 Hz` SocketCAN daemon (`Intel N100`, `Ubuntu 24.04`) + **`MCP` server** + **`KineBench`** (frontier-model control) | `TK1`'s differentiator is native **`MCP`** agent control (validated alongside `Stringman`); `ROS 2` is optional future interoperability, not a prerequisite |
| **Simulation & RL Stack** | Public `URDF/MJCF` + **`Isaac Lab + RSL-RL`** | CAD-derived **`MuJoCo`** + CPU PPO (`613 MB` RAM, `2,048` envs on MacBook/M1) → evaluating **Steel 0.3.0** | `TK1` avoids the NVIDIA/Isaac Lab dependency today while retaining full `URDF/MJCF` portability |
| **Open-Source Artifact Set** | CAD, PCBs, BOM, firmware, `ROS 2`, `URDF/MJCF`, `Isaac Lab + RSL-RL` | `spec/` single source of truth, CadQuery CAD, `MuJoCo` sim, `lowlevel/`, `sysid/`, `skills/`, `mcp_server/`, `kinebench/`, `ios/`, BOM, build/harness docs | `TK1` already matches Roboto Origin's publication breadth—missing only custom PCB consolidation and physical commissioning data |

### What to Adopt from Roboto Origin — And in What Order

| Priority | Adoption Item | Target Milestone | Why This Order |
|---|---|---|---|
| **1 (Now — Pre-Hardware)** | **Single-package artifact parity** (`CAD + BOM + URDF/MJCF + firmware + training scripts` synchronized to one spec) | Before `TK1` Order 1 (`bench kit`) | Already largely achieved in `TK1`'s `spec/`-driven pipeline; keep `URDF/MJCF` cleanly exportable so both `MuJoCo` and `Steel 0.3.0` consume the exact same robot description |
| **2 (Commissioning C1–C7)** | **Systematic actuator bench sysid + firmware-to-sim loop closure** | `TK1` Order 1–2 (`bench kit` + top half on stand) | Roboto Origin's public firmware + sim alignment depends on real actuator parameters; `TK1`'s `sysid/` bench tests (`C1–C4`) must replace nominal vendor curves before leg ordering |
| **3 (Post-Stand / Rev 2)** | **Custom PCB consolidation** (power distribution, CAN hub, e-stop relay, servo buck) | `TK1` v1.5 / v2 after weighing real electronics | `TK1`'s discrete electronics (`Class T` fuse block, `RSDW60G-12`, stop-delay relay, USB converter, phone PD, speakerphone) currently press the `1.66 kg` electronics cap; one integrated torso carrier PCB cuts mass and harness failure points |
| **4 (Optional Interop)** | **Thin `ROS 2` bridge alongside `MCP`** | After `TK1` walks on hardware | Never replace `MCP` (which gives frontier models direct vision + tool control); add a thin `ROS 2` topic/TF bridge only when external navigation or community teleop tools need it |
| **5 (TK2 Horizon Only)** | **`100–120 Nm` leg actuators + GPU-parallel dynamic RL (`Steel` / `Isaac Lab + RSL-RL`)** | `TK2` (next airframe generation) | Running and jumping require ~`2×` torque density and higher structural stiffness than `TK1`'s `21.8 kg` / `60 Nm` legs; prove reliable `0.3 m/s` walking under the workshop hoist first |

---

## 2. Kevin Wood's 7-DOF Arm — Redundancy & Backdrivability Study

*Source context: shared Dec 6, 2026.*

- **What it is:** A scratch-built, 3D-printed **7-DOF humanoid arm** (~**`$2,000`**), explicitly engineered to be **lightweight and backdrivable**.
- **Gated-link honesty note:** The full build video is **gated behind a comment — offered, not yet posted**. Treat this entry as a kinematic architecture reference until the build video and mechanical details are unlocked.

### Engineering Value: Why 7-DOF + Backdrivability Matters

| Concept | Mechanics & Math | Concrete Transfer to `TK1` & `SO-101` |
|---|---|---|
| **7th-DOF Redundancy (Swivel Angle / Null Space)** | End-effector pose in 3D space uses `6` constraints (`x, y, z, roll, pitch, yaw`). A `7`-DOF arm leaves a **1-DOF self-motion manifold**—the elbow can orbit around the shoulder-to-wrist line without moving the hand. | `TK1` v1 uses `5`-DOF arms (`shoulder pitch/roll`, `arm yaw`, `elbow`, `wrist roll`)—forcing top-down side grasps at a `0.5–0.6 m` table. Moving to `7`-DOF in a future `TK2` arm allows **elbow placement** to clear torso/table obstacles, dodge joint singularities, and minimize gravity-holding torque on `RS02`/`RS00`/`EL05` joints. |
| **Backdrivability (Low Reflected Inertia)** | Low gear ratios or transparent drives (planetary/capstan/quasi-direct-drive) let external forces spin the motor backward smoothly without stripping gears. | Enables **compliant contact** during table/drawer manipulation, safer human proximity, and **direct kinesthetic teaching** (grab the arm itself to record demos—removing the need for a separate leader arm like `SO-101`'s 2-arm rig!). |
| **Cost Anchor (`~$2,000` per arm)** | `~$2,000` scratch-built printed 7-DOF arm vs `$348.18` US-retail all-in (`$229.88` official Alibaba) for an entire `SO-101` leader+follower pair. | Confirms the right sequencing: learn imitation learning and manipulation on `SO-101` (`$348.18` all-in) and `TK1`'s `5`-DOF arms first, then study Kevin Wood's build once unlocked as the blueprint for a `TK2` 7-DOF compliant arm. |

---

## 3. Cocobot (`@coco_.labs`) — Zero-Backlash Capstan Backup Path

*Source context: shared Dec 6, 2026 (`@coco_.labs`).*

**Cocobot** is a DIY cable-driven robotic arm positioned as the primary **fallback / challenger to `SO-101`** if printed gear trains or budget bus-servo gearboxes introduce unacceptable backlash.

### Exact Specifications & Honest Caveats

| Parameter | Recorded Fact | Verification / Risk Note |
|---|---|---|
| **Axis Count** | **Unresolved discrepancy:** `@coco_.labs` bio says **5-axis**; the video says **6-axis** | **Do not order parts** until the exact kinematic chain and DOF count are verified directly from the STLs/guide |
| **Part Count & CAD** | **`332` total parts**, **`97` free STLs** | Substantially higher mechanical assembly complexity than `SO-101` |
| **Actuation & Mechanics** | **`7` motors**, **`18` bearings**, **capstan drives** | Bearing-supported capstan drums eliminate gear backlash and give smooth mechanical transmission |
| **Estimated Cost & Docs** | **`~€490`** with a **`128`-step build guide** | Higher capital and assembly commitment than an all-in `SO-101` pair (`$348.18` US retail / `$229.88` Alibaba) before shipping |
| **Access Status** | **Gated behind commenting `"COCO"` — offered, not yet posted** | Links and free STLs are not yet pulled locally |

### Why Capstan Drives Matter — And When to Trigger the Backup

1. **Zero-backlash advantage:** Tensioned cable-on-capstan drives deliver **zero backlash**, high torsional stiffness, and clean backdrivability that 3D-printed gear trains and budget `STS3215` gearboxes (`1/345`, `1/191`, `1/147`) cannot match.
2. **Direct cross-pollination with `dog1`:** `dog1` already relies on **`9.6:1` `1 mm` Dyneema rope capstans** printed in `PET-CF`. Studying Cocobot's drum grooving, tensioner hardware, bearing pre-load (`18` bearings), and rope-termination mechanics transfers directly to `dog1`'s legs.
3. **Escalation Trigger (SO-101 → Cocobot):**
   - **Stay on `SO-101` first** because it is half the cost, native to Hugging Face `LeRobot`, has zero unresolved DOF ambiguity, and its grippers plug directly into `TK1`.
   - **Trigger Cocobot ONLY if:** (a) finished `SO-101` arms exhibit gear backlash or joint slop that ruins fine manipulation tasks (e.g., chess pieces, tight insertion), AND (b) the `"COCO"` link is unlocked, the 5-vs-6 axis discrepancy is resolved, and a clean Python/LeRobot control interface is confirmed.

---

## 4. K12 Lightweighting (`@jjr.makes`) — Quantitative Transfer Guide

*Source context: shared Dec 7, 2026 (`@jjr.makes`).*

The K12 jet-powered humanoid demonstrated systematic **simulation-first lightweighting** using four generic structural techniques that transfer directly into `TK1`'s and `dog1`'s printed assemblies.

### Reported Quantitative Gains — With Mandatory Sim-Only Warning

| Metric | Before | After | Delta | Verification Status |
|---|---|---|---|---|
| **Total Mass** | `4.74 kg` | `4.37 kg` | **`-0.37 kg` (`-7.8%`)** | **Simulation only** |
| **Hover Time** | `193 s` | `217 s` | **`+24 s` (`+12.4%`)** | **Simulation only** |
| **Thrust-to-Weight (T/W)** | `2.06` | `2.31` | **`+0.25` (`+12.1%`)** | **Simulation only** |

> **HONESTY BOUNDARY:** Every K12 figure above comes from **simulation only**—**real-world thrust is still unmeasured**. Treat these deltas as directional design proof of how nonlinearly mass cuts compound into actuator/endurance margin (`-7.8%` mass → `+12.4%` endurance and `+12.1%` T/W), **never** as guaranteed real-world hardware performance. On `TK1` and `dog1`, every lightened print must still be weighed on a physical scale (`TK1` `tools/mass_table.csv`; `dog1` `D48`) and load-checked.

### The Four Transferable Mechanisms

1. **Hollow ribbed shells instead of solid parts:** Bending stiffness scales with the cube of outer wall distance from the neutral axis (`I ∝ h³`). Replacing thick solid sections with thin outer skins bridged by internal shear ribs preserves stiffness while shedding core plastic mass.
2. **Lighter frame plastic in non-critical zones:** Use high-cost, stiffer carbon-filled filaments (`PA6-CF`, `PET-CF`) strictly where bearing bores, capstan drums, or thermal loads demand them; drop to standard `PETG` or `PLA` on unloaded brackets and covers.
3. **Foamed covers:** Use foaming filaments (e.g., LW-PLA / foaming TPU) or minimal-wall cosmetic shells for shrouds, battery covers, and impact bumpers that carry zero structural joint load.
4. **Selective unpowered DOFs:** On K12, leaving half the wheels unpowered cut actuator + controller mass immediately without sacrificing the mission envelope. On terrestrial robots, every omitted motor eliminates not only the actuator mass, but also its driver board, wiring harness, structural mount, and battery capacity overhead.

### Actionable FDM Lightweighting Checklist for `TK1` & `dog1`

Why this matters right now: `TK1` sits at **`21.8 kg` CAD against a `21.88 kg` cap** (and `hip_roll` cyclic torque with `0.5 kg` in hand is `13.28 Nm` vs `RS03`'s `13.00 Nm` standstill rating), while `dog1` sits at **`7.53 kg`** with `8.7–9.4 Nm` capstan limits. Shaving `5–8%` off printed/secondary mass directly restores torque and thermal headroom.

| # | Check / Transfer Rule | `TK1` Application | `dog1` Application | Safety / Anti-Failure Guardrail |
|---|---|---|---|---|
| **1** | **Distal-first mass audit** (cut mass farthest from the base first) | Target `head` (`0.23 kg` cap), forearm covers, `SO-101` gripper brackets (`0.29 kg` cap), and shin guards before torso plates | Target lower 5-bar leg links, foot tips, and knee spacers first (directly cuts leg swing inertia at `2 Hz` trot) | Never thin out `TK1` aluminum actuator bolt interfaces or `dog1` `PET-CF` capstan load paths |
| **2** | **Hollow ribbed shells (walls > infill)** | Replace solid printed spacers/adapters with perimeter-driven shells (`3–4` walls) + directional shear ribs aligned to bending loads | Core non-structural torso rails and leg fairing shells while keeping `100%` solid bosses around bearing seats and screw holes | Remember `glove1` audit failure (`GLOVE1-CAD-1`): unfilleted `2.5 × 3.5 mm` necks hit `188–476 MPa` (4–10× PETG strength); always fillet rib roots (`>= 2 mm`) and check peak stress |
| **3** | **Strict material zoning** | Aluminum `6061`/`5052` at all RobStride housings (thermal sink + stiffness); **`PA6-CF`** for stiff structural adapters/spacers; **`PETG`** for mounts (`T07` IMU carrier); **foamed/lightweight** cosmetic torso/head shrouds | **`PET-CF`** strictly for high-stress capstan drives & 5-bar linkages; **`PETG`** for main body chassis; **foamed/lightweight** top cover and sensor bezel | Keep `PA6-CF` / `PET-CF` dried before printing (Bambu `AMS HT` in `#6702`) and verify fastener thread pull-out (`SO-101` self-tapping rule: wall count governs stiffness) |
| **4** | **Selective unpowered DOFs & passive compliance** | Already applied well: `stand` lower module (`0` lower actuators), optional `wheels` module uses `2` driven `RS00` + **`2` passive ball casters** instead of 4-wheel drive, `5`-DOF arms instead of 7-DOF for v1 | Already applied well: coaxial 5-bar keeps all `12` motors proximal at the hip/body; passive compliant feet instead of actuated ankles | Confirm omitted DOF does not break workspace reach (`TK1` `0.5–0.6 m` table grasp check) or gait clearance (`dog1` `> 150 mm`) |
| **5** | **Weigh-and-retrain verification loop** | Log every real printed/machined part into `tools/mass_table.csv`; rerun `tools.torque_check` and `tools.walk_eval` if any group drifts `> 50 g` | Weigh incoming hardware and prints (`D48`); update `cad/parameters.py` & `sim/model.py` inertia before trusting `0.4 m/s` trot checks | Zero simulated mass savings count until verified on a physical gram scale |

---

## 5. Inspiration Shelf Catalog

Reference projects tracked for mechanical tricks, cost-efficiency proofs, licensing models, and rapid prototyping tools. None of these are active builds in the committed queue.

| Project / Creator | Core Specs & Standout Idea | License / Access / Status | Strategic Lesson for Our Portfolio |
|---|---|---|---|
| **BenchTwin** | Free browser simulator; `9,500+` real parts; runs real Arduino code + wiring checks; walk-tested an `18× MG996R` (`160 × 240 mm`) hexapod | Free browser tool (**no Feetech bus servo models**) | Arduino/ESP32 pre-flight gate for `Hexapods` & `Rocky`—see [Sim-First Playbook](./SIM_FIRST_PLAYBOOK.md#4-benchtwin-pre-flight-guide) |
| **reBot-DevArm** (Seeed) | `100%` open-source arm with full CAD, BOM, Python SDK, and **LeRobot** support | **Commercial-friendly license** (explicitly allows building and selling it) | Reference licensing & distribution blueprint if Total Kinematics ever packages kits or commercializes `hand1`/`TK1` modules |
| **`@1nska` Hiring Projects** | Three ultra-lean builds: **`~$35`** reactive rover, **`~$60`** IK robot arm, **`~$90`** 12-servo quadruped walker | Public inspiration / portfolio reference | Proves high-signal robotics engineering does not require a `$10k` BOM; benchmark for weekend prototypes and crisp portfolio demos |
| **Open Duck Mini** | **`42 cm`** walking droid trained in simulation; runs inference on a **`$15` Raspberry Pi Zero 2 W** | Open-source sim-to-real biped reference | Proves sim-trained bipedal policies run comfortably on ultra-cheap edge compute—reinforces `TK1`'s lean `50 Hz` CPU policy and `Stringman`'s Pi Zero 2 W edge architecture |
| **Aero Hand Open** | Open-source robotic hand mounted on a **lattice-shell printed arm** | Open-source mechanical reference | Direct structural lightweighting study (lattice/shell forearm) for `hand1`'s `247 mm` forearm shell and future `TK1` limb shrouds |
| **Mercury** (`Mercurius`) | Transforming **rover-quadcopter** whose **prop guards double as wheels** | **Repo is archived** — revival project only, not maintained | Textbook multi-function part consolidation (one printed guard serving two mechanical roles); study the CAD trick, do not adopt as an active build |
| **Animatronic Pigeon** (`@kominekmotionpictures`) | Servo-and-linkage puppet head driven live from an RC transmitter | Inspiration / craft reference | Same micro-servo + linkage craft as `SO-101` / `AmazingHand`, applied to expressive organic motion—transfers to `Rocky` and `TK1`'s head/neck expressiveness |
| **Blueprint.io** | Plain-language prompt or sketch → generates parts list, mechanical design, and build instructions | **Gated behind a comment — offered, not yet posted** | Potential rapid-concept generator for jigs/fixtures once unlocked; treat generated BOMs/mechanics skeptically until verified in CAD clash & load checks |
