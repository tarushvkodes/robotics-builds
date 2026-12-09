# Total Kinematics Portfolio, Reuse Bridges & Procurement Ledger

> **Hardware Reality Check (Dec 8, 2026):** **Zero physical hardware has been built or purchased yet** across both the committed open-source builds (`SO-101`, `AmazingHand`, `Stringman`) and the custom Total Kinematics designs (`TK1`, `hand1`, `glove1`, `dog1`). Every custom robot is design-complete or in design and verified in CAD/simulation/software tests only; nothing is bought unless explicitly marked otherwise.

**Related dossiers:** [Simulation-First Engineering Playbook](./SIM_FIRST_PLAYBOOK.md) · [Architectures & Lightweighting](./ARCHITECTURES_AND_LIGHTWEIGHTING.md) · [Repository Overview](../README.md)

---

## 1. Strategic Architecture: Why Open-Source Kits Sit Ahead of Custom Designs

The portfolio is sequenced deliberately so **open-source builds de-risk every custom Total Kinematics design** before major capital is spent:

1. **Arms first (`SO-101`):** Establishes printer calibration (`STL/Gauges/` `24.700 mm` pockets), Feetech `7.4 V` serial-bus servo mastery (`STS3215`), Hugging Face `LeRobot` teleop + ACT policy training, and produces the exact grippers `TK1` uses as hands.
2. **Dexterous hand contrast (`AmazingHand` → `hand1` / `glove1`):** Mounts directly onto `SO-101`'s wrist, reuses `SO-101`'s driver board and `5 V` PSU, and teaches the in-palm bus-servo linkage pattern (`SCS0009`) before building `hand1`'s remote forearm tendon drive (`PETG` + `95A TPU`).
3. **Room-scale MCP hardware proof (`Stringman` → `TK1`):** Proves `LeRobot` + **`MCP` server** agent control on real suspended hardware (`20+` homes deployed) using the exact agent-to-hardware paradigm `TK1` and `KineBench` use.
4. **Simulation ahead of actuation (`MuJoCo` / `Steel 0.3.0` → `dog1` & `TK1`):** Gets `dog1` walking and stress-tests `TK1` on Apple Silicon months before un-holding the `$729.60` MAD motor order or ordering `TK1` leg actuators.

```mermaid
flowchart LR
    subgraph OS["Committed Open-Source Builds (Build First)"]
        SO101["SO-101 Pair ($348.18 US retail / $229.88 Alibaba, 12x STS3215)"]
        SM["Stringman Arpeggio ($631.05 BOM, $55 PCBs+Wires)"]
        AH["AmazingHand ($171.82 DIY / $99 Seeed, 8x SCS0009)"]
    end

    subgraph NEXT["Next-Tier Open-Source Builds (Phase 2)"]
        XLE["XLeRobot Phase 2 ($541.05 repo BOM / $413.55 laptop-on-shelf; +$430 Alibaba target)"]
    end

    subgraph EN["Force Multipliers & Sim"]
        WEBCAM["Aykhan Shahbazov Webcam Hand-Landmark Teleop"]
        SIM["MuJoCo 114-Model Lib + Steel 0.3.0 (Apple Silicon)"]
        FAB["Bambu H2D (#6702) + PCBWay Future Innovators"]
    end

    subgraph TK["Total Kinematics Custom Designs (Zero Hardware Built Yet)"]
        TK1["TK1 Humanoid (1.12 m, 21.8 kg, MCP)"]
        H1["hand1 Tendon Hand (18-DOF, PETG + 95A TPU)"]
        G1["glove1 Exoskeleton (13-DOF, Print/Wear Hold)"]
        D1["dog1 Quadruped (12-DOF, PET-CF Capstans)"]
    end

    SO101 -->|"Grippers + STS3215 stack"| TK1
    SO101 -->|"SO-ARM wrist + 5V PSU/board"| AH
    SO101 -->|"Mounts directly onto cart"| XLE
    AH -->|"In-palm linkage contrast"| H1
    SM -->|"Live MCP + LeRobot reference"| TK1
    SM -->|"FOC + MuJoCo + 28 N brake lessons"| D1
    WEBCAM -->|"No-glove / no-leader first demo"| H1
    G1 -.->|"Joint-by-joint teleop bridge (blocked on CAD holds)"| H1
    SIM -->|"Pre-hardware walking & RL"| D1
    SIM -->|"Whole-body & contact sim"| TK1
    FAB -->|"FDM factory + 50% CNC/sheet"| TK1
    FAB -->|"PETG + TPU 95A HF prints"| H1
    FAB -->|"PETG + PET-CF prints"| D1
```

---

## 2. Total Kinematics Custom Designs — Ground-Truth Snapshot

| Design | Core Architecture & Materials | Key Verified Numbers (CAD / Sim Only) | Control & Software Stack | Current Status & Honest Open Gaps (Dec 8, 2026) |
|---|---|---|---|---|
| **TK1** (Humanoid) | `1.12 m` modular humanoid (`stand` / `wheels` / `legs` bolt at a 4-screw waist). Hybrid aluminum plate yokes (`6061` machined / `5052` bent) + FDM/MJF (`PA6-CF` structural adapters/spacers, `PETG` mounts, `MJF PA12` head, `SO-101` grippers as hands) | `1.12 m` (`1.04 m` without iPhone 16 Pro); `21.8 kg` CAD on legs (`21.88 kg` cap; `9.7 kg` top half); `22` RobStride actuators (`RS03`/`RS06`/`RS02`/`RS00`/`EL05`) + `4× STS3215`; `$9,535` parts (`~$13,076` with duty/tax/`15%` contingency) | `Intel N100` (`Ubuntu 24.04`, `5` SocketCAN buses), `250 Hz` loop + `50 Hz` MuJoCo PPO walking policy, **`MCP` server**, `KineBench` (`6` tasks), RealSense `D435i` + stereo pair + optional iPhone 16 Pro face/ARKit | **Design complete & verified in sim; zero hardware built.** Order 1 (`bench kit` + stand) is next; sim models foot contact only (workshop hoist mandatory); `hip_roll` cyclic `13.28 Nm` vs `13.00 Nm` `RS03` standstill with `0.5 kg` carried |
| **hand1** (Tendon Hand) | `18`-DOF FDM-printed tendon-driven hand + forearm (`PETG` structure, `95A TPU` grip pads; `15× MG90S` + `3× MG996R` driving antagonistic stainless tendons) | `18` DOF (`12` fingers, `3` thumb, `2` wrist, `1` forearm roll); `54` STL files (`70` prints); `$529.48` BOM (`$208.17` estimated lines) vs `$600` ceiling; `247 mm` forearm shell | `Raspberry Pi Pico` (RP2040) + `2× PCA9685` over USB serial; Python control app + simulated hand + **Aykhan Shahbazov webcam hand-landmark teleop** (MediaPipe world landmarks, Dec 6) | **Design complete & verified in CAD/host sim; zero hardware built.** No position/current sensors yet; wrist tendon crimp pull-test (`295 N`), servo rotation signs, and `0.02 mm` nominal wrist-bay clearances untested on hardware |
| **glove1** (Teleop / Haptic Glove) | `13`-DOF wearable hand exoskeleton (`13× DYNAMIXEL XL330-M077-T`, `OpenRB-150`, inspired by UCLA RoMeLa TriMI). Three modes: record demos, teleop `hand1`, run learned policies | `13` DOF (`9` finger deck + `4` thumb); `~500 g` on back of hand (`~630 g` with tracker/camera); `0.07 Nm` (`155 mA`) torque cap, `120 ms` link-loss release; `$668.78` BOM vs `$800` ceiling | `OpenRB-150` direct Protocol 2.0 (`dxl2.h`) + host-tested `controller.cpp`; Python `app/` (`sim`, `recorder`, `teleop` bridge to `hand1`) | **Design complete in software/sim; zero hardware built; PRINT & POWERED-WEAR HOLD (Audit Dec 7)** pending 4 CAD blockers (`GLOVE1-CAD-1` `188–476 MPa` carriage/link stress, `GLOVE1-CAD-4` `0.00 mm` rack clearance, `GLOVE1-CAD-5` `11/13` pockets missing XL330 cable cutouts, `GLOVE1-CAD-10` stand-in hand). Force feedback inactive with real `hand1` (no `hand1` sensors) |
| **dog1** (Quadruped) | `12`-DOF (`3` per leg) coaxial 5-bar quadruped. **`PETG` body** + **`PET-CF` high-stress capstan drives & linkages** (`9.6:1` `1 mm` Dyneema rope) | `7.53 kg` model mass; `300 mm` standing height; `9.4 Nm` peak (`20.6 A`) / `8.7 Nm` (`Kt`); `2 Hz` sim trot at `0.43 m/s`; `$2,370.53` BOM (owned Pi 4) / `$2,425.53` replacement vs `$2,200` budget | `Teensy 4.1` (CAN/gait/IMU/safety) + `Raspberry Pi 4` camera/WebSocket bridge + browser app; **MuJoCo** sim (`sim/dog1_sim.py`) → evaluating **Steel 0.3.0** | **Design complete in CAD/sim; zero hardware built.** Motors (`$729.60` MAD) **ON HOLD Dec 7**; open hardware gaps: MAD `5 mm` shaft length (`D36`), XDrive mount clashes (`10/12` boards), no homing/stored cal, no wireless hardware e-stop, foot contacts unused in gait |

---

## 3. Exact Hardware & Software Reuse Bridges

Every committed open-source build contributes concrete, reusable hardware parts, protocols, or validation loops directly into Total Kinematics:

| Bridge | Source (Committed Open-Source / Enabler) | Target (Total Kinematics) | Exact Technical Transfer | Value & Risk Reduction |
|---|---|---|---|---|
| **B1 — Grippers & Bus Servos** | **`SO-101`** (`12×` Feetech `STS3215` `7.4 V`: `7× C001` `1/345`, `2× C044` `1/191`, `3× C046` `1/147`; Waveshare bus boards) | **`TK1`** (hands + neck) & **`XLeRobot`** (`$541.05` repo BOM / `$413.55` laptop-on-shelf vs `+$430` upstream Alibaba target) | `SO-101` two-finger grippers literally serve as **`TK1`'s hands** (`FIXED_JAW_FACE` tested against vendor SO-101 model in `tests/test_grasp.py`). `TK1` also uses `4× STS3215` (`neck_pan`, `neck_tilt`, `left_gripper`, `right_gripper`). | Eliminates custom gripper design; validates Feetech ID setup, `7.4 V` variant sourcing (never `12 V C047`), and zero-clearance `24.700 mm` printer gauge calibration before printing `TK1` parts |
| **B2 — Dexterous Hand Progression** | **`AmazingHand`** (`8× SCS0009` in-palm parallel linkage, `~400 g`, mounts on `SO-101` wrist, sequentially reuses `SO-101` Waveshare board & `5 V` PSU) | **`hand1`** & **`TK1`** | Teaches multi-finger manipulation, flexible TPE/TPU finger shells, and bus-servo hand kinematics (`rustypot` SCS vs `LeRobot` STS protocol integration). Contrasts in-palm linkage (`AmazingHand`) against remote tendon compliance (`hand1`). | Gives `SO-101` real multi-finger manipulation at `$99` (Seeed kit) or `$171.82` whole-spool (`$133.49` parts basis) DIY while validating soft fingertip geometry before committing to `hand1`'s `70`-print tendon build |
| **B3 — Live MCP Agent Hardware Reference** | **`Stringman`** (Arpeggio rev; `4× DM-H6215` FOC hub motors; `2.2 kg` floor / `1.9 kg` avg lift; `28 N` tension brake; `20+` homes deployed; **`LeRobot` + `MCP` server**) | **`TK1`** (`mcp_server/` + `KineBench`) & **`dog1`** | `Stringman` exposes physical room-scale motion directly to AI agents via **`MCP`**—the identical architecture `TK1` uses for frontier-model embodiment. Also transfers brushless FOC commissioning, AprilTag/Kalman pose fusion, and hard tension safety cutoffs (`28 N`). | De-risks real-world LLM-over-MCP tool latency, camera-feedback loops, and safety reflexes on a `$631.05` ceiling rig before risking a `$9.5k+` humanoid |
| **B4 — Camera-Only Hand Teleop** | **Aykhan Shahbazov Webcam Hand-Landmark Tracking** (Dec 6 reel: webcam → near-real-time 3D-printed servo hand teleop) | **`hand1`** (unblocking `glove1` dependency) | Standard webcam + MediaPipe hand-landmark tracking drives `hand1`'s `15` hand joints directly (`app/main.py --camera 0`) with **zero glove** and **zero leader arm**. | Completely decouples `hand1`'s first physical demonstration from both `SO-101` completion and `glove1`'s four Dec 7 CAD redesign holds |
| **B5 — Apple Silicon Sim-First Locomotion** | **`MuJoCo`** (`@how.robots.think` 114-model library, gated `"ROBOTS"`) + **`Steel 0.3.0`** (Skild AI native Apple Silicon) | **`dog1`** & **`TK1`** | Trains and stress-tests closed-loop walking policies (`dog1`) and whole-body/contact manipulation (`TK1`) locally on a MacBook before buying motors. See [Sim-First Playbook](./SIM_FIRST_PLAYBOOK.md). | Prevents premature `$729.60` `dog1` motor spend and validates `TK1` contact policies before hardware exists |
| **B6 — Expressive Face & Local Voice** | **`Rocky` desk robot** (`@casey.aicreates` `$2.25/mo` ESP32 face/voice) & **`Rocky` hexapod** (`@_deadpohl_` local `Whisper` + `Gemma` + `XTTS` on `RTX 3060 12 GB`) | **`TK1`** (`ios/TK1Face` iPhone 16 Pro head) & **`SO-101`** | Separates social expressiveness (animated screen face + local voice loop) from actuator cost. | Adds zero-subscription voice/personality to `TK1` or `SO-101` without consuming actuator mass or budget |

---

## 4. Sponsorship & Procurement Ledger (Dec 5–7, 2026 — Honest State)

### Active Sponsorships & Educational Discounts (Total Kinematics)

| Vendor / Program | Target Build(s) | Exact Offer / Request & Numbers | Status (Dec 8, 2026) | Hard Deadline / Rule | Next Concrete Action |
|---|---|---|---|---|---|
| **Bambu Lab — Let's Make It Fund** (`Submission #6702`) | `TK1`, `hand1`, `dog1` (shared FDM factory) | **H2D AMS Combo** (`$1,749`) + **AMS HT** + **12 spools** (`PA6-CF`, `PETG Basic`, `TPU 95A HF`, `PLA Basic`) | **SUBMITTED Dec 5, 2026** — awaiting reply | **2-week silence rule (`~Dec 19, 2026`)**: no reply within two weeks means assume they cannot proceed | Hold printer purchase until `~Dec 19`; if silent after Dec 19, activate alternative printing route for `SO-101` / `Stringman` / `hand1` |
| **PCBWay — Future Innovators Program** | `TK1` (machined `6061` brackets & laser-cut/bent `6061`/`5052` sheet) | **50% off** CNC quote (**`$618`**) and sheet-metal quote (**`$730`**), **up to `$200` in account credit** *(note: `$200` credit cap binds well below `50%` of `$1,348 = $674`—verify exact order split/credit cap rules before uploading)* | **REPLIED Dec 7, 2026** — **UNCLAIMED** | No stated hard expiry yet; claim once ready to lock formal quotes | Export verified `TK1` `STEP`/`DXF` files (`cad.export --files` after `C3` actuator depth checks) + upload formal quotes + submit **student proof** |
| **MAD Components** | `dog1` (`12` leg motors) | **`$76 × 12`** (`$912` list) with **20% university discount** = **`$729.60` shipped to Purdue**; **~13 in stock** against `12` needed | **Sponsorship DECLINED**; **Order ON HOLD** (per owner word Dec 7, 2026) | Tight stock (`~13` left vs `12` needed); **no money spent** | Keep on hold until `dog1` sim-to-real checks pass, XDrive mounting clash (`D36`, `10/12` boards) is solved, and `5 mm` longer-shaft plan is tested (2 sample motors first per `D36`) |
| **ODrive** | `dog1` (motor drives, when specced) | **10% educational discount** code (saved) | **OFFERED / SAVED** — **no purchases** | **Expires March 7, 2027** (confirmed **reactivatable**) | Hold until `dog1` drive architecture (ODrive vs MKS XDrive Mini + mechanical clearance) is locked |

### Committed Open-Source Builds — Procurement Snapshot (`$0` Spent to Date)

| Build | Decided Sourcing Route | Verified Cost Breakdown | Status & Key Logistics Constraint | Critical Sourcing Traps |
|---|---|---|---|---|
| **1. SO-101** (leader + follower) | **Self-source** (decided Nov 25 vs `$259` WowRobo kit—payoff is knowing every part) | Official BOM `$229.88` · US retail official parts `$303.18` · **All-in `$348.18`** (incl. `$15` PLA+ + `$30` USB camera) | **Planned; nothing ordered.** Open shipping decision: **Owen Hall before Dec 17** vs **home in VA** for winter break | Must confirm exact `7.4 V` gear variants: `7× C001` (`1/345`), `2× C044` (`1/191`), `3× C046` (`1/147`). **Never buy `12 V C047`**. Seeed verified for `C044`/`C046` at `$20` ea (`SKU 101090141` / `101090142`); Amazon listings unverified |
| **2. Stringman** (build #2, Arpeggio room robot) | **PCBs-and-wires route (DECIDED Dec 7):** buy Neufangled's **`$55` custom PCBs & twisted power-line wires set** (in stock) + self-source everything else | **`$631.05` repo BOM** (`$634.05` upstream Neufangled benchmark; `4× DM-H6215` `$244` via BOM Foxtech `$61` link vs `~$91` singly; cameras `$97`; Pis `$65`; gripper `STS3215-C001` `$40` unified Seeed / `$43` AliExpress; `24 V 5 A` PSUs `$39.40`; microSD `$32.40`; custom PCBs+wires `$55`) vs `$965` assembled / `$655` out-of-stock DIY kit | **Route decided Dec 7; nothing ordered.** Build window: **home in VA, Dec 17 – Jan 11** (cannot install in Owen Hall—screws into wall studs & move-out is Dec 20) | **AliExpress long-lead lines** (PSUs, `VL53L1` rangefinder, slip ring, hardware) and Foxtech motors must order first for winter break (gripper `STS3215-C001` via Seeed 10 d); build to **Arpeggio spec** (no `BNO085` IMU—that was pilot rev only) |
| **3. AmazingHand** (build #3, after SO-101 & Stringman) | **Decision open:** DIY self-source vs Seeed right-hand kit | **DIY single whole-spool: `$171.82`** (`$133.49` parts basis; sequentially reusing SO-101 driver + `5 V` PSU; `$72` for `8× SCS0009` @ `$9` Seeed) · Pair whole-spool: **`$286.76`** (`$297.36` with optional 3rd `WS-25514` board; `$317.36` full simultaneous baseline with 2× `5 V/5 A` PSUs — 1 per hand — or `$307.36` 1-PSU bench-verified `< 4 A` downgrade) · **Seeed right-hand kit: `$99`** (undercuts single DIY!) | **BOM priced Dec 5; nothing bought.** Sequenced behind `SO-101` and `Stringman` | Single-axis `SCS0009 C001` only (avoid dual-axis `C013`); `6 V`-class (`5 V` rated—**never `12 V`**); RS Online out of stock on igus bushings (use igus direct / AliExpress); separate IDs for pairs |

---

## 5. Chronological Execution Gates (Dec 8, 2026 – Mar 7, 2027)

| Window / Date | Gate / Decision | Concrete Actions |
|---|---|---|
| **Dec 8–12, 2026** (Immediate, `$0` software/logistics) | Lock winter-break shipping & run sim gates | (1) Decide VA home address for `SO-101` & `Stringman` orders (Owen Hall move-out is **Dec 20**); if building `Stringman` over winter break, order `$55` Neufangled PCBs-and-wires + long-lead AliExpress items + `$61` Foxtech `DM-H6215` motors first. (2) Run `dog1` MuJoCo realism sweeps & evaluate `Steel 0.3.0` on MacBook. (3) Decide whether to post `"ROBOTS"` / `"COCO"` comments to unlock gated links. |
| **Dec 17, 2026** | Winter break build window opens (Virginia) | Begin `SO-101` build (`STL/Gauges/` `24.700 mm` calibration print first → 2-day print → ID assignment → `LeRobot` teleop → 1 narrow ACT policy) and/or `Stringman` VA room installation (rectangular room, studs in 4 corners, outlets near 2 opposite corners, non-guest Wi-Fi). |
| **~Dec 19, 2026** | **Bambu Lab `#6702` 2-week cutoff** | If approved: plan H2D + AMS HT + 12-spool setup for `TK1` (`PA6-CF`/`PETG`), `hand1` (`PETG`/`TPU 95A HF`), and `dog1` (`PETG`/`PET-CF`). If no reply: treat as declined and use fallback print access. |
| **Dec 20, 2026** | Owen Hall move-out | Ensure zero pending hardware shipments route to Owen Hall after Dec 17. |
| **Dec 17 – Jan 11, 2027** | Winter break hardware milestone | Complete `SO-101` teleop + ACT demo (unlocking `AmazingHand` & `XLeRobot` paths) and `Stringman` Arpeggio room demo (live `MCP` hardware validation ahead of `TK1`). |
| **Post-Jan 11, 2027** | Custom Total Kinematics pre-purchase gates | (1) Claim **PCBWay Future Innovators** credit (`50%` off `$618` CNC / `$730` sheet metal, up to `$200` credit) with formal `TK1` STEP/DXF + student proof only when `TK1` Order 1 (`C1–C4`) is ready. (2) Resolve `dog1` `D36` shaft/XDrive clashes before revisiting MAD `$729.60` motor order. (3) Fix `glove1`'s 4 Dec 7 CAD blockers before any print; demo `hand1` first via Aykhan Shahbazov webcam tracking. |
| **Mar 7, 2027** | **ODrive 10% edu code expiry** | Use if `dog1` drives are specced on ODrive, or request code reactivation when ready. |
