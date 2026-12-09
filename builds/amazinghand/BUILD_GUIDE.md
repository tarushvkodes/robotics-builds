# AmazingHand Build & SO-101 Integration Guide

> **Pre-Build Honesty Notice:** As of Dec 8, 2026, **no AmazingHand hardware has been ordered or physically assembled yet.** This guide pairs Pollen Robotics' published AmazingHand CAD/BOM documentation with our pre-flight simulation & safety bridge ([`tools/so101_hand_bridge.py`](tools/so101_hand_bridge.py)). Every software check, kinematics transform, and SCS packet encoder has been verified in simulation; physical calibration offsets and horn zeroing must be confirmed on the real bench once parts arrive after the SO-101 arms are built.

---

## 1. Mechanical Architecture

Pollen Robotics' **AmazingHand** is an open-source **8-DOF, 4-finger dexterous hand (~400 g)** designed around an **in-palm parallel linkage**:

- **Zero actuators in the fingers:** All eight Feetech `SCS0009` micro serial-bus servos sit inside the palm (`2` servos per finger across `index`, `middle`, `ring`, and `thumb`).
- **2-DOF differential finger drive:** Each finger is driven by two mirrored M2 threaded pushrods fitted with M2 L19 ball-joint rod ends (`16` ends per hand = `8` pushrods).
  - Rotating the two palm servos in **opposite mirrored directions** (`+θ, -θ`) pushes/pulls both rods together, producing **flexion / extension**.
  - Rotating both servos in the **same sense** (`+φ, +φ`) pushes one rod while pulling the other, producing **abduction / adduction** (lateral finger splay).
- **SO-101 wrist mounting:** The stock AmazingHand wrist targets Pollen's Reachy 2 arm. For SO-101, print the **community SO-ARM wrist interface** from the upstream `pollen-robotics/AmazingHand` repository and bolt it to the SO-101 follower wrist flange in place of the standard 1-DOF parallel jaw gripper.

---

## 2. 3D Printing Guide (~37 Prints Per Hand)

### 2.1 Part Breakdown & Left/Right Symmetry

A single hand requires roughly **37 printed parts**:
- **Rigid structure (~180 g PLA+):** 4× finger frames, 4× proximal segments, 4× distal segments, 4× gimbals, linkage rockers/links, spacers, palm base/cover plate, and the community **SO-ARM wrist interface**.
- **Compliant finger shells (~70 g TPE):** Flexible outer sleeves over the finger segments for high-friction, gentle object contact.
- **Left vs. Right mirroring rule:** **All 4 finger sub-assemblies are identical between left and right hands — ONLY the palm parts mirror!** Print two identical sets of finger parts when building a pair, and mirror only the palm plates/shells in the slicer.

### 2.2 Recommended Slicer Profiles

| Parameter | Rigid Structure (PLA+) | Soft Finger Shells (TPE) |
| --- | --- | --- |
| **Material** | PLA+ (eSUN / Bambu; ~180 g/hand) | **Filaflex 82A** or **eSUN TPE 83A** (~70 g/hand) |
| **Nozzle / Layer Height** | 0.4 mm nozzle, 0.20 mm layers | 0.4 mm nozzle, 0.20 mm layers |
| **Walls / Infill** | 3–4 perimeters, 20% gyroid infill | 2–3 perimeters, 15% gyroid (keeps shells compliant) |
| **Extruder / Speed** | Standard direct-drive or Bowden | **Direct-drive strongly recommended**, slow (`20–30 mm/s`), low/zero retraction |
| **Moisture Prep** | Dry if stringing | **Dry TPE spool before printing** (45–50 °C for 4–6 h) to avoid jams |

### 2.3 Pre-Batch Tolerance Test (Do Not Skip)

Before running all ~37 parts, print **one finger frame** and **one palm servo pocket test cut**:
1. Confirm an `igus iglidur GFM-0608-04` bushing (`8 mm` OD) presses smoothly into the finger frame without cracking the boss.
2. Confirm a `D2×10 mm` / `D2×16 mm` stainless dowel pin slides cleanly through the pivot bores with minimal play (use a 2.0 mm drill bit by hand to clean elephant's foot if tight).
3. Confirm a single-axis `SCS0009-C001` servo seats flush inside its palm pocket without forcing the casing.

---

## 3. Pre-Assembly Electrical & Servo Bench Checklist

> **HARD SAFETY GATES — VERIFY BEFORE APPLYING POWER**

1. **Confirm `C001` single-axis servos (Trap #1):** Inspect all 8 servos out of the box. Reject any dual-axis `C013` unit immediately — dual-axis rear splines interfere with the AmazingHand palm housing.
2. **Confirm `5.0 V` rail with a multimeter (Trap #2):** Set up the carry-over SO-101 Waveshare Serial Bus Servo Driver Board and 5 V DC power supply. Measure voltage across the servo power bus pins **before plugging in a single SCS0009**. Acceptable window: **`4.0–7.4 V`** (target **`5.0 V`**). **NEVER connect a 12 V supply** — `12 V` destroys SCS0009 servos instantly.
3. **Assign non-colliding IDs ONE SERVO AT A TIME (Trap #3):** Every new SCS0009 ships as ID `1`. Plug in **only one servo**, assign its ID, label it with tape, unplug it, and repeat:

| Finger | Right Hand SCS IDs (`servo_a`, `servo_b`) | Left Hand SCS IDs (`servo_a`, `servo_b`) |
| --- | :---: | :---: |
| `index` | `(1, 2)` | `(9, 10)` |
| `middle` | `(3, 4)` | `(11, 12)` |
| `ring` | `(5, 6)` | `(13, 14)` |
| `thumb` | `(7, 8)` | `(15, 16)` |

4. **Pre-center every servo to neutral (`512` ticks / `0.0°`):** Command each servo to center (`512` out of `0..1023`, 10-bit SCS0009 scale) before mounting servo horns and pushrods so mechanical travel stays symmetric (`±105°` safe travel inside the `300°` physical arc).

---

## 4. Mechanical Assembly Sequence

1. **Press bushings:** Press `8×` `igus iglidur GFM-0608-04` flanged bushings into the finger frame pivot seats (2 per finger).
2. **Build the 4 finger sub-assemblies:**
   - Pin each distal segment, link, and gimbal using `D2×10 mm` stainless dowel pins (`8` total per hand).
   - Pin each distal sub-assembly into its proximal segment using `D2×16 mm` stainless dowel pins (`8` total per hand).
   - Confirm each finger flexes and abducts freely by hand with zero binding.
3. **Build the 8 parallel pushrods:**
   - Cut the M2 stainless threaded rod to the linkage lengths specified in the upstream AmazingHand assembly manual.
   - Thread `2×` M2 L19 ball-joint rod ends onto each cut rod (`16` ends used per hand; retain `4` spares from the `2× 10-packs`). Match paired left/right pushrod center-to-center lengths with calipers before mounting.
4. **Populate and wire the palm:**
   - Mount the 8 pre-ID'd, pre-centered `SCS0009-C001` servos into their labeled palm slots.
   - Daisy-chain the 3-pin Feetech bus cables cleanly inside the palm cavity, leaving one lead exiting through the SO-ARM wrist channel.
5. **Attach pushrods & verify range of motion:**
   - With servo torque disabled, snap ball-joint ends onto the servo horns and finger gimbals.
   - Manually sweep each finger lightly, then enable low-speed bench jogging to confirm neutral pose (`open`) and safe end-stops before enabling full speed.
6. **Install flexible TPE shells:** Slip the Filaflex 82A / eSUN TPE 83A soft shells over the rigid finger segments.
7. **Mount onto SO-101 wrist:** Bolt the printed community SO-ARM wrist interface to the palm base and attach it to the SO-101 follower wrist flange with the M2.5/M3 fasteners.

---

## 5. Honest Software Architecture: `rustypot` (SCS) vs. LeRobot (STS)

This is the single biggest integration detail to understand before wiring everything together:

| Property | SO-101 Arm (`STS3215`) | AmazingHand (`SCS0009`) |
| --- | --- | --- |
| **Upstream Software Stack** | Hugging Face **LeRobot** | Pollen Robotics Python demo (**`rustypot`**) |
| **Feetech Bus Protocol** | **STS** (little-endian 16-bit registers) | **SCS** (big-endian 16-bit registers) |
| **Position Resolution** | 12-bit (`0..4095` over `360°`) | 10-bit (`0..1023` over `300°`) |
| **Operating Rail** | `7.4 V` (or `5 V` on Waveshare board) | `4.0–7.4 V`, rated **`5.0 V`** (NEVER `12 V`) |
| **Factory Default ID** | `1` (every new servo ships as ID `1`; assign 1-at-a-time) | `1` (every new servo ships as ID `1`; assign 1-at-a-time) |
| **Assigned Bus IDs** | `1..6` | `1..8` (right), `9..16` (left) |

### Why They Are Not Plug-and-Play on One Bus

Because **LeRobot speaks STS (little-endian)** and **AmazingHand's `rustypot` stack speaks SCS (big-endian)** — and because assigned IDs `1..6` collide between the SO-101 arm and a right-hand AmazingHand (and factory-fresh servos all ship as ID `1`) — running arm + hand simultaneously on a single shared UART bus is **a deliberate software integration step, not plug-and-play**:

- **Option A — `$0` Carry-Over Development Mode:** Use one SO-101 Waveshare driver board + 5 V PSU and swap the USB cable between arm tests (LeRobot) and hand tests (`rustypot` / bridge). Zero extra spend while bringing up the hand.
- **Option B — Simultaneous Dual-Bus Mode (Recommended for Teleop / ACT; `+$20.60` for 1 hand, `+$30.60` baseline for a pair):** Because both SO-101 arms already consume both SO-101 driver boards and both SO-101 `5 V / 5 A` power supplies during 2-arm teleop, add a **3rd Waveshare Serial Bus Servo Driver Board (`WS-25514`, `$10.60`) + dedicated `5 V / 5 A` DC Power Supply (`PSU-5V-5A-5521`, `$10.00`) = `+$20.60`** for 1 hand (bringing 1-hand checkout to **`$192.42`**). For a **16-servo dual-hand pair**, budget **two `PSU-5V-5A-5521` bricks (one per hand on split `V+` rails with shared common `GND`, `+$30.60` -> `$317.36`)** or a single regulated `5 V / 10 A+` rail (downgrading a pair to a single 5 A brick at **`$307.36`** only if bench ammeter checks confirm `< 4.0 A` sustained draw):
  - Port 1 (`/dev/tty.usbmodem_arm`) runs SO-101 follower `STS3215` servos (`1..6`) under LeRobot on its own SO-101 5 V / 5 A PSU.
  - Port 2 (`/dev/tty.usbmodem_hand`) runs AmazingHand `SCS0009` servos (`1..8` right, `9..16` left) under the SCS bridge on the dedicated hand 5 V rail(s). (Alternatively, attach a 4th `WS-25514` board — one USB port + one `5 V / 5 A` brick per hand — and pass `Mapping[str, SCSBusAdapter]` keyed by `bus_name` to `SO101HandBridge` so each hand stays completely isolated electrically and on UART.)

#### Dual-Hand Pair Power Topology (Split `V+` Rails, Shared Common `GND`, No Back-Feed)

When powering a **16-servo dual-hand pair** from **two `5 V / 5 A` bricks (`PSU-5V-5A-5521` #1 and #2)** on **one shared 3rd `WS-25514` bus board**, the two bricks MUST feed **separate `V+` power rails** — **NEVER tie two SMPS `5 V` `V+` outputs together in parallel**, because unequal output-voltage trim causes back-feeding, circulating fault current, and regulator shutdown or damage:

```mermaid
flowchart LR
    brickA["PSU #1: 5 V / 5 A (Right Hand)"] -->|"V+ (Rail A) + GND"| ws["3rd WS-25514 Board (USB Port 2)"]
    ws -->|"DATA + Rail A V+ + Common GND"| rightH["Right Hand Chain (IDs 1..8)"]
    ws -.->|"DATA + Common GND ONLY (V+ OPEN/DEPINNED)"| inject["Inline V+ Injection Pigtail / Terminal Block"]
    brickB["PSU #2: 5 V / 5 A (Left Hand)"] -->|"V+ (Rail B) + Common GND"| inject
    inject -->|"DATA + Rail B V+ + Common GND"| leftH["Left Hand Chain (IDs 9..16)"]
```

- **Brick A (`PSU-5V-5A-5521` #1):** Plugs into the `WS-25514` DC barrel input and powers **only the right-hand 8-servo chain (IDs `1..8`)**.
- **Brick B (`PSU-5V-5A-5521` #2):** Feeds an **inline `5.5×2.1 mm` barrel-to-screw-terminal `V+` injection pigtail / distribution block** at the head of the **left-hand 8-servo chain (IDs `9..16`)**, with the board-side `V+` conductor between the `WS-25514` board (or right chain) and the left chain **physically opened (depinned or cut & heat-shrunk)**.
- **Shared common `GND` + continuous `DATA`:** Tie Brick B `GND` to `WS-25514` / Brick A `GND` at the injection terminal block so both chains share one low-impedance `GND` reference for half-duplex UART `DATA`.
- **Single-rail `5 V / 10 A+` alternative (unmeasured board current limit):** Waveshare does **not** publish a continuous current rating for the `WS-25514` DC barrel jack or PCB power traces. **Treat single-board `10 A+` pass-through as an unmeasured hardware limit:** either bench-verify connector/trace temperature under sustained dual-hand load, or feed both chains' `V+` rails externally from the `10 A+` supply through a fused screw-terminal distribution block while keeping `WS-25514` `GND` common and `DATA` connected.

### Power & Current Budget (`8×` Single Hand vs. `16×` Dual-Hand Pair)

Retail Feetech `SCS0009` specifications are roughly **`~0.4 A` rated / `~1.0 A` stall at `6 V`**. Because DC motor torque current scales with load torque (`I ≈ τ/Kt`), rated load current stays roughly **`~0.4 A` per servo at `5 V`**, while resistive stall current (`I ≈ V/R`) scales linearly to **`~0.83 A` per servo at `5 V`**:

| Configuration | Servo Count | Est. Rated Load @ 5 V (`~0.4 A`/servo) | Est. All-Stall Peak @ 5 V | Supply Guidance |
| --- | ---: | ---: | ---: | --- |
| **1 Hand** (`right` or `left`) | `8× SCS0009` | `~3.2 A` (`~3.2 A` @ 6 V) | `~6.7 A` (`~8.0 A` @ 6 V) | One dedicated `5 V / 5 A` (`PSU-5V-5A-5521`, `$10.00`) stays below 80% (`4.0 A`) for typical grasps; avoid simultaneous 8-servo hard stall |
| **Dual-Hand Pair** (`both`) | `16× SCS0009` | `~6.4 A` (`~6.4 A` @ 6 V) | `~13.3 A` (`~16.0 A` @ 6 V) | Exceeds one `5 V / 5 A` brick; baseline is **2× `PSU-5V-5A-5521`** (1 per hand on split `V+` rails + common `GND`, never paralleled, `+$30.60` -> `$317.36`) or a **`5 V / 10 A+`** rail with bench-verified board input current (single 5 A brick at `$307.36` is a bench-verified downgrade only) |

**Mandatory Pre-Power Isolation & Bench Current Verification Steps (Before Teleop):**
1. **Continuity & `V+` isolation check (power OFF, servos unplugged):** With a multimeter in continuity/ohms mode, confirm **open circuit (no continuity / infinite ohms)** between right-hand `V+` (Rail A) and left-hand `V+` (Rail B), and confirm **low-resistance continuity** between right `GND`, left `GND`, and `WS-25514` `GND`.
2. **Single-brick back-feed voltage check (servos unplugged):** Power ON **Brick A only** (Brick B unplugged) and verify right-hand `V+` reads **`5.0 V`** while left-hand `V+` reads **`0.0 V` (zero back-feed)**; then reverse (Brick B ON, Brick A unplugged) to confirm left-hand `V+` reads **`5.0 V`** and right-hand `V+` reads **`0.0 V`**.
3. **Inline ammeter load test:** Insert an inline DC ammeter/wattmeter on each hand's `5 V` rail, connect servos, and command a full `power_grasp` closure on one hand (and on both hands together for a pair) against a compliant object while watching rail voltage and bus packet drops.
4. **80% continuous derating:** Keep sustained load per `5 V / 5 A` brick below **`~4.0 A`** (80% derating). For a dual-hand pair, run **one dedicated `5 V / 5 A` supply per hand on split `V+` rails with shared common `GND`** (`$317.36` baseline) or a regulated **`5 V / 10 A+`** rail (verifying `WS-25514` barrel/trace current capacity or feeding `V+` externally), and stagger finger-close trajectories in the bridge; only consolidate onto one `5 A` brick (`$307.36`) if measured dual-hand grip draw remains cleanly under `4.0 A` without resets or packet drops.

### How `tools/so101_hand_bridge.py` Bridges the Two Stacks

[`tools/so101_hand_bridge.py`](tools/so101_hand_bridge.py) provides the clean, stdlib-only Python control & safety layer between LeRobot and AmazingHand:

1. **Safety-by-construction bus validator:** Rejects `C013` dual-axis servos, rejects rail voltages outside `4.0–7.4 V` (explicitly blocking `12 V`), and rejects overlapping IDs across dual hands or shared SO-101 buses.
2. **Exact analytical differential kinematics:** Converts `(flex_deg, abd_deg) <-> (servo_a_deg, servo_b_deg)` with `< 1e-9 deg` round-trip accuracy, handling left-palm mirroring and clamping mechanical bounds before any command hits the bus. Default gains `k_flex = k_abd = 1.0` are nominal uncalibrated ratios and must be bench-calibrated against measured linkage travel once hardware is built.
3. **LeRobot gripper adapter:** Maps a LeRobot SO-101 gripper scalar (`closure ∈ [0.0, 100.0]` on LeRobot's native `MotorNormMode.RANGE_0_100` percent scale by default, or `[0.0, 1.0]` with `--gripper-scale unit`) into smooth 8-DOF soft-grip trajectories (`power_grasp` or `pinch`), surfacing any out-of-range clamp via `any_clamped`, or accepts full 8-DOF finger pose dictionaries and named presets (`open`, `pinch`, `power_grasp`, `point`).
4. **Pluggable `SCSBusAdapter` protocol:** Runs offline right now via `SimulatedSCSBus` (emitting genuine big-endian Feetech SCS `0x2A` Goal Position UART packets with valid checksums). When hardware arrives, implement the two-method `SCSBusAdapter` protocol (`write_goal_positions`, `read_present_positions`) backed by `rustypot` without changing a single line of kinematics or safety code.

---

## 6. Pre-Flight CLI Usage (Runs Today Without Hardware)

Run from the repository root using Python 3.11+ (zero third-party runtime dependencies):

```bash
# 1. Full simulated dual-hand pre-flight demo (presets, LeRobot sweep, big-endian SCS frames)
python3 builds/amazinghand/tools/so101_hand_bridge.py --demo

# 2. Validate dual-hand bus topology (right 1..8, left 9..16, 5.0 V, C001)
python3 builds/amazinghand/tools/so101_hand_bridge.py --validate-bus --hands both --voltage 5.0 --variant C001

# 3. Verify hardware trap blocks (all three exit non-zero with explicit safety errors)
python3 builds/amazinghand/tools/so101_hand_bridge.py --validate-bus --voltage 12.0
python3 builds/amazinghand/tools/so101_hand_bridge.py --validate-bus --variant C013
python3 builds/amazinghand/tools/so101_hand_bridge.py --validate-bus --hands both --left-start-id 1

# 4. Preview a named soft-grip preset or LeRobot gripper command (0..100 percent default, or --gripper-scale unit)
python3 builds/amazinghand/tools/so101_hand_bridge.py --preset pinch
python3 builds/amazinghand/tools/so101_hand_bridge.py --lerobot-gripper 75
python3 builds/amazinghand/tools/so101_hand_bridge.py --lerobot-gripper 0.75 --gripper-scale unit

# 5. Sequential bench-test opt-in when sharing one UART bus with SO-101 STS IDs 1..6
#    (requires non-overlapping hand IDs such as --right-start-id 7; simultaneous active
#    2-arm + hand control requires a dedicated 3rd WS-25514 board + dedicated 5 V / 5 A PSU, +$20.60)
python3 builds/amazinghand/tools/so101_hand_bridge.py --validate-bus --hands right --right-start-id 7 --shared-with-so101 --allow-mixed-protocol
```
