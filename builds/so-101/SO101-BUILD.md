# SO-101 Leader + Follower Arms — Engineering Build Guide

> **Hardware Honesty & Status (Dec 8, 2026):**
> - **Decision:** Self-source route decided **Nov 25, 2026** (over the $259 WowRobo kit).
> - **Current state:** Planned only. **Nothing has been ordered, printed, wired, or physically tested yet.**
> - **Vendor honesty:** Only Seeed Studio SKUs `101090141` (`C044`, $20) and `101090142` (`C046`, $20) have been verified. **No Amazon servo listing has been verified** (Amazon blocks automated reads). Do not assume live vendor stock without checking at cart checkout.

---

## 1. What This Build Is & Why It Comes First

The **SO-101** is a pair of open-source 6-DOF desktop robotic arms from [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100), running under Hugging Face's [LeRobot](https://github.com/huggingface/lerobot) imitation-learning stack:

- **Leader arm:** Moved by hand by a human operator; lower-reduction gearboxes on J2–J6 make it light and backdrivable.
- **Follower arm:** High-torque mirror that tracks leader joint angles in real time during teleoperation, then executes autonomous policies trained on the recorded demonstrations + camera frames (e.g., **ACT — Action Chunking with Transformers**).
- **Benchmark milestone:** Build → teleop → record ~50 demonstrations → train one narrow autonomous manipulation policy (the exact path demonstrated by MXJC Labs' Oct 17 chess-playing SO-101 pair).

### Portfolio Leverage (Why SO-101 Is Build #1)
Everything else in the robotics roadmap builds directly on this rig:
1. **AmazingHand (Build #2):** Uses Feetech `SCS0009` serial-bus servos in the same protocol family; both Waveshare driver boards and 5 V power supplies carry straight over at **$0** incremental cost (with a small software adapter between `rustypot` SCS and LeRobot STS if run simultaneously).
2. **XLeRobot (Phase 2):** Mounts this exact SO-101 pair on a mobile cart (~$430 incremental vs ~$660 scratch).
3. **TK1 (Humanoid):** Uses SO-101 grippers as TK1's hands.

---

## 2. Version Warning — SO-101 (April 2025) vs Deprecated SO-100

| Attribute | **SO-101 (April 2025) — BUILD THIS** | **SO-100 (Deprecated) — DO NOT USE** |
|---|---|---|
| Status | Current revision | Deprecated — worse tolerances |
| STL folder | `STL/SO101/` + `STL/Gauges/` | Legacy `SO-100` folders |
| Leader servos | Mixed ratios (`1× C001`, `2× C044`, `3× C046`) for backdrivability | Older uniform-ratio BOM / manual gear removal |
| LeRobot robot types | `so101_follower` / `so101_leader` | `so100_follower` / `so100_leader` |

Never mix SO-100 STLs, BOM line items, or LeRobot CLI robot types into this build.

---

## 3. Exact 12-Servo Variant Matrix & Hardware Traps

Each arm uses six **Feetech STS3215** serial-bus smart servos (12-bit magnetic encoder, position/load/temp telemetry, daisy-chained TTL half-duplex bus). **"STS3215" is NOT a single SKU** — there are multiple gear ratios and voltages sold under the same housing.

### Canonical 12-Joint Table (All 7.4 V Nominal)

| Arm | Joint | LeRobot Joint Name | Bus ID | Required Variant | Gear Ratio | Nominal Voltage | Verified SKU | Role |
|---|---|---|---:|---|---|---:|---|---|
| Follower | J1 | `shoulder_pan` | 1 | `STS3215-C001` | `1/345` | 7.4 V | Standard C001 | High torque base pan |
| Follower | J2 | `shoulder_lift` | 2 | `STS3215-C001` | `1/345` | 7.4 V | Standard C001 | High torque upper-arm lift |
| Follower | J3 | `elbow_flex` | 3 | `STS3215-C001` | `1/345` | 7.4 V | Standard C001 | High torque forearm pitch |
| Follower | J4 | `wrist_flex` | 4 | `STS3215-C001` | `1/345` | 7.4 V | Standard C001 | High torque wrist pitch |
| Follower | J5 | `wrist_roll` | 5 | `STS3215-C001` | `1/345` | 7.4 V | Standard C001 | High torque wrist roll |
| Follower | J6 | `gripper` | 6 | `STS3215-C001` | `1/345` | 7.4 V | Standard C001 | High grip force jaw drive |
| Leader | J1 | `shoulder_pan` | 1 | `STS3215-C001` | `1/345` | 7.4 V | Standard C001 | Stable base pan holding |
| Leader | J2 | `shoulder_lift` | 2 | `STS3215-C044` | `1/191` | 7.4 V | Seeed `101090141` | Mid-reduction backdrivable lift |
| Leader | J3 | `elbow_flex` | 3 | `STS3215-C044` | `1/191` | 7.4 V | Seeed `101090141` | Mid-reduction backdrivable elbow |
| Leader | J4 | `wrist_flex` | 4 | `STS3215-C046` | `1/147` | 7.4 V | Seeed `101090142` | Light-touch backdrivable wrist |
| Leader | J5 | `wrist_roll` | 5 | `STS3215-C046` | `1/147` | 7.4 V | Seeed `101090142` | Light-touch backdrivable roll |
| Leader | J6 | `gripper` | 6 | `STS3215-C046` | `1/147` | 7.4 V | Seeed `101090142` | Crisp finger trigger feel |

**Totals (12 servos, all 7.4 V):**
- **7× `STS3215-C001`** (`1/345`) — all 6 follower joints + leader J1
- **2× `STS3215-C044`** (`1/191`) — leader J2–J3 — Seeed SKU **`101090141`** ($20 each)
- **3× `STS3215-C046`** (`1/147`) — leader J4–J6 — Seeed SKU **`101090142`** ($20 each)

> **Assembly cross-check note:** Some upstream LeRobot tutorials place the single leader `C001` (`1/345`) on `shoulder_lift` (J2) and the two `C044` (`1/191`) motors on `shoulder_pan` (J1) + `elbow_flex` (J3) — **identical 7/2/3 BOM quantities**. Double-check your checked-out `SO-ARM100` / `lerobot` assembly diagram before seating leader J1–J2 if you prefer gravity-assisted shoulder hold on J2, and keep `verify_servos.py` synced to your chosen layout.

### Four Hard Hardware Traps (Do Not Trigger These)

1. **TRAP 1 — 12 V `STS3215-C047` lookalike:** The 12 V `C047` looks identical in listing photos and is **wrong** for this build. Reject any `C047` or `12 V` listing on sight.
2. **TRAP 2 — Vague Amazon listings:** Many Amazon listings omit the `C001`/`C044`/`C046` suffix or silently ship only `C001`. **Rule:** If a listing cannot explicitly confirm `C044` or `C046` in the SKU/title, **do not buy it**. Buy `C044` (`101090141`) and `C046` (`101090142`) from Seeed Studio.
3. **TRAP 3 — Power supply voltage:** The 7.4 V nominal STS3215 operates down to 4.8 V and is powered by **5 V / 5 A** barrel-jack power supplies per the official SO-101 BOM (cooler operation, safe for 6 V-class `SCS0009` AmazingHand reuse). **NEVER feed a 12 V supply into the Waveshare adapter.**
4. **TRAP 4 — Daisy-chaining unconfigured servos:** All 12 brand-new servos ship with factory ID `1`. Plugging two unconfigured servos onto the same bus causes immediate serial collisions. Program IDs **strictly one motor at a time** (Section 6).

Run the built-in validator before ordering or assembling:
```bash
python3 builds/so-101/tools/verify_servos.py --bom builds/so-101/bom.csv
python3 builds/so-101/tools/verify_servos.py --checklist
```

---

## 4. Honest Cost Rollup & Self-Source vs WowRobo Kit

Full line-by-line pricing lives in [`bom.csv`](bom.csv). Category split reconciles every quoted benchmark figure:

| Cost Layer | BOM Categories | Reference Total | Notes |
|---|---|---:|---|
| **Official SO-101 pair BOM (baseline)** | Actuators + electronics + power + wiring + clamps + driver | **$229.88** | Alibaba/Taobao baseline (~$13.89/servo); excludes filament, camera, shipping/duties |
| **US retail repriced official parts** (`bom.csv`) | `actuators` ($191.00) + `electronics` ($21.20) + `power` ($20.00) + `wiring` ($7.00) + `hardware` ($8.99) + `tools` ($5.99) | **$254.18** | Matches `~$254.48` US retail estimate (verified $20 Seeed C044/C046 pricing) |
| **3D printing filament** (`bom.csv`) | `filament` (1 kg PLA+ spool) | **$15.00** | Not in official $229.88 BOM (~780–900 g used for pair) |
| **Vision camera** (`bom.csv`) | `vision` (1080p USB UVC webcam) | **$30.00** | Not in official $229.88 BOM, but **mandatory in practice** — without camera input, policies only replay blind trajectories |
| **Honest all-in self-source total** (`bom.csv`) | **All 10 lines** | **$299.18** | Lands cleanly in the **$290–300** honest all-in budget (excl. tax/shipping) |

### Self-Source (~$299) vs WowRobo Unassembled Pair Kit ($259)
- **WowRobo $259 kit** includes pre-printed parts + camera, so **self-sourcing does NOT save money**.
- **Decision (Nov 25, 2026): Self-source.** The payoff is owning the print tolerances, verifying every servo variant SKU directly, learning every mechanical and electrical interface from scratch, and building repeatable 3D-printing + sourcing muscle for AmazingHand, Stringman, and TK1.

---

## 5. 3D Printing Gate Summary

Read [`PRINTING.md`](PRINTING.md) in full before touching the slicer. Summary of non-negotiable gates:

1. **Print `STL/Gauges/` FIRST** (~15–25 min). The servo pocket is **24.700 mm** for a **24.7 mm** servo (**zero designed clearance**). Fix flow/XY compensation before burning 2 days of prints.
2. **Material & settings:** PLA+, `0.4 mm` nozzle, `0.20 mm` layer height, `15%` infill, **3–4 walls** (no heat-set inserts — screws self-tap directly into plastic, so wall count drives stiffness and thread life).
3. **Supports:** Everywhere except steep slopes and horizontal screw holes (block supports inside screw holes).
4. **Budget:** ~390–450 g and ~16–20 hr per arm (**~780–900 g, ~32–40 hr total**).

---

## 6. Post-Build Commissioning (Apple Silicon Mac + LeRobot)

Use [`scripts/setup_lerobot_mac.sh`](scripts/setup_lerobot_mac.sh) for read-only environment checks (`--check-env`) and copy-paste commands (`--commands`).

### Step 1 — Environment Check & LeRobot Install (Mac)
```bash
./builds/so-101/scripts/setup_lerobot_mac.sh --check-env
./builds/so-101/scripts/setup_lerobot_mac.sh --commands
```
Install `lerobot` with the `feetech` extra (`pip install -e ".[feetech]"` or `uv pip install -e ".[feetech]"` inside a Python 3.11+ virtualenv).

### Step 2 — Identify Both USB Serial Ports
1. Verify each Waveshare Bus Servo Adapter (A) jumper is set to **USB** mode.
2. Plug in **one** adapter with a **data-capable** USB-C cable (not a charge-only cable) and run:
   ```bash
   lerobot-find-port
   ```
3. Unplug when prompted to capture its `/dev/tty.usbmodem*` path. Label that USB cable `FOLLOWER` and repeat for `LEADER`.

### Step 3 — Assign Servo IDs (STRICTLY 1 Motor at a Time)
Print the commissioning checklist first:
```bash
python3 builds/so-101/tools/verify_servos.py --checklist
```
1. Power the **Follower** Waveshare board with its **5 V / 5 A** supply (verify 5 V on the brick label — NEVER 12 V).
2. Run:
   ```bash
   lerobot-setup-motors \
     --robot.type=so101_follower \
     --robot.port=/dev/tty.usbmodemFOLLOWER
   ```
3. Connect **ONLY ONE servo** directly to the board per prompt (`gripper` ID 6 down to `shoulder_pan` ID 1). Do **not** daisy-chain anything yet.
4. Immediately apply a tape/sharpie label (`F-ID6-GRIP-C001`, ..., `F-ID1-PAN-C001`) to each servo housing before unplugging it.
5. Repeat for the **Leader** arm, verifying the exact variant printed on the servo sticker (`C046` for J6–J4, `C044` for J3–J2, `C001` for J1) BEFORE plugging each motor in:
   ```bash
   lerobot-setup-motors \
     --teleop.type=so101_leader \
     --teleop.port=/dev/tty.usbmodemLEADER
   ```

### Step 4 — Mechanical Assembly & Desk Clamping
1. Assemble follower and leader arms using the labeled motors, daisy-chaining 3-pin TTL bus cables cleanly with slack at maximum joint travel.
2. Clamp both arm bases rigidly to the desk with 2 C-clamps per arm (`4-pack`). Never run calibration on an unclamped arm.

### Step 5 — Leader & Follower Zero Calibration
Calibrate both arms so zero positions and joint travel signs agree:
```bash
lerobot-calibrate \
  --teleop.type=so101_leader \
  --teleop.port=/dev/tty.usbmodemLEADER \
  --teleop.id=so101_leader_1

lerobot-calibrate \
  --robot.type=so101_follower \
  --robot.port=/dev/tty.usbmodemFOLLOWER \
  --robot.id=so101_follower_1
```
Move every joint slowly through its full physical range of motion without colliding with the desk or straining cables.

### Step 6 — Live Teleoperation Verification
```bash
lerobot-teleoperate \
  --robot.type=so101_follower \
  --robot.port=/dev/tty.usbmodemFOLLOWER \
  --robot.id=so101_follower_1 \
  --teleop.type=so101_leader \
  --teleop.port=/dev/tty.usbmodemLEADER \
  --teleop.id=so101_leader_1
```
Confirm:
- Every joint mirrors direction and magnitude smoothly.
- No servo stalls, buzzes excessively, or gets hot at rest.
- Cables never snag at extreme reach or wrist roll.

### Step 7 — Camera Discovery & Demonstration Recording
1. Find the OpenCV/AVFoundation index of your 1080p USB UVC webcam:
   ```bash
   lerobot-find-cameras opencv
   ```
2. Fix the camera rigidly looking at the workspace (constant lighting and background help ACT converge much faster).
3. Record ~50 clean demonstrations of a single narrow task (e.g., picking a chess piece or cup and placing it on a target square):
   ```bash
   lerobot-record \
     --robot.type=so101_follower \
     --robot.port=/dev/tty.usbmodemFOLLOWER \
     --robot.id=so101_follower_1 \
     --robot.cameras="{ front: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 30}}" \
     --teleop.type=so101_leader \
     --teleop.port=/dev/tty.usbmodemLEADER \
     --teleop.id=so101_leader_1 \
     --dataset.repo_id=<hf_user>/so101_narrow_task \
     --dataset.num_episodes=50 \
     --dataset.single_task="Pick up the target piece and place it on the goal square"
   ```

### Step 8 — Train & Evaluate ACT Policy
Train on Apple Silicon (`mps`) or offload to a CUDA GPU if faster turnaround is needed:
```bash
lerobot-train \
  --dataset.repo_id=<hf_user>/so101_narrow_task \
  --policy.type=act \
  --output_dir=outputs/train/so101_act_narrow_task \
  --policy.device=mps
```
Once trained, evaluate the checkpoint on the physical follower arm with the same camera mount and lighting, keeping one hand near the 5 V power cord as an instant E-stop.

---

## 7. Logistics & Shipping Decision Checklist (Owen Hall vs VA Winter Break)

**Calendar reality as of Dec 8, 2026:** Only **9 calendar days** remain before the **Dec 17** cutoff (and **12 days** before Dec 20 Owen Hall move-out).

| Factor | Option A: Ship to Owen Hall (before Dec 17) | Option B: Ship to Home in VA (Winter Break, Dec 17 – Jan 11) |
|---|---|---|
| **Seeed Studio C044/C046 lead time (~7–14 days)** | **High risk** of arriving after Dec 17/20 move-out | **Safe** — arrives cleanly in VA before/during break |
| **US retail (PSUs, cables, clamps, PLA+, cam; ~2–5 days)** | Arrives before Dec 17 if ordered immediately | Arrives cleanly before Dec 17 if ordered now |
| **Print window (32–40 hr / 2 full days)** | Tight alongside finals week | Relaxed 2-day print window over winter break |
| **Transit risk** | Must pack loose parts or two assembled arms to VA | Build, calibrate, and test stationary on one desk |
| **Recommendation** | Only ship PLA+ / gauges if printing before Dec 17 | **Recommended default for servos + electronics** |

### Pre-Order Checkout Checklist (Run Before Paying)
- [ ] Destination address finalized (**VA home** for Seeed/Waveshare lines unless express US-warehouse delivery before Dec 15 is guaranteed at checkout).
- [ ] Cart contains **7× `STS3215-C001` (7.4 V, 1/345)** — NO `12 V C047`.
- [ ] Cart contains **2× `STS3215-C044` (7.4 V, 1/191)** — verified Seeed SKU **`101090141`**.
- [ ] Cart contains **3× `STS3215-C046` (7.4 V, 1/147)** — verified Seeed SKU **`101090142`**.
- [ ] Cart contains **2× Waveshare Bus Servo Adapter (A)** (`WS-25514`).
- [ ] Cart contains **2× 5 V / 5 A DC power supplies** (5.5×2.1 mm center-positive barrel) — **NOT 12 V**.
- [ ] Cart contains **2× data-capable USB-C cables**, **4× table C-clamps**, **precision Phillips set**, **1 kg PLA+**, and **1080p UVC webcam**.
- [ ] `python3 builds/so-101/tools/verify_servos.py --counts C001=7,C044=2,C046=3 --driver-boards 2 --power-supplies 2 --camera` returns **PASS**.
