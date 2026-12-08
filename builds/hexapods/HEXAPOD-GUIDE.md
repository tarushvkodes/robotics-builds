# Hexapods: sim-first engineering guide

Three hexapod tracks, one workflow: simulate the
walk and the wiring before buying anything, so the expensive mistakes happen on screen instead
of in a shopping cart.

| Track | Source | State in this folder |
|---|---|---|
| 1. BenchTwin sim-first hexapod | BenchTwin reel, shared Dec 5 | Simulated and pre-flighted; BOM ready, nothing ordered |
| 2. "Rocky" the talking hexapod | @_deadpohl_'s reel, Nov 29 | Voice architecture and estimates only |
| 3. Open-source repairable 18-DOF hexapod | Nov 29 explainer with techniahqrobot | Design reference only |

> [!IMPORTANT]
> Nothing in this folder has been purchased, printed, assembled, powered or measured.
> - No BenchTwin session has been run for this design. Every number below comes from
>   `tools/hexapod_sim.py`, published spec sheets, or assumptions labeled as such.
> - Every line in `bom.csv` is `not_ordered`, except one tool carried over from the SO-101 BOM,
>   which has not been bought there either. Prices are planning estimates, lead times are
>   typical rather than promised, and no vendor stock has been checked.
> - The Track 2 voice stack has not been installed or benchmarked on either machine. Its
>   memory and latency tables are estimates.
> - Rocky's body files are not available, and no repository for the Track 3 hexapod has been
>   identified.

## What's here

| Path | Contents |
|---|---|
| [bom.csv](bom.csv) | Track 1 parts list in the shared 13-column schema: 26 lines, $534.28 estimated |
| [tools/hexapod_sim.py](tools/hexapod_sim.py) | Stdlib-only simulator: FK/IK with joint limits and singularity guards, tripod/wave/ripple gaits, exact support-polygon stability margin, static servo load, BenchTwin-style electrical pre-flight, SVG output |
| [tests/test_hexapods.py](tests/test_hexapods.py) | pytest suite for the simulator, the pre-flight, the BOM arithmetic and the numbers quoted in this guide |
| [docs/](docs/) | Generated top-down gait figures for tripod, wave and ripple |

## Track 1: BenchTwin sim-first hexapod

### What the reel showed

- A six-legged robot with 18 MG996R servos and a 160 × 240 mm body, designed *and
  walk-tested* inside BenchTwin.
- BenchTwin is a free browser simulator with 9,500+ real parts. It runs actual Arduino code
  and catches wiring errors; in the demo it flagged a 300 mA LED drive against a 20 mA pin
  rating. Its motto: build it before you buy it.
- The limit that matters here: BenchTwin does not model Feetech serial-bus servos. It
  pre-flights Arduino/ESP32-class builds like this one, not the LeRobot stack behind the
  SO-101 arms.

### Workflow

```mermaid
flowchart LR
    sim["hexapod_sim.py: reach, margin, servo load"] --> pre["hexapod_sim.py pre-flight: power and pins"]
    pre --> bt["BenchTwin: real sketch and wiring"]
    bt --> buy["Order the BOM"]
    buy --> bench["Bench-test all 20 servos"]
    bench --> leg["Print and test one leg"]
    leg --> power["Staggered power-up, measure current"]
    power --> walk["Walk: wave, ripple, then tripod"]
```

1. **Simulate the walk.** `hexapod_sim.py` checks that every foot target over a full gait
   cycle is reachable within the joint limits, that the center of mass (CoM) stays strictly
   inside the support polygon at every step, and how hard the servos work.
2. **Pre-flight the wiring.** `--preflight` budgets current per rail and checks the
   regulators, wire gauge, battery, fuse and microcontroller pins before anything exists.
3. **Rebuild it in BenchTwin.** Wire the Uno, the PCA9685 boards and the power path, and run
   the real Arduino sketch, so BenchTwin can catch the wiring and pin-current mistakes this
   tool cannot see. Whether its part library includes the Adafruit PCA9685 breakout and these
   UBECs has not been checked; note any substitution.
4. **Order**, only after steps 1-3 pass.
5. **Bench-test every servo** before it goes into a leg: center it, sweep it slowly end to
   end, listen for skipped teeth, and read the current on the inline meter. Return any that
   skip, buzz at center, or will not hold.
6. **Print and test one leg** before printing six.
7. **First power-up:** attach servos three at a time per servo rail (up to six across both rails in the conservative simultaneous pack-surge model), then
   measure idle, standing and walking current and feed the numbers back into the model (see
   "Custom designs" below).
8. **Walk in order of safety:** wave (5 feet down), then ripple (4), then tripod (3).

### Reference geometry

| Parameter | Value | Source |
|---|---|---|
| Body plate | 240 × 160 mm | Reel |
| Servos | 18 × MG996R, 11 kgf·cm stall torque at 6 V | Reel; datasheet figure |
| Leg mounts | Corners at (±120, ±80) mm pointing ±45° and ±135°; middles at (0, ±80) mm pointing ±90° | Repo choice |
| Coxa / femur / tibia | 50 / 85 / 125 mm | Repo choice |
| Joint limits | Coxa ±45°, femur −60° to +90°, tibia −150° to −20° | Repo choice; confirm on the printed brackets |
| Stance height | 90 mm, coxa plane above the ground | Repo choice |
| Neutral foot radius | 110 mm from the coxa axis | Repo choice |
| Stride / lift | 60 mm / 30 mm | Repo choice |
| Mass | 2.0 kg | Estimate, below |

> [!NOTE]
> Only the servo count, servo model and body size come from the reel. Leg lengths, limits and
> stance are this repo's choices for an MG996R hexapod on a 240 × 160 mm plate, not
> measurements of the reel's model.

### Mass budget (estimate)

| Item | Mass |
|---|---|
| 18 × MG996R at ~55 g | 990 g |
| 2S 5000 mAh hard-case LiPo | ~270 g |
| PETG body plates and leg brackets | ~450 g |
| Uno, two PCA9685 boards, three UBECs, harness | ~200 g |
| Screws, inserts, bearings, horns | ~100 g |
| **Total** | **~2.0 kg** (the simulator's default) |

### Gait results

Defaults: 120 phase steps per cycle, stride 60 mm, lift 30 mm, walking straight ahead, mass
2.0 kg, CoM at the plate center. All 720 foot targets solve in each gait, the worst FK/IK
round-trip error is below 1e-12 mm, and no joint comes closer than 10.4° to its limit.

| Gait | Duty factor | Feet down | Min margin (mm) | Mean margin (mm) | Peak femur load (% of stall) | Torque check | Relative speed |
|---|---|---|---|---|---|---|---|
| tripod | 0.500 | 3 | 67.8 | 80.9 | 53 | WARN | 1.00 |
| wave | 0.833 | 5 | 101.0 | 123.5 | 33 | PASS | 0.60 |
| ripple | 0.667 | 4 | 88.4 | 98.4 | 37 | PASS | 0.75 |

- **Margin** is the exact distance from the CoM projection to the nearest edge of the convex
  hull of the grounded feet, computed at every step. Positive means statically stable.
- **Peak femur load** is the largest static femur holding torque over the cycle, as a share
  of the 11 kgf·cm (1.08 N·m) stall torque. The simulator warns at 50% (a common rule of thumb
  for sustained hobby-servo load) and fails at 90%. The peak tibia load stays at or below 25% in every gait.
- **Relative speed** compares body speed at equal cycle time and stride: 0.5 / duty factor.

![Tripod gait: leg workspaces, worst-case support polygon, margin over the cycle, footfall pattern](docs/hexapod-tripod.svg)

![Wave gait figure](docs/hexapod-wave.svg)

![Ripple gait figure](docs/hexapod-ripple.svg)

Each figure shows the six ground workspaces at stance height (traced with the real IK, so the
joint limits and singularity guards are included), the body plate, the support polygon at the
worst phase, the margin over the whole cycle, and the footfall pattern.

**Hand check (tripod, phi = 0).** The grounded feet are LM (30, 190), RF (227.8, −157.8) and
RR (−167.8, −157.8) mm. The plate center is 67.85 mm from the LM-RR edge, matching the
simulator's 67.8 mm. LM carries area(center, RF, RR) / area(LM, RF, RR) = 45.4% of the 19.6 N
weight, 8.90 N, on a 64.0 mm femur lever arm: 0.570 N·m, or 52.8% of stall. That is the
tripod's WARN.

### Sensitivity

Tripod unless noted; each row changes one thing from the reference.

| Change | Min margin (mm) | Peak femur load | Torque check | Closest joint-limit approach |
|---|---|---|---|---|
| Reference | 67.8 | 53% | WARN | 10.4° |
| Neutral radius 100 mm | 63.9 | 45% | PASS | 6.3° |
| Neutral radius 90 mm | 60.0 | 37% | PASS | 2.6° |
| Mass 1.8 kg | 67.8 | 48% | PASS | 10.4° |
| Mass 2.3 kg | 67.8 | 61% | WARN | 10.4° |
| Mass 2.3 kg, wave / ripple | 101.0 / 88.4 | 38% / 43% | PASS | 10.4° |
| Stance height 80 / 100 mm | 67.8 | 53% | WARN | 5.3° / 15.8° |
| Stride 100 mm | 50.5 | 58% | WARN | 8.2° |
| Stride 140 mm | 33.1 | 66% | WARN | 5.7° |
| Stride 160 mm | Fails: 32 of 720 foot targets need up to 46.6° of coxa travel against the 45° limit | | | |
| CoM 20 mm forward / back | 50.5 / 50.5 | 53% | WARN | 10.4° |
| CoM 20 mm left | 58.0 | 59% | WARN | 10.4° |

The static margin stays positive until the CoM is about 137 mm off center sideways or about
78 mm forward or rearward. The near-side legs overload long before that: 20 mm to the left already raises
the peak femur load from 53% to 59.5%, and at 135 mm it is 98% of stall (FAIL at >=90%). Keep the battery within
about ±20 mm of the plate center.

### Torque finding: options

The tripod's peak femur load is 53% of stall, just over the 50% rule of thumb. It is a WARN,
not a FAIL. Each option below was run in the simulator:

| Option | Peak femur load | Cost |
|---|---|---|
| Walk wave or ripple for anything but short sprints | 33% / 37% | 40% / 25% slower |
| Pull the neutral foot radius in to 100 mm | 45% | Margin 67.8 → 63.9 mm; joint clearance 10.4° → 6.3° |
| Keep the robot at or under 1.8 kg | 48% | Weigh the printed parts; lower infill where it is safe |
| 20 kgf·cm-class servo | ~29% (0.57 N·m ÷ 1.96 N·m) | A different BOM line with higher stall current; rerun the pre-flight |

Plan: wave or ripple by default and tripod only for short bursts. If the printed robot weighs
more than 2.0 kg, move the neutral radius to 100 mm. That is a gait constant in firmware, not a
reprint.

### Electrical pre-flight

`--preflight` checks a power design the way BenchTwin flags a bad circuit, but from spec-sheet
currents rather than a circuit simulation. The recommended design:

```mermaid
flowchart LR
    pack["2S LiPo 5000 mAh"] --> fuse["30 A fuse"] --> sw["Switch, 30 A DC"] --> split["Wago split"]
    split --> ubecL["6 V UBEC, left side"] --> pcaL["PCA9685 0x40 V+"] --> legsL["9 servos: LF, LM, LR"]
    split --> ubecR["6 V UBEC, right side"] --> pcaR["PCA9685 0x41 V+"] --> legsR["9 servos: RF, RM, RR"]
    split --> ubec5["5 V 3 A UBEC"] --> uno["Uno 5V pin and both PCA9685 VCC"]
    uno -->|I2C| pcaL
    uno -->|I2C| pcaR
```

All grounds meet at one star point.

**Current budget (A), recommended design:**

| Rail | Idle | Standing | Walking | Burst | Start-up | All-stall |
|---|---|---|---|---|---|---|
| servo_left (LF, LM, LR) | 0.09 | 2.25 | 6.30 | 17.70 | 9.00 | 22.50 |
| servo_right (RF, RM, RR) | 0.09 | 2.25 | 6.30 | 17.70 | 9.00 | 22.50 |
| logic_5v (Uno, PCA9685 logic) | 0.15 | 0.15 | 0.15 | 0.15 | 0.15 | 0.15 |
| Battery, pack side | 0.27 | 4.17 | 11.46 | 27.68 | 16.33 | 40.65 |

How the columns are built, per MG996R at 6 V:

- **Idle:** 10 mA per servo, powered and unloaded.
- **Standing:** 0.25 A per servo holding the body. This is an ASSUMPTION; measure it.
- **Walking:** 0.70 A per servo, the middle of the 0.5-0.9 A running range.
- **Burst:** legs that lift off together draw near-stall 2.5 A per servo while the rest run at
  0.9 A. In the tripod, two of a side's three legs lift at once: 6 × 2.5 + 3 × 0.9 = 17.70 A.
- **Start-up:** servos jump to their first command when attached. Three at a time per rail gives
  3 × 2.5 + 6 × 0.25 = 9.00 A per side (16.33 A pack-side if both rails step simultaneously).
- **All-stall:** every servo on the rail stalled, 9 × 2.5 = 22.50 A. A fault case, not an
  operating point.
- **Battery:** rail power ÷ (90% regulator efficiency × 7.4 V nominal).

**Naive first attempt against the recommended design:**

| Item | Naive | Finding | Recommended | Finding |
|---|---|---|---|---|
| Servo supply | One 6 V UBEC, 3 A / 5 A burst, for all 18 servos and the Uno | FAIL: standing 4.60 A, walking 12.70 A, burst 30.70 A, start-up 45.10 A | One ≥10 A / ≥20 A UBEC per side | PASS: walking 6.30 A, burst 17.70 A, start-up 9.00 A |
| Servo harness | 22 AWG, 0.5 m | FAIL: 2.388 V drop (39.8%), 3.61 V at the servos; 7 A rating | 14 AWG, 0.3 m | PASS: 0.088 V drop (1.5%), 5.91 V at the servos |
| Logic supply | Shares the 6 V servo rail | FAIL: 6.0 V exceeds 4.5–5.5 V logic window; WARN: servo surges reset the Uno | Own 5 V UBEC, shared ground | PASS: 5.0 V within 4.5–5.5 V |
| Battery | 2S 2200 mAh 25C | FAIL: 40.6 A peak against 27.5 A derated | 2S 5000 mAh 50C | PASS: 27.7 A against 125 A derated |
| Main feed | 18 AWG | WARN: 16 A rating against 40.6 A peak; 0.511 V peak drop sags cutoff to 6.49 V | 12 AWG | PASS: 41 A rating |
| Main fuse | None | WARN | 30 A | PASS: between 14.3 A and 41 A |
| Pin loads | High-power LED on D13 through 10 Ω | FAIL: 300 mA against 20 mA (40 mA absolute max); package 300 mA against 200 mA | 1 kΩ LED on D13, buzzer through an NPN transistor on D8 | PASS: 3.0 + 4.3 = 7.3 mA |
| Start-up | All 18 servos attach at once | FAIL: 45.10 A | Three at a time | PASS: 9.00 A |
| Runtime | ~9 min walking | | ~21 min walking | |
| **Result** | **10 FAIL, 5 WARN, 5 PASS** | Exit code 1 | **0 FAIL, 2 WARN, 31 PASS** | Exit code 0 |

**About the two WARNs.** Both are `rail.all_stall`: if all nine servos on one side stall at
once, that side draws 22.5 A against its UBEC's 20 A burst rating. The main fuse does not
cover this case. With one side stalled and the other walking, the pack supplies about 26 A,
under the 30 A fuse. Protection there comes from the UBEC's own current limit (not verified for
any specific unit), from the firmware rules below, and from per-rail current sensing if it is
added later. Both sides stalled draw about 40.7 A from the pack, 136% of the fuse rating, and a
blade fuse can take seconds to minutes to open at that overload. The fuse protects the wiring,
not the servos.

**Model assumptions:**

- Servo currents are MG996R spec-sheet figures (4.8-7.2 V, ~10 mA idle, 0.5-0.9 A running,
  2.5 A stall at 6 V). Clones vary, and the standing figure is an assumption.
- UBEC ratings are the purchase spec (≥10 A continuous, ≥20 A burst), not a tested part.
- The LiPo C-rating is derated by half, 80% of capacity counts as usable, and the loaded
  cutoff is 3.5 V per cell.
- Wire resistance comes from annealed copper. Ampacity uses common chassis-wiring figures:
  12 AWG 41 A, 14 AWG 32 A, 18 AWG 16 A, 22 AWG 7 A.
- Thresholds: wire drop WARN above 3% of the rail or pack at walking current (or main-feed
  regulator sag below setpoint near cutoff), FAIL above 10% at the larger of burst and start-up
  current or below the servo's 4.8 V minimum (4.5 V logic minimum on a logic-feeding rail; rail +
  regulator dropout at the regulator input on the main feed); wire ampacity WARN when burst or
  start-up exceeds chassis rating and FAIL when walking current exceeds it; rail WARN above 80% of
  its continuous rating; fuse between 1.25 × walking current and the main-feed rating.
- Pin limits are the ATmega328P's: 20 mA recommended and 40 mA absolute maximum per pin,
  200 mA per package.

**Custom designs.** Dump a design to JSON, edit it (measured servo currents go in `servo`),
and check it:

```bash
python3 builds/hexapods/tools/hexapod_sim.py --dump-design --design recommended > my-design.json
python3 builds/hexapods/tools/hexapod_sim.py --preflight --design-file my-design.json
```

The loader rejects unknown keys, so a typo fails loudly instead of being ignored.

### PCA9685 channel map

| Board | Address | Channels 0-2 | Channels 4-6 | Channels 8-10 | Free |
|---|---|---|---|---|---|
| Left | 0x40 (default) | LF coxa, femur, tibia | LM coxa, femur, tibia | LR coxa, femur, tibia | 3, 7, 11-15 |
| Right | 0x41 (A0 bridged) | RF coxa, femur, tibia | RM coxa, femur, tibia | RR coxa, femur, tibia | 3, 7, 11-15 |

The gaps at 3 and 7 give each leg its own group of four channels. Anything added on a free
channel draws from that side's servo rail, so rerun the pre-flight first.

### Firmware notes

- Run both PCA9685 boards at 50 Hz.
- Find each servo's pulse range on the bench instead of trusting a nominal 500-2500 µs:
  approach each end stop slowly and back off before the gears load up. Store center and
  end-stop trims per channel in EEPROM.
- The right side mirrors the left. Flip the sign of each joint command as the bracket
  orientation requires, and verify one joint at a time with the leg off the ground.
- Angle conventions match the simulator: coxa is yaw about vertical, femur is pitch above
  horizontal, tibia is measured from the femur, and the IK always returns the knee-up branch
  (tibia < 0).
- Attach servos three at a time with a short pause between groups. Start around 200 ms and
  tune it with the meter; this is the start-up case the pre-flight budgets.
- Hobby servos report nothing back, so firmware cannot see a stall. Never command poses
  outside the simulated joint ranges, sit down and stop PWM when idle, and add per-rail current
  sensing (not in this BOM) if stalls show up in testing.
- Walk wave or ripple by default; tripod only for short bursts.

### Track 1 traps

- **Clone MG996R gear strip** (`HEX-ACT-01`): cheap clones strip gears and jitter under femur
  load. Buy from a seller with returns, bench-test every unit, and keep same-batch spares
  (`HEX-ACT-02`).
- **One small BEC for 18 servos** (`HEX-PWR-01`): 18 MG996R can stall-draw about 45 A, and a
  single small BEC browns out and resets the controller. Use one ≥10 A / ≥20 A UBEC per side.
- **Servos straight off the pack** (`HEX-PWR-03`): a full 2S LiPo is 8.4 V, above the
  MG996R's 7.2 V maximum.
- **Pin over-current** (`HEX-ELC-02`): 20 mA recommended per ATmega328P pin, 40 mA absolute
  maximum. Anything bigger goes through a transistor. This is the 300 mA LED BenchTwin flagged
  in its demo.
- **Logic on the servo rail** (`HEX-PWR-02`): servo surges reset the Uno mid-step. Give logic
  its own 5 V supply and share ground only. Unplug USB while the UBEC feeds the Uno's 5V pin.
- **Thin harness** (`HEX-WIR-01`, `HEX-WIR-02`): 22 AWG servo-lead wire is rated about 7 A,
  and each side bursts to about 18 A.
- **No fuse** (`HEX-WIR-04`): fuse the pack at 30 A.
- **Same I2C address** (`HEX-ELC-01`): both PCA9685 boards answer at 0x40 until A0 is bridged
  on one of them.
- **PLA brackets** (`HEX-FIL-01`): PLA creeps next to warm servos under constant load; print
  in PETG.

## Track 2: "Rocky" the talking hexapod

### What the reel showed

- @_deadpohl_'s Nov 29 reel. The body is based on Emre Kalem's MakerWorld hexapod, which is
  not open source yet and not for sale, so there are no body files to build from.
- The voice runs fully local: Whisper hears, Gemma thinks and sees, XTTS speaks, all on a PC
  GPU (an RTX 3060 12 GB, per the comments). No cloud, no subscription.
- The voice and personality layer is the transferable part. It could sit on the SO-101 pair,
  on a hexapod like Track 1, or on the Rocky desk companion.

> [!NOTE]
> Two different robots are called Rocky. This track is @_deadpohl_'s talking hexapod. Casey
> G's Rocky is an ESP32 desk robot with a screen face, a speaker, a camera and a voice loop;
> its build guide lives in `builds/rocky-desk/` ([ROCKY-BUILD.md](../rocky-desk/ROCKY-BUILD.md)).

### Architecture

```mermaid
flowchart LR
    mic["Microphone"] --> vad["Voice activity detection"] --> stt["Whisper: speech to text"]
    cam["Camera frame"] --> llm["Gemma 3: text and image in"]
    stt --> llm
    llm --> tts["XTTS-v2: text to speech"] --> spk["Speaker"]
    llm --> intents["Whitelisted intents"]
    intents --> ctrl["Deterministic controller: gait and IK"]
```

The language model never drives servos. It returns one of a few whitelisted intents (sit,
stand, walk, turn, stop, look), and a deterministic controller carries it out: on this
hexapod, the gait and IK code from Track 1; on the SO-101 pair, a LeRobot policy or a scripted
pose; on the desk companion, head motion and the screen face. Anything outside the whitelist
is ignored. That boundary makes the voice layer portable, and it keeps a misheard command from
turning into an unplanned motion.

The models run on the PC or Mac. The robot's microcontroller only receives intents, over USB
serial or Wi-Fi.

### Memory fit (planning estimates)

| Component | Memory in use (estimate) | Notes |
|---|---|---|
| Gemma 3 4B, 4-bit | ~3.3 GB weights + cache | Text and image input |
| Gemma 3 12B, 4-bit | ~8.1 GB weights + cache | Text and image input |
| Gemma 3 27B, 4-bit | ~17 GB weights + cache | Text and image input |
| Whisper large-v3-turbo | ~2-4 GB | 809M parameters (~1.6 GB in fp16). The reference PyTorch package lists about 6 GB of VRAM; leaner runtimes need less |
| XTTS-v2 | ~2-4 GB | GPU support on Apple Silicon is incomplete; plan on the CPU there |

A camera frame costs Gemma 3 256 image tokens.

| All three models loaded at once | RTX 3060, 12 GB VRAM | Mac, 24 GiB unified memory |
|---|---|---|
| Gemma 3 4B + Whisper turbo + XTTS-v2 | Likely fits, ~8-12 GB; tight with long context | Fits |
| Gemma 3 12B + Whisper turbo + XTTS-v2 | Does not fit, ~13-18 GB; move Whisper to the CPU or swap models per turn | Fits with XTTS-v2 on the CPU, ~12-14 GB on the GPU side |
| Gemma 3 27B + either | Does not fit | Does not fit under the default GPU limit |

By default macOS lets the GPU use about two-thirds of unified memory, roughly 16 GiB of
24 GiB. The `iogpu.wired_limit_mb` setting can raise that, at the expense of everything else.
The reel does not say which Gemma size it uses; 4B is the largest that plausibly fits
beside Whisper and XTTS-v2 in 12 GB.

### Latency (planning estimates)

Decode speed is mostly set by memory bandwidth: tokens/s ≈ (0.6-0.8) × bandwidth ÷ weight
bytes.

| Platform | Memory bandwidth | Gemma 3 4B | Gemma 3 12B |
|---|---|---|---|
| RTX 3060 12 GB | 360 GB/s | ~65-87 tok/s | ~27-36 tok/s, if it fit |
| Mac, base-tier chip | ~100-120 GB/s | ~18-29 tok/s | ~7-12 tok/s |
| Mac, Pro-tier chip | ~273 GB/s | ~50-66 tok/s | ~20-27 tok/s |

One voice turn, from end of speech to first audio, for a short spoken question and a ~40-token
reply, without streaming between stages:

| Setup | Whisper | Gemma reply | XTTS-v2 first audio | Total |
|---|---|---|---|---|
| RTX 3060, 4B, all on the GPU | 0.2-0.5 s | 0.5-0.8 s | 0.2-0.6 s | ~1-2 s |
| Mac base tier, 4B, XTTS-v2 on the CPU | 0.5-1.5 s | 1.5-2.5 s | 1.5-3 s | ~3.5-7 s |
| Mac base tier, 12B, XTTS-v2 on the CPU | 0.5-1.5 s | 4-7 s | 1.5-3 s | ~6-11 s |
| Mac Pro tier, 4B, XTTS-v2 on the CPU | 0.3-0.8 s | 0.7-1.0 s | 1.5-3 s | ~2.5-5 s |
| Mac Pro tier, 12B, XTTS-v2 on the CPU | 0.3-0.8 s | 1.7-2.4 s | 1.5-3 s | ~3.5-6 s |

Add 0.3-0.5 s for the voice-activity detector to decide the speaker has stopped. A camera
frame adds 256 image tokens of prefill, roughly 0.1-0.3 s on the 3060 and 0.5-3 s on the Mac.
On the Mac, Piper or Kokoro-82M in place of XTTS-v2 brings first audio down to about
0.1-0.5 s, at some cost in voice quality and without voice cloning. Streaming the reply into
the TTS sentence by sentence helps on every platform.

### Benchmark protocol (to replace the estimates)

1. Record 20 utterances of 2-6 s once and play them from file, so every run hears the same
   audio.
2. Timestamp each stage: end of speech, transcript ready, first Gemma token, last Gemma token,
   first audio out.
3. Report the median and 90th percentile per stage, plus peak memory (`nvidia-smi` on the PC,
   Activity Monitor on the Mac).
4. Run it with and without a camera frame.
5. Record the model files, quantization, runtime versions and power mode next to the results.

### Licensing

- Whisper: MIT, code and weights.
- Gemma: Google's Gemma Terms of Use and Prohibited Use Policy, not an OSI license. Read them
  before shipping anything.
- XTTS-v2: Coqui Public Model License, non-commercial. Coqui the company shut down in early
  2024; the maintained fork is Idiap's `coqui-tts`.
- Kokoro-82M weights are Apache-2.0. For Piper, check the license of the release and of each
  voice you use.

## Track 3: open-source repairable 18-DOF hexapod (design reference)

A Nov 29 explainer with techniahqrobot: six legs, three servos per leg, a fully 3D-printed
structure, built explicitly to be repaired and modified. It was a CGI showcase rather than a
build log, so it is a design reference, not a follow-along. No repository for it has been
identified. The rules below are this repo's reading of its stated goals, applied to Track 1,
not files from the project.

| Goal | Design rule | Where Track 1 uses it |
|---|---|---|
| Modular leg swaps | Six identical leg modules, each held to the plate by M3 screws into brass heat-set inserts, so a leg can come off and go back on many times | `HEX-HRD-02`; identical mounts in the simulator |
| Fast replacement | One keyed plug per leg carrying three servo signals plus a power pair sized for three stalled servos (7.5 A); a pre-centered spare servo on the shelf | Plug not in the BOM yet; spares are `HEX-ACT-02` |
| Fast replacement | Center and end-stop trims stored per channel in EEPROM, so a swapped leg only needs its own three servos re-trimmed | Firmware notes |
| Load path | Servo horn on one side of each femur and tibia joint, a 623ZZ idler bearing on the other, so the servo shaft does not carry the leg's bending load | `HEX-BRG-01`, `HEX-ACT-03` |
| Servo thermal relief | Open or slotted servo pockets with an air path; no fully enclosed servo bodies | Bracket design rule |
| Servo thermal relief | Sit down and stop PWM when idle; standing keeps every servo under load | The standing column of the pre-flight |
| Servo thermal relief | Wave or ripple for long walks | 33% / 37% peak femur load against 53% for tripod |
| Servo thermal relief | Per-rail current sensing that cuts PWM on a sustained over-current | Not in this BOM; the `rail.all_stall` WARN is the reason to add it |
| Material | PETG rather than PLA next to warm servos | `HEX-FIL-01` |

## BOM summary

| Category | Lines | Subtotal |
|---|---|---|
| actuators | 3 | $153.98 |
| electronics | 4 | $71.48 |
| power | 6 | $150.93 |
| wiring | 7 | $75.93 |
| filament | 1 | $30.00 |
| hardware | 2 | $25.98 |
| bearings | 1 | $8.99 |
| tools | 2 | $16.99 |

**BOM total (estimate, not ordered): $534.28**

That is 25 lines to buy plus one $0.00 carry-over: the SO-101 precision screwdriver set
(`reused_from_so101`), which has not been bought on the SO-101 side either. The PETG line is
shared with Stringman, XLeRobot, TK1, hand1 and dog1. A Bambu Lab sponsorship application that includes
PETG Basic spools was submitted Dec 5; under Bambu's rule, no reply by about Dec 19 means they
cannot proceed, so the line stays budgeted. The two required traps are on `HEX-PWR-01`
(18-servo stall current against a single BEC) and `HEX-ACT-01` (clone MG996R gear strip).

## Running the tools

From the repository root (Python 3.11+, no third-party packages):

```bash
python3 builds/hexapods/tools/hexapod_sim.py --gait tripod                # one gait report
python3 builds/hexapods/tools/hexapod_sim.py --gait all --preflight       # three gaits + pre-flight
python3 builds/hexapods/tools/hexapod_sim.py --preflight --design naive   # 10 FAIL, exit code 1
python3 builds/hexapods/tools/hexapod_sim.py --gait all --svg builds/hexapods/docs/hexapod.svg
python3 builds/hexapods/tools/hexapod_sim.py --ik LF 200 160 -90          # one foot target
python3 builds/hexapods/tools/hexapod_sim.py --gait tripod --com 0 20 --mass 2.3
python3 builds/hexapods/tools/hexapod_sim.py --gait all --json            # machine-readable
pytest builds/hexapods/tests/test_hexapods.py
```

Exit code 0 means every simulated gait kept a positive margin with no IK failure and no torque
FAIL, and the pre-flight, if requested, found no FAIL. `--min-margin 20` demands more than
20 mm of margin.

## Model limits

- Kinematics and statics only: no dynamics, foot impacts, slip, servo compliance or gear
  backlash. A positive static margin is necessary for a slow walk, not sufficient for a fast
  one.
- Flat ground, constant body height, straight-line walking.
- Load sharing is exact with three feet down. With four to six it is a minimum-norm estimate,
  since the real split depends on leg compliance.
- Femur and tibia torques are static holding torques from a vertical foot force. Swing-leg
  inertia and acceleration loads are not modeled.
- The electrical model sums spec-sheet currents; it is not a circuit simulation. BenchTwin,
  running the real sketch, is the next check, and the inline meter on the real robot is the
  final one.
