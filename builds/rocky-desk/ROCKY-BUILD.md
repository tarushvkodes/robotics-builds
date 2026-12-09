# Rocky — Expressive AI Desk Companion Build Guide

> **Hardware Status (Honest):** **Planned / Design-Ready.** Nothing in `bom.csv` has been ordered, physically assembled, or bench-tested yet. Vendor prices and lead times are reference estimates, not stock guarantees. All firmware kinematics (`firmware/rocky_eyes.h`) and host voice/cost tooling (`host/rocky_brain.py`) are verified in software on the host first.

Inspired by Casey G's AI desk robot (`@casey.aicreates`), Rocky is the **lowest-cost ($86.92 whole-spool standalone / $71.92 hardware-only if sharing PLA+)** and **fastest-to-finish (3-day breadboard-to-enclosure)** build in the robotics portfolio.

---

## 1. Design Philosophy: The "Raven R" Expressiveness Lesson

Across the broader portfolio (`SO-101` arms `$348.18`, `AmazingHand` `$171.82` whole-spool / `$99` Seeed kit, `Stringman` `$631.05`), Rocky sits in a different category on purpose. As Peter Pongó's *"Raven R"* Blender animation and Casey G's breadboard demo both show:

- **A screen face plus intentional head language is the cheapest expressiveness in robotics.** You do not need a 12-servo actuator budget to make a desktop robot feel alive; you need readable eyes, responsive head motion, and a voice loop.
- **Eye saccades lead head motion.** In `firmware/rocky_eyes.h`, normalized pupils snap quickly (`18 rad/s`) toward a look target while the 2-DOF pan/tilt neck settles smoothly behind them using an exact critically-damped (`zeta = 1.0`) slew-clamped controller — zero overshoot on step commands from rest, zero servo jitter (mid-slew target reversals with non-zero initial velocity stay smoothly bounded within the configured angle limits).
- **Transferable voice/personality brain.** The host brain (`host/rocky_brain.py`) serializes a crisp, stateless JSON protocol (`rocky.head.v1`) to stdout today, with USB serial / WebSocket transport and the ESP32-S3 consumer sketch planned for Day 3 hardware integration. The exact same voice stack (cloud or fully local) can later sit on top of `XLeRobot`, `SO-101`, or a hexapod without rewriting the intent layer.

---

## 2. System Architecture

```text
+---------------------------------------------------------------+
| Host PC / Mac (Python 3.11+ stdlib: host/rocky_brain.py)      |
|  - Wake word + STT -> Intent Router + LLM -> TTS              |
|  - Camera MJPEG viewer (from ESP32-CAM over local Wi-Fi)      |
|  - Serializes `rocky.head.v1` JSON frames (stdout today;      |
|    USB Serial / WS transport planned for Day 3 bring-up)      |
+------------------------------+--------------------------------+
                               | Planned Day 3: USB-C Serial (115200+) or WS
                               v
+---------------------------------------------------------------+
| ESP32-S3-DevKitC-1 N16R8 (16 MB Flash, 8 MB Octal PSRAM)      |
|  - Runs `firmware/rocky_eyes.h` (critically-damped pan/tilt   |
|    + 6-state eye animator with natural blinking)              |
|  - SPI  -> 1.69" ST7789V2 IPS eye face (240x280, 3.3V)        |
|  - I2S0 -> INMP441 MEMS microphone (3.3V ONLY!)               |
|  - I2S1 -> MAX98357A 3W Class-D amp (5V rail) -> 4-ohm spkr   |
|  - PWM  -> 2x MG90S pan/tilt neck servos (external 5V rail)   |
+---------------------------------------------------------------+

+---------------------------------------------------------------+
| ESP32-CAM (OV2640, flashed via -MB USB programmer base)       |
|  - Dedicated Wi-Fi MJPEG stream to host dashboard             |
|  - Powered from shared external 5V 3A rail (common GND)       |
+---------------------------------------------------------------+
```

**Why keep the camera on a separate ESP32-CAM?**
Wiring a bare 24-pin DVP OV2640 directly onto an ESP32-S3-DevKitC-1 consumes 16 GPIOs and fights with SPI display + dual I2S audio + Octal PSRAM (`GPIO35/36/37`). A $9.99 ESP32-CAM-OV2640-MB isolates vision onto its own Wi-Fi MJPEG stream with zero pin contention and keeps Day-1 breadboard wiring clean.

---

## 3. Bill of Materials & Cost Summary

Full RFC-4180 BOM lives in [`bom.csv`](bom.csv) (every part currently `status=not_ordered`).

| Subsystem | Key Parts | Line Cost (USD) |
|---|---|---:|
| Compute | ESP32-S3-DevKitC-1 N16R8 (16 MB Flash / 8 MB PSRAM) | $10.99 |
| Face Display | 1.69" 240x280 ST7789V2 IPS SPI LCD (optional $4 SSD1306 OLED fallback) | $7.99 |
| Audio In / Out | INMP441 I2S mic + MAX98357A 3W I2S amp + 4-ohm 3W enclosed speaker | $11.98 |
| Pan / Tilt Neck | 2x MG90S metal-gear micro servos + 2-DOF pan/tilt bracket + M2 kit | $13.99 |
| Vision | ESP32-CAM (OV2640) + ESP32-CAM-MB CH340 USB programmer base | $9.99 |
| Power & Proto | 830-pt breadboard + Dupont jumpers + 5V 3A USB-C PSU + 5.1 kΩ Rd CC1/CC2 sink breakout + 470 uF cap | $16.98 |
| Printed Shell | PLA+ filament (1 kg full spool checkout; ~200 g used for head shell + base) | $15.00 |
| **Total** | **11 BOM lines (exact penny sum of `bom.csv`, whole-spool standalone)** | **$86.92** |

*Shared-spool note:* Hardware-only parts total **$71.92** if you share an existing 1 kg PLA+ spool from the SO-101 or AmazingHand builds (~200 g used ≈ $3.00 of filament).

---

## 4. Reference Pinout & Hardware Traps

### ESP32-S3-DevKitC-1 (N16R8) Safe GPIO Map

Avoids boot strapping pins (`GPIO0`, `GPIO3`, `GPIO45`, `GPIO46`), native USB (`GPIO19`, `GPIO20`), and **Octal PSRAM reserved pins (`GPIO35`, `GPIO36`, `GPIO37`)**:

| Peripheral | Signal | ESP32-S3 GPIO | Power Rail | Notes |
|---|---|---:|---|---|
| ST7789V2 IPS (SPI) | `SCLK` / `MOSI` / `CS` | `12` / `11` / `10` | `3.3V` | 4-wire hardware SPI |
| ST7789V2 IPS (SPI) | `DC` / `RST` / `BLK` | `9` / `14` / `13` | `3.3V` | PWM backlight optional on `GPIO13` |
| INMP441 Mic (I2S0) | `SCK` / `WS` / `SD` | `4` / `5` / `6` | **`3.3V ONLY`** | Tie `L/R` to `GND` (left mono) |
| MAX98357A Amp (I2S1) | `BCLK` / `LRC` / `DIN` | `15` / `16` / `17` | `5V` (ext rail) | Leave `GAIN` floating (9 dB default) |
| Pan Servo (`MG90S`) | `PWM` (50 Hz LEDC) | `1` | `5V` (ext rail) | Clamped `[-60°, +60°]` in firmware |
| Tilt Servo (`MG90S`) | `PWM` (50 Hz LEDC) | `2` | `5V` (ext rail) | Clamped `[-25°, +35°]` in firmware |

### Critical Hardware Traps (Read Before Powering On)

1. **INMP441 5V Kill Trap:** The INMP441 MEMS microphone is strictly **3.3V**. Touching it to the 5V servo/amp rail kills the IC permanently. Also never leave `L/R` floating — tie it to `GND`.
2. **ESP32-S3 Octal PSRAM Pin Trap:** On N16R8 modules, `GPIO35`, `GPIO36`, and `GPIO37` are internally bonded to Octal PSRAM. Never assign SPI, I2S, or servo PWM to them.
3. **Servo Brownout Reset, USB-C Sink CC Pull-Down, & 5V Rail Peak Budget Trap:** The `ROCKY-10` USB-C 5 V rail breakout **MUST include `5.1 kΩ` Rd pull-down resistors on `CC1` and `CC2`** (or be fed via a USB-A-to-C cable) — a bare 2-pin USB-C breakout without Rd causes spec-compliant USB-C power sources to keep VBUS off (`0 V`). Never power `MG90S` servos or `MAX98357A` from the ESP32's 3.3V pin or a 500 mA laptop USB port. Feed servos, amp, and ESP32-CAM from the external **5V rail**, tie all **GNDs together**, and place a **470 uF–1000 uF (16V+) electrolytic capacitor** across 5V/GND right next to the servos (observe polarity!). Note the itemized 5V peak budget below: while typical active operation draws `~1.5–2.2 A` (within the BOM's `5V 3A` brick), a worst-case simultaneous surge (both `MG90S` servos stalling during full-volume audio + Wi-Fi TX) can reach **`~3.1–3.8 A`**, so upgrade to a `5V 4–5A` supply (or give the servos a dedicated 5V feed) if you expect sustained loud simultaneous slews.
4. **Servo Pre-Centering Trap:** Command both `MG90S` servos to `0°` (`1500 us` PWM) **before** screwing the servo horns into the pan/tilt bracket. Bolting horns off-center drives the servo into mechanical hard stops and strips gears.
5. **ESP32-CAM Programmer Trap:** A bare AI-Thinker ESP32-CAM has no USB-to-serial chip. Buy the bundle with the **ESP32-CAM-MB** CH340 USB programmer base, and confirm the board gets clean 5V >=2A power during Wi-Fi streaming.
6. **MAX98357A Bridge-Tied Load Trap:** Neither speaker terminal (`SPK+`, `SPK-`) is ground. Never short either speaker wire to `GND`.

### Itemized 5V Rail Current Budget (Planning Estimate)

| Load on 5V Rail | Typical Active | Worst-Case Simultaneous Peak |
|---|---:|---:|
| ESP32-S3-DevKitC-1 (Wi-Fi active) | ~0.25 A | ~0.40 A |
| ST7789V2 1.69" IPS display + backlight | ~0.06 A | ~0.10 A |
| ESP32-CAM OV2640 (Wi-Fi MJPEG stream) | ~0.25 A | ~0.45 A |
| MAX98357A + 4-ohm 3W speaker | ~0.30 A | ~0.70 A |
| 2× MG90S micro servos (slewing vs locked stall) | ~0.60–1.30 A | ~1.50–2.10 A |
| **Total 5V Rail** | **~1.5–2.2 A** | **~3.1–3.8 A** |

`ROCKY-10`'s `5V 3A` adapter covers normal interleaved speech + gentle slews with the `470–1000 uF` bulk capacitor, while a `5V 4–5A` adapter (or separate 5V servo feed) gives full stall margin.

---

## 5. Build Roadmap: Day 1 Breadboard → Day 3 Desk Enclosure

### Day 0 — Software Pre-Flight ($0, Before Ordering)
- Compile and unit-test `firmware/rocky_eyes.h` on your host machine (`clang++ -std=c++17 -Wall -Wextra -Werror`) to verify slew clamping, pan/tilt bounds, natural blink cadence, and sleep eyelid closure.
- Run `host/rocky_brain.py --demo` and `--cost` to verify all voice intents, sleep gating, JSON frames, and monthly API cost projections.
- Optionally pre-flight the breadboard wiring in BenchTwin before applying live 5V power.

### Day 1 — Breadboard Face & Pan/Tilt Neck
1. Seat the `ESP32-S3-DevKitC-1` across the outer rail (or bridged pair of breadboards — its 25.4 mm width leaves only one pin column exposed on one side of a single 830-pt board).
2. Wire the external 5V 3A supply rail + `470 uF` cap + shared `GND` bus. Verify rail voltage with a multimeter before connecting any boards.
3. Connect the `ST7789V2` IPS screen to `3.3V` and SPI pins; render two animated eyes driven by `rocky::RockyHeadController`.
4. Pre-center both `MG90S` servos at `1500 us` (`0°`), assemble the pan/tilt bracket, and test `look left` (`-45°`), `look right` (`+45°`), `look up` (`+25°`), `look down` (`-20°`), `center` (`0°/0°`), and `go to sleep` (`0°/-20°`, eyelids closed).

### Day 2 — Voice I/O & Vision Stream
1. Wire `INMP441` strictly to `3.3V` (`L/R -> GND`) with short (`<=15 cm`) I2S jumpers; confirm clean 16 kHz PCM capture.
2. Wire `MAX98357A` to the external `5V` rail + `4-ohm 3W` speaker; verify spoken TTS playback without servo/Wi-Fi brownout.
3. Flash `ESP32-CAM` using the `-MB` USB programmer base with standard MJPEG camera-server firmware, connect to local Wi-Fi, and open the live feed alongside the host control panel.

### Day 3 — End-to-End Voice Loop & Printed Desk Enclosure
1. Implement the Day 3 USB serial (or WebSocket) transport bridge + ESP32-S3 consumer sketch so `host/rocky_brain.py`'s `rocky.head.v1` JSON frames drive `rocky::RockyHeadController` live in response to voice transcripts.
2. Verify all 7 documented voice commands (`look left`, `look right`, `look up`, `look down`, `center`, `go to sleep`, `wake up`) plus safe unknown-command handling.
3. **Print the desk enclosure (PLA+):**
   - **Head shell:** Keep total moving head mass **under 85 g** (2 perimeters, 10–15% gyroid infill, 0.2 mm layers, 0.4 mm nozzle) so the `MG90S` tilt servo runs cool and jitter-free. Include a front bezel window for the 1.69" IPS display, a pinhole port for the OV2640 lens, and a rear grille for the 40x28 mm speaker + INMP441 mic port.
   - **Weighted desk base:** Print with 3–4 walls and optional M6 nuts/washers or pennies glued in the base cavity so pan slews (`180 deg/s` max) never rock the enclosure on the desk.
4. **Next phase (Full Body):** Once the Day 3 `rocky.head.v1` firmware consumer is wired, mounting Rocky's head on a printed desktop torso or an `XLeRobot` mobile cart requires zero changes to the host voice brain.

---

## 6. Monthly Operating Cost: ~$2.25/mo Cloud vs $0.00/mo Local

Baseline workload: **30 voice interactions/day x 30 days = 900 interactions/month** (6 s user speech, 400 input / 80 output LLM tokens, 10% camera vision snaps at ~800 tokens, 120-character spoken reply). Reproducible via `python3 builds/rocky-desk/host/rocky_brain.py --cost`.

| Layer | Cloud API Stack (Casey G Benchmark) | Fully Local Stack (Whisper + Gemma + XTTS) |
|---|---|---|
| **Speech-to-Text (STT)** | `$0.54/mo` (`$0.006/min` x 90 min) | `$0.00/mo` (Whisper local) |
| **LLM Reasoning** | `$0.10/mo` (`$0.15/1M` in, `$0.60/1M` out) | `$0.00/mo` (Gemma local) |
| **Vision Frames (10% turns)** | `$0.01/mo` (90 frames x 800 tok) | `$0.00/mo` (Gemma vision local) |
| **Text-to-Speech (TTS)** | `$1.62/mo` (`$15.00/1M` chars x 108k chars) | `$0.00/mo` (XTTS / Piper local) |
| **Total Monthly API Cost** | **`$2.27/mo`** (`$2.26/mo` audio-only) | **`$0.00/mo`** (local compute only) |

### Engineering Takeaways
- **TTS is ~71% of the cloud bill**, STT is ~24%, and the LLM brain + occasional camera snapshots are under 5%.
- **Hybrid shortcut:** Keeping cloud STT + LLM while swapping TTS to local Piper/Kokoro/XTTS drops the cloud bill to **~$0.65/month**.
- **Fully local stack (`$0.00/mo`):** Mirrors the local voice layer from the talking hexapod (`Whisper` hears, `Gemma` thinks and sees, `XTTS` speaks) on a MacBook with Apple Silicon or a desktop GPU (~12 GB VRAM, e.g., RTX 3060) — zero subscriptions, full privacy, slightly higher local fan/power draw.

---

## 7. Local Verification Commands

Run from repository root:

```bash
# 1. Run scripted voice-command + ASCII preview + JSON frame demo
python3 builds/rocky-desk/host/rocky_brain.py --demo

# 2. Reproduce ~$2.25/mo cloud vs $0.00/mo local cost breakdown
python3 builds/rocky-desk/host/rocky_brain.py --cost --interactions-per-day 30

# 3. Run full test suite (Python intents, cost model, BOM sum, + real C++17 host compile test)
pytest builds/rocky-desk/tests/test_rocky.py

# 4. Lint Python code
ruff check builds/rocky-desk
```
