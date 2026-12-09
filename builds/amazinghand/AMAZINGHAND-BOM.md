# AmazingHand Bill of Materials & Sourcing Analysis

> **Build Status (Honest Hardware Snapshot):** Fully priced Dec 5, 2026 (unified to whole-spool vendor checkout pricing). **Nothing has been ordered, purchased, or physically assembled yet.** This is **Build #3** — queued behind the SO-101 leader/follower arms (Build #1) and Stringman (Build #2), since the hand mounts onto the SO-101 wrist and sequentially reuses its Waveshare driver board and 5 V power supply. No vendor stock guarantees are implied; verify live availability and shipping windows before checkout.

---

## 1. Platform Summary

| Specification | Value |
| --- | --- |
| **Upstream Project** | [Pollen Robotics — AmazingHand](https://github.com/pollen-robotics/AmazingHand) |
| **Licenses** | Code: Apache 2.0 · Hardware / CAD: CC BY 4.0 |
| **Degrees of Freedom** | 8-DOF (4 fingers × 2 coupled in-palm servos via parallel linkage) |
| **Actuators** | 8× Feetech `SCS0009` single-axis (`C001`) micro serial-bus servos inside palm |
| **Target Mass** | ~400 g (no motors inside the fingers) |
| **Arm Interface** | Community SO-ARM wrist interface onto SO-101 follower wrist (replaces stock Reachy 2 wrist) |
| **1-Hand Self-Sourced (Whole-Spool Checkout)** | **$171.82** exact ([`bom.csv`](bom.csv); **$133.49** mass-prorated parts basis) |
| **Pair Self-Sourced (Whole-Spool Checkout)** | **$286.76** exact ([`bom_pair.csv`](bom_pair.csv); **$253.09** mass-prorated parts basis) |
| **Pair with 3rd Driver Board (Sequential PSU)** | **$297.36** (adds optional 3rd `WS-25514` board `$10.60`, sitting inside `$285–$305`; full simultaneous dual-arm + dual-hand baseline adds two dedicated 5 V/5 A PSUs — 1 per hand — `+$30.60` = **$317.36**, or `+$20.60` = **$307.36** only as a bench-verified single-brick downgrade below `~4.0 A`) |
| **Alternative Benchmark** | **$99.00** Seeed Studio complete right-hand kit (decision still open) |

---

## 2. Four Critical Hardware Traps (Read Before Ordering)

1. **Trap #1 — Single-Axis `SCS0009-C001` ONLY (NEVER Dual-Axis `C013`):**
   Multi-variant Feetech listings sell both standard single-axis (`C001`) and dual-axis (`C013`) SCS0009 servos. AmazingHand palm pockets and servo horns require **single-axis `C001` only**. Seeed Studio's `$9.00` SCS0009 listing is sold explicitly for AmazingHand and eliminates variant guesswork.
2. **Trap #2 — 6 V-Class Servo (`4.0–7.4 V`, Rated `5.0 V`) — NEVER `12 V` Rail:**
   Unlike 12 V STS3215-C047 servos, the SCS0009 is strictly a **6 V-class servo (`4.0–7.4 V` operating range, `5.0 V` nominal)**. Connecting a `12 V` supply immediately destroys the servo control PCB. Always verify `5.0 V` on the Waveshare power terminal with a multimeter before plugging in a hand.
3. **Trap #3 — Non-Colliding Servo IDs (Dual Hands & SO-101 Bus):**
   Every Feetech servo ships from the factory at ID `1`. Program each servo **one at a time** before palm assembly:
   - Right hand: **IDs `1..8`** (`index: 1,2`, `middle: 3,4`, `ring: 5,6`, `thumb: 7,8`)
   - Left hand: **IDs `9..16`** (`index: 9,10`, `middle: 11,12`, `ring: 13,14`, `thumb: 15,16`)
   - Never share a physical bus between right hand (`1..8`) and left hand (`1..8`), or between AmazingHand (`1..8`) and SO-101 STS3215 servos (`1..6`) without non-overlapping IDs and protocol separation.
4. **Trap #4 — RS Online Out of Stock on `igus` Bushings:**
   RS Online has been out of stock on the `igus iglidur GFM-0608-04` flanged bushings (6 mm ID × 8 mm OD × 4 mm L). Source directly from **igus (`igus.com`)** or **AliExpress** instead.

---

## 3. One-Hand Self-Sourced BOM — Exact `$171.82` Whole-Spool Checkout (`bom.csv`)

Control electronics and power carry over sequentially from the SO-101 build (`status = reused_from_so101`, `$0.00` line items). Filament lines are budgeted as full 1 kg vendor spools (no fictional fractional checkout rows); the mass-prorated parts basis (~180 g PLA+ `$2.70` + ~70 g TPE `$1.96` = `$4.66` vs `$42.99` full spools) is **`$133.49`**. Machine-readable RFC-4180 CSV lives in [`bom.csv`](bom.csv).

| ID | Category | Item | Part Number | Qty | Unit (USD) | Line (USD) | Vendor | Status |
| --- | --- | --- | --- | ---: | ---: | ---: | --- | --- |
| `ah-servo-scs0009` | actuators | Feetech SCS0009 Micro Serial Bus Servo (single-axis, 2/finger) | `SCS0009-C001` | 8 | $9.00 | **$72.00** | Seeed Studio | `not_ordered` |
| `ah-balljoint-m2-l19` | linkage | M2 L19 Ball-Joint Rod Ends (10-pack; 16 needed, 4 spares) | `M2-L19-10PK` | 2 | $13.19 | **$26.38** | Amazon | `not_ordered` |
| `ah-bushing-igus-gfm0608` | bearings | igus iglidur GFM-0608-04 Flanged Sleeve Bushings (6×8×4 mm) | `GFM-0608-04` | 8 | $1.20 | **$9.60** | igus Direct / AliExpress | `not_ordered` |
| `ah-rod-m2-threaded` | linkage | M2 × 250 mm 304 SS Threaded Rod (5-pack, cut for 8 pushrods) | `M2-250-304SS-5PK` | 1 | $3.34 | **$3.34** | Amazon | `not_ordered` |
| `ah-pins-d2x10` | linkage | D2 × 10 mm 304 SS Dowel Pivot Pins (25-pack; 8 needed) | `DIN6325-2x10-25PK` | 1 | $1.75 | **$1.75** | AliExpress | `not_ordered` |
| `ah-pins-d2x16` | linkage | D2 × 16 mm 304 SS Dowel Pivot Pins (25-pack; 8 needed) | `DIN6325-2x16-25PK` | 1 | $1.85 | **$1.85** | AliExpress | `not_ordered` |
| `ah-fasteners-m2-m3` | fasteners | M2 / M2.5 / M3 Socket-Head Screws, Locknuts & Washers Kit | `M2-M3-SHCS-KIT` | 1 | $6.95 | **$6.95** | Amazon | `not_ordered` |
| `ah-bus-cables-3pin` | wiring | Feetech 3-Pin Micro Serial Bus Daisy-Chain & Wrist Harness | `FEETECH-3P-SCS-SET` | 1 | $4.96 | **$4.96** | Seeed Studio / AliExpress | `not_ordered` |
| `ah-wrist-mount-hw` | fasteners | SO-ARM Wrist Flange Mounting Bolts, Locknuts & Spacers | `SOARM-WRIST-HW` | 1 | $2.00 | **$2.00** | Amazon | `not_ordered` |
| `ah-filament-pla` | filament | PLA+ Filament 1.75 mm (1 kg spool; ~180 g/hand rigid shells) | `PLA-PLUS-1KG` | 1 | $15.00 | **$15.00** | US Retail (eSUN / Elegoo) | `not_ordered` |
| `ah-filament-tpe` | filament | Flexible TPE 83A / Filaflex 82A (1 kg spool; ~70 g/hand shells) | `ESUN-TPE-83A-1KG` | 1 | $27.99 | **$27.99** | Amazon | `not_ordered` |
| `ah-driver-waveshare-carryover` | electronics | Waveshare Serial Bus Servo Driver Board (SO-101 carry-over) | `WS-25514` | 1 | $0.00 | **$0.00** | Waveshare (Carry-over) | `reused_from_so101` |
| `ah-psu-5v-carryover` | power | 5 V 5 A DC Power Supply (SO-101 carry-over) | `PSU-5V-5A-5521` | 1 | $0.00 | **$0.00** | Amazon (Carry-over) | `reused_from_so101` |
| **TOTAL (1-Hand Whole-Spool Checkout)** | | | | | | **$171.82** | | |

### Bucket Verification

- **Servos:** `$72.00` (`41.9%` of `$171.82` checkout; `53.9%` of `$133.49` parts basis)
- **M2 L19 ball-joint rod ends:** `$26.38` (`2 × 10-pack` for 16 needed — pack-pricing tax)
- **Threaded rod + pivot pins + igus bushings:** `$3.34 + $1.75 + $1.85 + $9.60 = $16.54`
- **Screws & washers:** `$6.95` (`~$7`)
- **Bus cables & SO-ARM wrist hardware:** `$4.96 + $2.00 = $6.96`
- **Whole-spool filament checkout (1 kg PLA+ + 1 kg TPE 83A):** `$15.00 + $27.99 = $42.99` *(mass actually consumed for 1 hand: ~180 g PLA+ + ~70 g TPE = `$4.66` prorated, leaving ~820 g PLA+ for Rocky and ~930 g TPE for a second hand / `hand1`)*
- **Carry-over control + 5 V power (sequential reuse from SO-101):** `$0.00` (`+$20.60` standalone = `$192.42`)

### Optional Simultaneous Dual-Bus Add-On (Not Included in `$171.82` Base)

Because 2-arm SO-101 teleop already occupies both SO-101 driver boards and both SO-101 `5 V / 5 A` power supplies, simultaneous arm + hand operation requires **both** a 3rd driver board and dedicated hand power (**`+$20.60` total** -> **`$192.42`** for 1 hand with 1× `PSU-5V-5A-5521`; **`+$30.60` total** -> **`$317.36`** recommended baseline for a 16-servo pair with 2× `PSU-5V-5A-5521` — one per hand on separate split `V+` rails with shared common `GND`, never tied together in parallel — or a single regulated `5 V / 10 A+` rail):

| Optional Item | Est. Cost | Purpose |
| --- | ---: | --- |
| 3rd Waveshare Serial Bus Servo Driver Board (`WS-25514`) | $10.60 | Run SO-101 STS bus and AmazingHand SCS bus concurrently over two USB ports without swapping cables |
| Dedicated 5 V / 5 A DC Power Adapter (`PSU-5V-5A-5521`) | $10.00 ea | Independent 5 V rail for simultaneous 2-arm + hand operation: **1× (`$10.00`)** for 1 hand (`8× SCS0009`); **2× (`$20.00`, one per hand on split `V+` rails + shared common `GND`, never paralleled)** or a regulated `5 V / 10 A+` rail for a dual-hand pair (`16× SCS0009`) |
| Split-Rail `5.5×2.1 mm` Barrel-to-Screw-Terminal `V+` Injection Pigtail + Common-`GND` Block (bench wiring stock; pair 2-PSU topology) | ~$2–$5 *(bench stock, not in `$317.36` PSU+board tally)* | Injects PSU #2 `V+` directly into the left-hand chain (IDs `9..16`) with board-side `V+` opened/depinned and `GND` tied common to `WS-25514` so the two `5 V / 5 A` bricks never back-feed each other (or add a 4th `WS-25514` at `$10.60` for fully independent dual-USB per-hand wiring) |

> **16× SCS0009 Pair Current Budget & Split-Rail Safety:** At fixed load torque, DC motor current scales with torque (`I ≈ τ/Kt`), so each `SCS0009` draws roughly **`~0.4 A` rated** at both `5 V` and `6 V` while stall current scales resistively (`I ≈ V/R`) from `~1.0 A` @ `6 V` to `~0.83 A` @ `5 V`. One hand (`8× SCS0009`) totals **`~3.2 A` rated** / `~6.7 A` all-stall @ `5 V` (inside one `5 V / 5 A` brick's `4.0 A` 80% continuous budget), whereas a dual-hand pair (`16× SCS0009`) totals **`~6.4 A` rated** / `~13.3 A` all-stall @ `5 V` — exceeding a single `5 A` brick. Budget **two `5 V / 5 A` PSUs (1 per hand on separate split `V+` rails with shared common `GND` — NEVER tied in parallel / no back-feed; verify `V+` open-circuit continuity and `0.0 V` single-brick isolation per `BUILD_GUIDE.md` Section 5 before power-on; `+$30.60` -> `$317.36`)** or a regulated **`5 V / 10 A+`** rail (note: `WS-25514` DC barrel/trace continuous current capacity is unmeasured — bench-verify or distribute `V+` externally); only downgrade to a single `5 V / 5 A` brick (`+$20.60` -> `$307.36`) if inline bench ammeter testing confirms sustained dual-hand draw stays under `~4.0 A`.

---

## 4. Pair Self-Sourced BOM (`$286.76` Whole-Spool Checkout / `$253.09` Prorated Parts Basis)

Building both left and right hands amortizes both the multi-pack hardware items (threaded rod pack `$3.34`, `D2×10` pin pack `$1.75`, `D2×16` pin pack `$1.85`, M2/M2.5/M3 screw/washer assortment `$6.95` — saving `$13.89`) AND both 1 kg filament spools (`$42.99` covers both hands cleanly, saving `$42.99` versus two separate spool purchases). Full line-by-line CSV is in [`bom_pair.csv`](bom_pair.csv).

| Cost Layer | Amount (USD) | Notes |
| --- | ---: | --- |
| **Pair Whole-Spool Checkout (`bom_pair.csv`)** | **$286.76** | 16× SCS0009 (`$144.00`), 4× M2 L19 10-packs (`$52.76`), 16× igus (`$19.20`), shared rods/pins/fasteners (`$13.89`), 2× cables/wrist hw (`$13.92`), 1 kg PLA+ (`$15.00`), 1 kg TPE 83A (`$27.99`) |
| *For reference: mass-prorated parts basis (~360 g PLA+ + ~140 g TPE)* | *$253.09* | *Replaces `$42.99` full spools with `$9.32` consumed plastic mass (`$286.76 − $42.99 + $9.32`, not a vendor checkout total)* |
| Add optional 3rd Waveshare driver board (`WS-25514`) | `+$10.60` | Eliminates USB cable swapping between LeRobot (STS) and AmazingHand (SCS) |
| **Pair Cash-Out (with 3rd driver board, sequential 5 V PSU)** | **$297.36** | Sits squarely in the **$285–$305** budget band |
| **Pair Full Simultaneous Baseline (3rd `WS-25514` `+$10.60` + 2× `5 V / 5 A` `PSU-5V-5A-5521` `+$20.00` = `+$30.60`)** | **$317.36** | Independent USB bus + one dedicated `5 V / 5 A` rail per hand on separate split `V+` rails with shared common `GND` (never parallel brick outputs; open board-side `V+` on left chain + inline injection pigtail; covers `~6.4 A` rated pair draw; or swap both bricks for a single `5 V / 10 A+` rail with bench-verified board input current). *Bench-verified single-PSU downgrade (`+$20.60`): **`$307.36`** only if measured dual-hand draw stays `< 4.0 A`.* |

---

## 5. Side-by-Side Comparison: Self-Sourced vs. Seeed `$99` Complete Kit

> **Decision Status: OPEN.** Both paths are fully priced below; no order has been placed.

| Dimension | Self-Sourced (1 Hand, Whole-Spool) | Self-Sourced (Pair, Whole-Spool) | Seeed Studio Complete Right-Hand Kit |
| --- | --- | --- | --- |
| **Cost (USD)** | **$171.82** checkout (`$133.49` parts) | **$286.76** checkout (`$297.36` w/ 3rd board; `$317.36` pair simultaneous w/ 2 PSUs, or `$307.36` 1-PSU bench-verified) | **$99.00** (+ shipping/tax) |
| **8× SCS0009-C001 Servos** | Included (`$72.00`, Seeed) | 16× Included (`$144.00`, Seeed) | Included |
| **Driver Board & PSU** | `$0` SO-101 carry-over (`+$10.60` opt. 3rd board; `+$10.00` ded. 5 V PSU) | `$0` SO-101 carry-over (`+$10.60` opt. 3rd board; `+$20.00` for 2× ded. 5 V/5 A PSUs, or `+$10.00` 1-PSU bench-verified) | **Included** (XIAO-compatible driver PCBA + **12 V / 3 A** 5.5×2.5 mm adapter — onboard-regulated for Seeed PCBA ONLY; **NEVER** plug into Waveshare `WS-25514` or SO-101/AmazingHand 5 V servo bus!) |
| **Structure Material** | Self-printed PLA+ (custom colors) | Self-printed PLA+ (custom colors) | Pre-printed ABS structure included |
| **Flexible Soft Finger Shells** | **Self-printed Filaflex 82A / eSUN TPE 83A** | **Self-printed Filaflex 82A / eSUN TPE 83A** | Standard kit shells (verify hardness/material per batch) |
| **SO-ARM Wrist Interface** | Print community SO-ARM STL directly | Print L+R community SO-ARM STLs | Must still print SO-ARM wrist mount separately |
| **Left + Right Support** | Full control (mirrored palm STL) | Both hands in one order | `$99` kit is right-hand; check left-hand kit SKU if buying pair |
| **Hardware Sourcing Effort** | 4 vendors (Seeed, Amazon, igus/AliExpress) | 4 vendors; amortizes hardware packs | Single SKU, zero rod-end pack tax |

### Honest Takeaway

- **For 1 right hand purely on cost:** Seeed's **$99 complete kit undercuts self-sourcing ($171.82 whole-spool / $133.49 parts basis) by $72.82 checkout ($34.49 parts basis)** AND includes its own XIAO-compatible servo driver PCBA + **12 V / 3 A** (5.5×2.5 mm) power adapter — effectively eliminating the M2 L19 pack-pricing tax, the full-spool outlay, and the need for a 3rd Waveshare board. **Safety warning:** label the kit's 12 V / 3 A brick immediately and NEVER plug it into the SO-101 Waveshare `WS-25514` board or directly onto a 5 V SCS0009 / 7.4 V STS3215 bus (the kit's Seeed PCBA regulates 12 V down onboard; Waveshare `WS-25514` passes input barrel voltage straight to the servo rail).
- **When self-sourcing still wins:** If you want self-printed flexible **Filaflex 82A / eSUN TPE 83A** shells, custom colorways matching your SO-101 arm prints, direct integration of the community **SO-ARM wrist mount**, or spare M2/pin/bushing stock shared with a left/right pair.
- **Hybrid option worth noting:** Buying the `$99` Seeed right-hand kit and printing only the community SO-ARM wrist mount + custom TPE 83A soft shells locally gives the lowest single-hand cash outlay while keeping the compliant shells and wrist fit.

---

## 6. Recommended Ordering Sequence (Once SO-101 Arms Are Built)

1. **Longest lead-time items first (~10–14 days):**
   - `8×` (or `16×`) Feetech `SCS0009-C001` from Seeed Studio (or `$99` Seeed kit if taking kit route)
   - `8×` (or `16×`) `igus GFM-0608-04` bushings from igus direct or AliExpress (skip RS Online — OOS)
   - `D2×10 mm` & `D2×16 mm` stainless dowel pins + 3-pin Feetech bus harness set (AliExpress / Seeed)
2. **Fast domestic items (~3 days):**
   - `2×` (or `4×`) Amazon M2 L19 10-pack ball-joint rod ends
   - M2×250 mm 304 stainless threaded rod 5-pack + M2/M2.5/M3 screw/locknut/washer kit
   - Full eSUN TPE 83A (or Filaflex 82A) spool + 2nd PLA+ spool (when ready to print)
