# AmazingHand Bill of Materials & Sourcing Analysis

> **Build Status (Honest Hardware Snapshot):** Fully priced Dec 5, 2026. **Nothing has been ordered, purchased, or physically assembled yet.** This is **Build #2** — queued directly behind the SO-101 leader/follower arms, since the hand mounts onto the SO-101 wrist and reuses its Waveshare driver board and 5 V power supply. No vendor stock guarantees are implied; verify live availability and shipping windows before checkout.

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
| **1-Hand Self-Sourced (Carry-over)** | **$134.39** exact ([`bom.csv`](bom.csv)) |
| **Pair Self-Sourced (Parts Basis)** | **$254.89** exact ([`bom_pair.csv`](bom_pair.csv)) |
| **Pair Honest Cash-Out** | **$285–$305** (full TPE spool `$27.99` + 2nd PLA+ spool, +/- optional 3rd Waveshare board) |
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

## 3. One-Hand Self-Sourced BOM — Exact `$134.39` (`bom.csv`)

Control electronics and power carry straight over from the SO-101 build (`status = reused_from_so101`, `$0.00` line items). Machine-readable RFC-4180 CSV lives in [`bom.csv`](bom.csv).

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
| `ah-filament-pla-prorated` | filament | PLA+ Rigid Filament (~180 g/hand prorated @ $20/kg) | `PLA-PLUS-1KG-PRORATED` | 0.18 | $20.00 | **$3.60** | eSUN / Bambu | `not_ordered` |
| `ah-filament-tpe-prorated` | filament | Flexible TPE 83A / Filaflex 82A Soft Shells (~70 g/hand prorated) | `ESUN-TPE-83A-PRORATED` | 0.07 | $28.00 | **$1.96** | Amazon | `not_ordered` |
| `ah-driver-waveshare-carryover` | electronics | Waveshare Serial Bus Servo Driver Board (SO-101 carry-over) | `WS-BUS-SERVO-ADAPTER-A` | 1 | $0.00 | **$0.00** | Waveshare (Carry-over) | `reused_from_so101` |
| `ah-psu-5v-carryover` | power | 5 V Regulated DC Power Supply (SO-101 carry-over) | `PSU-5V-3A-DC` | 1 | $0.00 | **$0.00** | Amazon (Carry-over) | `reused_from_so101` |
| **TOTAL (1-Hand Carry-Over)** | | | | | | **$134.39** | | |

### Bucket Verification (Matches Dec 5 Priced Summary)

- **Servos:** `$72.00` (`53.6%` ≈ `54%` of `$134.39`)
- **M2 L19 ball-joint rod ends:** `$26.38` (`2 × 10-pack` for 16 needed — pack-pricing tax)
- **Threaded rod + pivot pins + igus bushings:** `$3.34 + $1.75 + $1.85 + $9.60 = $16.54`
- **Screws & washers:** `$6.95` (`~$7`)
- **Bus cables & SO-ARM wrist hardware:** `$4.96 + $2.00 = $6.96`
- **Prorated filament (~180 g PLA+ + ~70 g TPE):** `$3.60 + $1.96 = $5.56`
- **Carry-over control + 5 V power:** `$0.00`

### Optional Simultaneous Dual-Bus Add-On (Not Included in `$134.39` Base)

| Optional Item | Est. Cost | Purpose |
| --- | ---: | --- |
| 3rd Waveshare Serial Bus Servo Driver Board (`WS-BUS-SERVO-ADAPTER-A`) | ~$10.60–$11.00 | Run SO-101 STS bus and AmazingHand SCS bus concurrently over two USB ports without swapping cables |
| Dedicated 5 V / 3 A DC Power Adapter (5.5 × 2.1 mm) | ~$10.00 | Independent 5 V rail for the hand bus during simultaneous dual-arm + dual-hand operation |

---

## 4. Pair Self-Sourced BOM (`$254.89` Parts / `$285–$305` Honest Cash-Out)

Building both left and right hands amortizes the multi-pack items (threaded rod pack `$3.34`, `D2×10` pin pack `$1.75`, `D2×16` pin pack `$1.85`, M2/M2.5/M3 screw/washer assortment `$6.95` — saving `$13.89` versus `2 × $134.39 = $268.78`). Full line-by-line CSV is in [`bom_pair.csv`](bom_pair.csv).

| Cost Layer | Amount (USD) | Notes |
| --- | ---: | --- |
| **Pair Parts Basis (`bom_pair.csv`, prorated filament)** | **$254.89** | 16× SCS0009 (`$144.00`), 4× M2 L19 10-packs (`$52.76`), 16× igus (`$19.20`), shared rods/pins/fasteners (`$13.89`), 2× cables/wrist hw (`$13.92`), prorated filament (`$11.12`) |
| Subtract prorated filament accounted above | `-$11.12` | Replace mass-prorated estimate with real full spools purchased at checkout |
| Add 1× full 1 kg flexible TPE 83A spool (eSUN TPE 83A / Filaflex 82A) | `+$27.99` | Soft compliant finger shells (~140 g used for pair; ~860 g left for `hand1` / spares) |
| Add 1× full 1 kg second PLA+ spool | `+$15.00–$20.00` | SO-101 leader + follower arms (~780–900 g) consume nearly all of spool #1 |
| **Pair Honest Cash-Out (without 3rd driver board)** | **$286.76–$291.76** | Carry-over Waveshare board + 5 V PSU |
| Add optional 3rd Waveshare driver board (simultaneous dual-bus) | `+$10.60–$11.00` | Eliminates USB cable swapping between LeRobot (STS) and AmazingHand (SCS) |
| **Pair Honest Cash-Out (with 3rd driver board)** | **$297.36–$302.76** | Sits squarely in the **$285–$305** budget band |

---

## 5. Side-by-Side Comparison: Self-Sourced vs. Seeed `$99` Complete Kit

> **Decision Status: OPEN.** Both paths are fully priced below; no order has been placed.

| Dimension | Self-Sourced (1 Hand, Carry-Over) | Self-Sourced (Pair, Cash-Out) | Seeed Studio Complete Right-Hand Kit |
| --- | --- | --- | --- |
| **Cost (USD)** | **$134.39** (parts) | **$254.89** parts / **$285–$305** cash-out | **$99.00** (+ shipping/tax) |
| **8× SCS0009-C001 Servos** | Included (`$72.00`, Seeed) | 16× Included (`$144.00`, Seeed) | Included |
| **Driver Board & 5 V / 3 A PSU** | `$0` SO-101 carry-over (+`$11` opt.) | `$0` SO-101 carry-over (+`$11` opt.) | **Included** (driver PCBA + 5 V/3 A PSU) |
| **Structure Material** | Self-printed PLA+ (custom colors) | Self-printed PLA+ (custom colors) | Pre-printed ABS structure included |
| **Flexible Soft Finger Shells** | **Self-printed Filaflex 82A / eSUN TPE 83A** | **Self-printed Filaflex 82A / eSUN TPE 83A** | Standard kit shells (verify hardness/material per batch) |
| **SO-ARM Wrist Interface** | Print community SO-ARM STL directly | Print L+R community SO-ARM STLs | Must still print SO-ARM wrist mount separately |
| **Left + Right Support** | Full control (mirrored palm STL) | Both hands in one order | `$99` kit is right-hand; check left-hand kit SKU if buying pair |
| **Hardware Sourcing Effort** | 4 vendors (Seeed, Amazon, igus/AliExpress) | 4 vendors; amortizes hardware packs | Single SKU, zero rod-end pack tax |

### Honest Takeaway

- **For 1 right hand purely on cost:** Seeed's **$99 complete kit undercuts self-sourcing ($134.39) by $35.39** AND includes its own servo driver board + 5 V / 3 A adapter — effectively eliminating both the M2 L19 pack-pricing tax and the need for a 3rd Waveshare board.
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
