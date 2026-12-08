# SO-101 3D Printing & Calibration Gate Manual

> **Status (Dec 8, 2026):** Planning complete. No filament has been purchased, no gauges have been printed, and no arm plates have been sliced or run yet.

This guide governs every printed structural part for the **SO-101 (April 2025)** leader + follower arm pair from `TheRobotStudio/SO-ARM100`.

---

## 0. Version Gate — SO-101 STLs Only

- **Use ONLY:** `STL/SO101/` and `STL/Gauges/` (`Gauge_0.STL` and `Gauge_tight_1.STL`) from `https://github.com/TheRobotStudio/SO-ARM100`.
- **DO NOT PRINT:** Any legacy `SO-100` STLs. SO-100 is deprecated and has looser tolerances and incompatible hardware geometry.
- The `STL/SO101/` directory ships pre-arranged as **single build plates per arm** (one plate for the follower, one plate for the leader).

---

## 1. MANDATORY GATE: `STL/Gauges/` 24.700 mm Zero-Clearance Fit Test

**HARD STOP RULE:** Do **not** start the 16–20 hr arm plates until your printer passes the `STL/Gauges/` (`Gauge_0.STL` / `Gauge_tight_1.STL`) calibration test with a real Feetech STS3215 servo (or calibrated digital calipers while waiting on delivery, followed by a physical servo slip-fit confirmation before the full print).

### Why This Gate Exists
- The Feetech STS3215 body width is **24.7 mm** (verify your specific lot with digital calipers).
- The SO-101 CAD servo pocket is modeled at **24.700 mm** — **0.000 mm designed clearance**.
- Over-extrusion of just `+0.15 mm` per wall shrinks the pocket by `0.30 mm`, cracking the printed bracket or making assembly impossible after burning **32–40 hours** and **780–900 g** of PLA+.

### Gauge Test Procedure (~15–25 min, <15 g PLA+)
1. Slice `Gauge_0.STL` and `Gauge_tight_1.STL` from `STL/Gauges/` using the **exact** filament, nozzle, layer height, wall count, and temperature profile you plan to use for the full arm plates.
2. Let the gauges cool completely on the build plate before measuring (warm PLA+ reads larger).
3. Test-fit an actual STS3215 servo body (and cross-check pocket width against your measured servo width `W_servo`, nominal `24.7 mm`):
   - **PASS:** Servo slides into `Gauge_0.STL` (`24.700 mm` nominal pocket, i.e., `W_servo + 0.00` to `+0.10 mm`) with firm thumb pressure, sits flush with zero wobble, and does not bow or crack the side walls. (Use `Gauge_tight_1.STL` as a tighter reference check.)
   - **FAIL (too tight / interference fit, `< W_servo`):** Do NOT force with pliers or a mallet. Tune slicer parameters below and reprint the gauge until it passes.
   - **FAIL (too loose / wobbles, `> W_servo + 0.10 mm`):** Servo will shift under load and ruin LeRobot joint calibration (noticeable play starts above `+0.10 mm`, and `> +0.15 mm` rattles freely). Tune flow/XY compensation and reprint the gauge.

### Slicer Calibration Fixes (If Gauge Fails)

| Symptom | First Adjustment | Secondary Adjustment |
|---|---|---|
| Pocket tight only at first 2–3 layers | Increase **Elephant's Foot Compensation** to `0.15–0.20 mm` | Slightly lower bed temp (`55–60 °C` for PLA+) |
| Pocket uniformly tight (`< W_servo`, binds on `Gauge_0.STL`) | Set **XY Hole Compensation** `+0.05` to `+0.15 mm` (or **XY Contour Compensation** `-0.05` to `-0.10 mm`) | Run flow-rate calibration (typically `0.95–0.98` for PLA+) |
| Pocket loose (`> W_servo + 0.10 mm`, servo wobbles in `Gauge_0.STL`) | Check flow rate isn't under-extruding (`< 0.94`); set **XY Hole Compensation** `-0.05 mm` | Verify belt tension and stepper calibration |
| Oval / skewed pocket | Check X/Y belt tension and frame squareness | Slow outer wall speed to `60–100 mm/s` |

---

## 2. Slicer Profile & Material Spec

| Parameter | Target Setting | Engineering Rationale |
|---|---|---|
| **Material** | **PLA+** (1.75 mm, 1 kg spool; 2 spools recommended) | Higher toughness and impact resistance than standard brittle PLA; low creep at room temp. |
| **Nozzle** | **0.4 mm** | Standard geometry matched to `STL/SO101/` wall thicknesses and screw bosses. |
| **Layer Height** | **0.20 mm** | Best balance of dimensional accuracy on servo pockets, layer adhesion, and print time. |
| **Infill** | **15%** (Gyroid or Grid) | Arm link stiffness comes primarily from outer shell geometry, not heavy core infill. |
| **Wall Loops / Perimeters** | **3–4 walls (`1.2–1.6 mm`)** | **Critical:** SO-101 uses **zero heat-set inserts**. M2/M3 servo screws self-tap straight into plastic — wall thickness governs screw pull-out strength and torsional stiffness far more than infill. |
| **Top / Bottom Shell Layers** | **4–5 layers** (`0.8–1.0 mm`) | Prevents crush around clamped bases and servo horn screw seats. |
| **Supports** | **Everywhere EXCEPT steep slopes and horizontal screw holes** | Use paint-on support blockers inside every horizontal screw hole so support stubs do not block self-tapping threads. |
| **Wall Order** | **Outer / Inner** (if overhangs allow) or Classic with calibrated flow | Outer-first improves dimensional accuracy on the `24.700 mm` pockets; verify on the gauge test first. |

---

## 3. Filament & Time Budget

| Plate | Est. Filament | Est. Print Time | Notes |
|---|---|---|---|
| `STL/Gauges/` (`Gauge_0.STL`, `Gauge_tight_1.STL`) | ~10–15 g | ~15–25 min | Mandatory before either arm plate |
| Follower arm plate (`STL/SO101/`) | ~390–450 g | ~16–20 hr | Print first or second; identical tolerances |
| Leader arm plate (`STL/SO101/`) | ~390–450 g | ~16–20 hr | Includes ergonomic handle/trigger grip |
| **Total pair** | **~780–900 g** | **~32–40 hr** | **Plan 2 full days of printing.** A single 1 kg spool leaves only ~100–220 g spare, which cannot absorb a failed 390–450 g arm plate. |

> **Spool recommendation:** **Buy 2× 1 kg PLA+ spools up front (+$15)** so a mid-print failure never blocks the build; any unused filament rolls directly into Build #3 (AmazingHand) or Rocky.

---

## 4. Post-Processing & Self-Tapping Screw Rules

1. **Clear every horizontal screw hole** before inserting any screw; never drive a screw through trapped support material.
2. **No heat-set inserts:** Every fastener threads directly into printed PLA+ using the M2/M3 hardware included with the Feetech STS3215 servos.
3. **Use a snug PH0/PH1 precision driver** (from `bom.csv` `SO101-TLS-01`). Drive screws slowly and straight so they cut clean threads instead of melting or stripping the boss.
4. **Torque stop:** Tighten to snug contact plus **1/8 turn** — stop immediately when resistance peaks. If a self-tapped PLA+ hole strips, recover by wicking a tiny drop of thin cyanoacrylate (CA) glue into the hole, letting it cure completely (or adding a sliver of 1.75 mm filament), and re-tapping gently.
5. **Dry-fit servo horns and cable channels** before final assembly so you do not have to unthread and re-thread self-tapping PLA+ holes repeatedly.
