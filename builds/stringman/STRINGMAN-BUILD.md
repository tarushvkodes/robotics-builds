# Stringman (Neufangled Arpeggio) build manual

This is the winter-break build plan for Neufangled Robotics' Stringman, Arpeggio revision. The build happens at the family home in Virginia, Dec 17 – Jan 11. Stringman is a cable-driven parallel robot (CDPR). Four lines from the ceiling corners carry a gripper anywhere in the room, and it is meant to pick toys and clothes off the floor and drop them in bins.

Companion files:

- [bom.csv](bom.csv): 15 lines in the shared 13-column schema, totalling $631.05 (unified cross-BOM `STS3215-C001` `$20.00` pricing vs `$634.05` upstream Neufangled BOM benchmark).
- [ORDER_SCHEDULE.md](ORDER_SCHEDULE.md): what to order when, and the gates.
- [tools/room_calculator.py](tools/room_calculator.py): room layout, line cut list, exact four-line statics, install report, SVG plan.
- [examples/example-room-plan.svg](examples/example-room-plan.svg): calculator output for a 4.27 m x 3.66 m room with a 2.44 m ceiling.
- [tests/test_stringman.py](tests/test_stringman.py): pins the BOM, these documents and the calculator to each other.

## Status

Nothing has been ordered, printed, or built. No room in the Virginia house has been surveyed. No number in this suite comes from hardware.

- **Prices** are the BOM's own listed prices as of Dec 7. They exclude shipping, tax and import fees.
- **Lead times** are estimates, not vendor promises. No vendor stock is guaranteed.
- **Calculator outputs** come from a static model. They are planning numbers until the bench and install checks confirm them.

| Item | State on Dec 8 |
|---|---|
| Route | Decided Dec 7: buy the Neufangled $55 PCBs and twisted power-line wires set, self-source everything else |
| Parts | None ordered. All 14 paid BOM lines are `not_ordered`; one $0 tool line is carried over from the SO-101 build |
| Prints | None. Printer access in Virginia is not confirmed |
| Site | No room chosen. The survey is below |
| Software | Not installed. Whether `stringman-headless` runs on macOS has not been checked |

## Route decision (Dec 7)

| Route | Price | Availability on Dec 7 | Outcome |
|---|---|---|---|
| Assembled unit | $965 (was $795 in November) | 4-week lead | Rejected: $333.95 more than self-sourcing at repo BOM prices ($330.95 vs $634.05 upstream), and delivery would fall in the final week of the break |
| DIY hardware kit | $655 | Out of stock | Not available |
| Neufangled $55 PCBs and twisted power-line wires set, everything else self-sourced | $631.05 repo BOM ($634.05 upstream listed prices) | Set in stock | **Chosen** |

The $55 set covers the two parts that are hardest to make at home: the custom boards and the twisted power line. The power line is FEP-coated 30 AWG conductors twisted with fishing line on a counter-rotating machine. That leaves the motors, Pis, cameras and small parts to buy, the PETG parts to print, and the assembly.

The major BOM lines below are checked to the cent by the tests:

| Line | BOM ids | Amount |
|---|---|---|
| 4x DM-H6215 motors via the BOM's Foxtech link | SM-01 | $244.00 |
| Cameras: 2x Camera Module 3 + 1x Camera Module 3 Wide | SM-05 | $97.00 |
| Pi boards: 2x Pi 3A+ + 1x Pi Zero 2 W | SM-03, SM-04 | $65.00 |
| Neufangled custom PCBs and twisted power-line wires set | SM-02 | $55.00 |
| STS3215-C001 gripper servos (7.4 V 1/345; unified $20.00 vs $21.55 AliExpress ref) | SM-06 | $40.00 |
| Two 24 V 5 A supplies | SM-07 | $39.40 |
| microSD cards | SM-08 | $32.40 |
| Remainder: slip ring, VL53L1X, FSR, braid, PETG, small hardware | SM-09 to SM-14 | $58.25 |
| Precision screwdriver set, carried over from the SO-101 build | SM-15 | $0.00 |
| **Total** | | **$631.05** |

The $58.25 remainder total is fixed by the BOM. How it splits across SM-09 to SM-14 is my estimate, so re-price those six lines on the live BOM before checkout.

### The Foxtech motor trap

The four DM-H6215 motors are the largest line.

- Through the BOM's Foxtech link they cost $61 each, or $244 for four.
- Bought singly elsewhere they cost about $91 each, or $364 for four. That is $120 more (+$120).

Order them through the BOM's Foxtech link (SM-01). Foxtech's ship-from location and delivery time are unknown until the order confirmation arrives. Read both off it and apply the Dec 15 gate in [ORDER_SCHEDULE.md](ORDER_SCHEDULE.md).

## Spec correction: build Arpeggio, not the pilot

The pilot revision's gripper had a BNO085 IMU. The Arpeggio BOM has no IMU, so this build buys none. Arpeggio senses position and grip with:

- a VL53L1 laser rangefinder on the gripper (VL53L1X module, SM-10);
- a force-sensing resistor (FSR) in the finger pad (SM-11);
- a wide-angle camera on the gripper (Camera Module 3 Wide, SM-05);
- a 1080p camera on each anchor that watches AprilTag markers on the gantry (2x Camera Module 3, SM-05);
- the line lengths reported by the four motors.

Older pilot-revision material may still show the IMU. Where any source disagrees with the Arpeggio BOM, follow the BOM.

## Hardware traps

| BOM id | Easy mistake | Buy this instead |
|---|---|---|
| SM-01 | DM-H6215 bought singly at about $91 each | The BOM's Foxtech link at $61 each |
| SM-02 | Pilot-revision boards or docs, which include a BNO085 IMU | Arpeggio revision only |
| SM-03 | A Pi 3B+, which is a larger board | Pi 3 Model A+ (Pi 3A+) |
| SM-04 | The original single-core Pi Zero W | Pi Zero 2 W |
| SM-05 | A standard camera on the gripper | Camera Module 3 Wide on the gripper. The Zero 2 W needs the 22-pin mini ribbon (in SM-14) |
| SM-06 | 12 V C047 or wrong gear-ratio spares (C044/C046) | 7.4 V 1/345 `STS3215-C001` (verified against upstream `gripper_hat.kicad_sch` 7.5 V rail; NEVER 12 V C047) |
| SM-07 | A 12 V brick | 24 V 5 A, US plug selected at checkout |
| SM-08 | Counterfeit cards from marketplace sellers | A name brand bought from the brand's own storefront |
| SM-09 | Any 2-circuit slip ring | The BOM's exact ring, so it fits the spool pocket |
| SM-10 | The VL53L0X (2 m class) | VL53L1X (4 m class) |
| SM-12 | Monofilament, which stretches and corrupts line-length positioning | Braided line |
| SM-13 | PLA, which creeps under constant line tension | PETG |
| SM-14 | Drywall anchors | Wood screws into studs |

## Architecture

```mermaid
flowchart LR
    host["Host computer: stringman-headless, browser UI, LeRobot, MCP server"]
    wifi["Home Wi-Fi, not a guest network"]
    anchorA["Anchor A: Pi 3A+, 2x DM-H6215 spools, 1080p camera, 24 V 5 A supply"]
    anchorC["Anchor C: Pi 3A+, 2x DM-H6215 spools, 1080p camera, 24 V 5 A supply"]
    eyeB["Eyelet B, passive"]
    eyeD["Eyelet D, passive"]
    gripper["Gripper, 638 g on a 50 cm rod: Pi Zero 2 W, Camera Module 3 Wide, VL53L1X, FSR, 2x STS3215"]
    host --- wifi
    wifi --- anchorA
    wifi --- anchorC
    wifi --- gripper
    anchorA -->|direct line| gripper
    anchorA -->|second line| eyeD
    eyeD --> gripper
    anchorC -->|direct line| gripper
    anchorC -->|second line| eyeB
    eyeB --> gripper
```

### Mechanical

- **Anchors.** Two motorized anchors screw into wall studs in opposite corners, A and C, about 13 cm below the ceiling. Each anchor carries:
  - two DM-H6215 brushless hub motors (built-in FOC drivers) driving line spools;
  - a Pi 3A+;
  - a 1080p camera;
  - its own 24 V 5 A supply.
- **Eyelets and line routing.** The other two corners, B and D, get passive eyelets. Each anchor runs one line straight to the gripper. Its second line runs along a wall to the neighboring eyelet and from there to the gripper, so all four lines meet over the room. The calculator routes both eyelet lines along the shorter walls. If the Neufangled instructions route them differently, follow the instructions and rerun the cut list.
- **Lines.** Three lines are plain braided fishing line. The fourth is the twisted power line, which carries 24 V to the gripper through a slip ring on its spool. There is no battery.
- **Gripper.** The two-finger gripper weighs 638 g and hangs about 50 cm below the point where the lines meet. Its rod also braces it when the wrist turns. It carries a Pi Zero 2 W, the wide camera, the VL53L1X and the FSR, plus two STS3215 servos for fingers and wrist.
- **Prints and motors.** All structural parts are printed PETG. The first generation used NEMA 17 steppers; Arpeggio's DM-H6215 hub motors give about 8x the torque.

### Control

- **Motion controller.** The host computer runs `stringman-headless`, the motion controller. It fuses line lengths with the AprilTag poses seen by the anchor cameras in a Kalman-style estimator, which gives millimeter-level position. It also damps the gripper's pendulum swing in software.
- **Robot-side compute** is small: a Pi 3A+ in each anchor and a Pi Zero 2 W in the gripper, all on the home Wi-Fi. Everything runs locally.
- **Interface.** A browser UI shows a 3D top-down room view and the three camera feeds. You drive with an Xbox-style gamepad or the keyboard. The same UI records demonstrations for LeRobot, and the MCP server lets an AI agent drive the robot.
- **Host computer.** Neufangled recommends 8 cores and a modest GPU for the AI features. Confirm the supported host operating systems in the Neufangled docs before the break, because macOS support has not been checked.

### Safety

- **One brake, on tension.** When any line's tension reading reaches 28 N, all four motors relax together and the load comes down with a damped motion. The robot's own motors therefore cannot pull the anchors out of the studs.
- **Tension rises near the ceiling.** Lines flatten as the gripper climbs, so tension rises quickly. In the example room:
  - bare gripper: the highest safe hub at the room center is 2.152 m, 0.158 m below the line exits;
  - 2.2 kg in the gripper: that limit drops to 1.588 m.

  Above those heights a static hang trips the brake.
- **No obstacle avoidance yet.** Clear the floor of the work area, or steer around furniture by hand.
- **This is a public prototype, not an appliance.** Keep people and pets out from under the gripper during commissioning.

### Published figures (the maker's numbers, not measured here)

- **Lift and speed:** 2.2 kg near the floor (1.9 kg average), at about 0.4 m/s.
- **Room size:** 3–10 m floor diagonal and a 2.3–4 m ceiling.
- **Setup time:** install takes about 1 hour and calibration about 30 minutes.
- **Learning:** about 50 demonstrations give a working pick-and-place policy.
- **Simulation and data:** a MuJoCo simulation, and a published teleoperation dataset (16 episodes, 30 fps, four cameras).
- **Licensing and deployment:** Apache 2.0 software, CERN-OHL-W hardware, OSHWA certification US002788. Deployed in 20+ homes.

## Site survey

Owen Hall is ruled out. The anchors need wood screws into studs, which is not possible there, and move-out is Dec 20. The build happens in the Virginia house.

| Requirement | Rule | Why |
|---|---|---|
| Shape | Roughly rectangular | The four corners form the frame |
| Floor | 3–10 m diagonal | Published range |
| Ceiling | 2.3–4 m | Published range |
| Studs | A stud behind all four corners at line-exit height | Anchors and eyelets carry line tension; never use drywall anchors |
| Power | Outlets near two opposite corners | One 24 V 5 A supply per anchor |
| Network | Ordinary home Wi-Fi, not a guest network | The parts must find each other. Guest networks usually isolate clients and block local discovery such as mDNS |
| Ceiling | Nothing hangs into the work volume | The lines sweep the whole room |
| Ceiling fan | Allowed if every line exits at or below blade height | Exits normally sit 13 cm below the ceiling. With lower blades, drop all four exits to blade height (`--fan-blade-z`) |

Run the survey Dec 17–19, before any drilling:

1. Measure each candidate room: length, width and ceiling. If there is a ceiling fan, record the height of the lowest point of its blades.
2. Run the calculator with the measured numbers. It flags diagonal, ceiling and payload problems, and it prints mounting coordinates, cut lengths and a site checklist.
3. Find studs at all four corners at the exit height the calculator prints (2.31 m in the example room). Confirm each one with a finish nail where the anchor or eyelet will cover the hole.
4. Pick the anchor corners, A and C, so that each has an outlet within cord reach.
5. Check that Wi-Fi reaches both anchor corners and the room center. Once a Pi is flashed, boot it in the room and reach it from the host by its `.local` name. If that fails, the network isolates clients.
6. Note the furniture that stays in the room. The robot will not avoid it.
7. Print the SVG plan and mark the corner letters on the walls.

The calculator's own example shows what a fan costs. With blades at 2.10 m in the 4.27 m x 3.66 m x 2.44 m room, the exits drop from 2.31 m to 2.10 m. With a 2.2 kg payload:

- the safe share of the workspace falls from 46.8% to 41.0%;
- room-center capacity at floor reach falls from 5.54 kg to 5.01 kg.

Survey record (fill in on site):

| Field | Room 1 | Room 2 |
|---|---|---|
| Length x width (m) | | |
| Ceiling (m) | | |
| Floor diagonal (m), must be 3–10 | | |
| Fan blade height (m), or none | | |
| Stud at A / B / C / D | | |
| Outlet near A / near C | | |
| Home Wi-Fi at A / C / center; `.local` reachable | | |
| Calculator: safe share, center capacity, longest cut | | |

## Winter-break timeline

Order dates and gates are in [ORDER_SCHEDULE.md](ORDER_SCHEDULE.md). Every date below is an estimate built on estimated lead times.

| Dates | Work | Gate |
|---|---|---|
| Dec 8–9 | Place Wave 0 orders; ship everything to the Virginia house | Order confirmations saved |
| Dec 8–16 | Run the MuJoCo simulation, study the published dataset, read the Neufangled assembly docs, slice the print files | Slicer reports total grams and print hours |
| Dec 12–14 | Place Wave 1 orders | Every Wave 0 order shows a ship date or tracking by Dec 12 |
| Dec 15 | Fallback gate for long-lead lines | Any AliExpress line with no tracking movement gets a US-stock substitute |
| Dec 17–19 | Build window opens; site survey; rerun the calculator with the measured room | A room passes the survey |
| By Dec 19 | Printer route decided: the Bambu H2D application reply, a makerspace, or a print service | Prints scheduled |
| Dec 18–23 | Flash microSDs, boot the Pis, test the two anchor cameras (Pi 3A+ boards), install host software; print anchors, spools and gripper parts | All three Pis reachable on Wi-Fi; both anchor cameras capture (gripper Wide camera waits for the 22-pin ribbon in SM-14) |
| About Dec 22 | Motors arrive (estimate); inspect DM-H6215 units and verify fit against PETG anchor prints | All four motors received and mechanically checked (powered bench-spin waits for the 24 V 5 A supplies in SM-07 around Dec 29–30 unless a US-stock bench supply is on hand) |
| Dec 24–26 | Holiday buffer | |
| About Dec 29–30 | AliExpress lines arrive (estimate: SM-07 supplies, SM-09–11 sensors/ring, SM-14 hardware + 22-pin ribbon) | Contents match the BOM ids |
| Dec 30 – Jan 2 | Bench-spin all four DM-H6215 motors on the 24 V 5 A supplies (SM-07), test gripper Wide camera on the 22-pin ribbon (SM-14), assemble anchors and gripper; full bench bring-up | All four motors turn under software control; gripper Wide camera captures; bench checklist passes |
| Jan 2–3 | Install (about 1 hour) and calibrate (about 30 minutes) | Commissioning go/no-go passes |
| Jan 3–9 | Teleop practice, about 50 demonstrations, LeRobot training, MCP trial | |
| Jan 10–11 | Buffer; leave installed or take down before Jan 11 | |

## Printing plan (PETG)

- Print PETG only. PLA creeps under constant line tension (SM-13).
- Use the Neufangled print files and their published print settings. Do not rescale parts.
- Before the break, slice everything and write down total filament grams and print hours. One 1 kg spool is budgeted (SM-13). If the slicer reports more than about 900 g, buy a second spool.
- The BOM marks the PETG spool as shared with the xlerobot, hexapods, and tk1 builds. If those builds draw from it, buy a dedicated spool for this one.
- Printer access in Virginia is not confirmed. The reply to the Bambu H2D application is due around Dec 19. The backups are a local makerspace or an online print service; ask for PETG explicitly and allow extra shipping days.
- If the live BOM lists any printed part that is not PETG (for example a resin finger gear in a Tough 1000 class resin), that part is outside the $631.05 repo BOM and needs a print service.
- Print the anchors and spools first, then the gripper body.

## Bench bring-up

Do all of this before anything goes on a wall.

1. **microSDs.** Flash the three cards with the image or setup steps from the Neufangled docs. Give each Pi its own hostname.
2. **Network.** Boot each Pi on the home Wi-Fi and reach every Pi from the host by its `.local` name. If that fails, the network isolates clients; fix the network before going further.
3. **Cameras.**
   - Capture a still on each anchor Pi (`rpicam-still`, or `libcamera-still` on older images).
   - On the Zero 2 W, confirm the Wide camera through the 22-pin mini ribbon.
4. **Motors.** Power each anchor from its 24 V 5 A supply. Spin both DM-H6215 motors under software control, unloaded, before fitting spools.
5. **Twisted power line, end to end.**
   - Check continuity of both conductors through the slip ring while turning the ring by hand.
   - Short the far end and measure loop resistance. Expect about 0.68 ohm per meter of line (two 30 AWG copper conductors in series), so about 7.38 ohm for 10.90 m.
   - An open circuit, or a reading far above that, means a broken strand. A reading that jumps as the ring turns means a bad slip ring.
6. **Gripper.** Bench-test it while powering it through the full length of power line.
   - Read the VL53L1X range, press the FSR, and move both STS3215 servos.
   - Then drive both servos to stall together and watch the Pi Zero 2 W for brownout resets. The calculator says a 10.90 m line can deliver at most 19.5 W, and at a 15 W load the gripper sees 17.77 V. Check stall peaks through the line rather than assume them.
7. **Power-line length.** Measure the line that came in the $55 set. In the example room it must be at least 7.30 m on a direct spool, or at least 10.90 m on a spool routed through an eyelet.

## Install

The maker quotes about 1 hour, comparable to hanging a curtain rod.

1. Mark the line-exit height at all four corners (2.310 m in the example room). Use a laser level and get all four within 1 cm.
2. Screw the anchors into the studs at A and C with wood screws, and fit the eyelets at B and D. Never use drywall anchors.
3. Tape-check the distances between exits. In the example room: A-B 4.270 m, A-D 3.660 m, A-C 5.624 m on the diagonal.
4. Cut the lines from the cut list.
   - In the example room: A-direct 7.30 m, C-via-B 10.90 m, C-direct 7.30 m, A-via-D 10.90 m.
   - That is 29.10 m of braid if the power line takes one of the direct spools.
5. Enter the mounting coordinates into `stringman-headless`: anchors at A and C, eyelets at B and D.
6. Hang the gripper and take up the slack.

## Calibration and commissioning

Calibrate with the Neufangled flow in the browser UI (the maker quotes about 30 minutes). Then work through this list in order. Any no-go means power down, fix the cause, and start the list again.

- [ ] **Line tension.** With the bare gripper at the room center, all four lines are taut and their tension readings are roughly equal.
- [ ] **Position.** The estimated position agrees with a tape measurement within 1 cm, at the room center and near each corner.
- [ ] **First motion.** At the room center, with the hub near 1.33 m and the bare gripper, make slow moves inside the safe cells of the plan.
- [ ] **Brake.** Have a helper watch the tension readout while you pull the gripper down slowly through a luggage scale. Stand clear of where it would drop.
  - All four motors must relax together when any line reads 28 N.
  - The pull needed falls as the hub rises; the calculator puts it at 5.54 kg at floor reach in the example room.
  - A trip far earlier or later means the tension readings or the entered geometry are off.
- [ ] **Swing.** A small push sets up a swing that dies away. The simple-pendulum estimate for the 50 cm rod is a 1.42 s period; the real period depends on where the gripper's mass sits.
- [ ] **Payload ladder.** At the room center near the floor, lift 0.5, 1.0, 1.5, then 2.2 kg. Never go above 2.2 kg, the published limit. Stop at the first brake trip and find the cause.
- [ ] **Traverse.** Run corner to corner at the published 0.4 m/s (14.1 s on the example diagonal) with no brake trip and no line rubbing a wall or fixture.

## Teleop, demonstrations, LeRobot and MCP

- **During the shipping wait (Dec 8–29):**
  - Run the MuJoCo simulation.
  - Load the published teleoperation dataset (16 episodes, 30 fps, four cameras) to learn the data format.
  - Practice with the gamepad.
- **After commissioning:**
  - Drive with the gamepad or keyboard in the browser UI.
  - Pick one task, for example a toy from the floor into a bin, and record about 50 demonstrations with LeRobot.
  - Train on the host GPU, and evaluate with a person holding the gamepad.
- **MCP:** connect an agent through the MCP server only after the go/no-go list passes, with the floor clear and a person ready to stop the robot.

## Room calculator

`tools/room_calculator.py` is stdlib-only Python 3.11+. From the repo root:

```sh
python3 builds/stringman/tools/room_calculator.py --length 4.27 --width 3.66 --height 2.44
python3 builds/stringman/tools/room_calculator.py --length 4.27 --width 3.66 --height 2.44 --svg plan.svg
python3 builds/stringman/tools/room_calculator.py --length 4.27 --width 3.66 --height 2.44 --fan-blade-z 2.10 --payload 2.2
python3 builds/stringman/tools/room_calculator.py --length 4.27 --width 3.66 --height 2.44 --json
```

The tool works as follows:

- **Lines.** It places the line exits 13 cm below the ceiling, or at blade height under a lower fan. It routes each anchor's second line along the shorter wall to an eyelet.
- **Statics.** For every hub position it solves the four-line statics exactly:
  - three force equations and four unknown tensions leave a one-parameter family of solutions;
  - the calculator picks the split that keeps the largest line tension lowest while every line stays taut;
  - the force residual stays below 1e-9 N (1.3e-14 N in the example room).
- **Outputs.** It reports the cut list, the workspace, floor-reach lift, the power-line budget, the swing period, and install checks.
- **Options.** `--min-tension` sets the tension below which a line counts as slack; `--help` lists every option.

Excerpt of the example-room report (4.27 m x 3.66 m x 2.44 m, bare gripper):

```text
Lines (worst case: hub at floor reach over the far corner)
  line       exit  spool  wall run (m)  max working (m)  cut (m)
  A-direct   A     A             0.000            5.908     7.30
  C-via-B    B     C             3.660            9.568    10.90
  C-direct   C     C             0.000            5.908     7.30
  A-via-D    D     A             3.660            9.568    10.90
  Cut lengths include 1.00 m of dead wraps on the spool and 0.30 m for knots, rounded up to 0.10 m.
  Braided line to cut (three longest lines): 29.10 m.
  Supplied twisted power line must be at least 7.30 m on a direct spool, 10.90 m on an eyelet-routed spool.

Workspace: 24 x 24 cells x 12 hub heights, hub z 0.50 m up to 2.16 m (anchor plane 2.31 m)
  safe (every line 1.5-28 N)   55.3 %
  slack (a line under 1.5 N)   38.0 %
  over the 28 N brake           6.7 %

Room center column (closed form, four equal tensions)
  floor reach: each line 2.89 N; brake-limited static payload 5.54 kg
  highest safe hub: z 2.152 m, 0.158 m below the anchor plane (gripper tip at 1.652 m)

Floor-reach lift (hub 0.50 m, gripper tip on the floor)
  published 2.2 kg payload is statically safe on 84.0 % of floor cells

Power line (2 x 30 AWG copper, conservative 10.90 m from slip ring to gripper)
  loop resistance 7.38 ohm; no load above 19.5 W can be delivered at the gripper from 24 V

Dynamics
  swing on the 0.50 m rod: period 1.42 s (0.70 Hz), the mode the controller damps
  diagonal traverse at the published 0.4 m/s: 14.1 s
```

In this room the published 2.2 kg payload is statically safe on 84% of the floor-reach plane. The remaining 16% are cells near the walls where a line goes slack; none of them exceed the brake. Room-center capacity at floor reach is 5.54 kg, which is 2.52x the published 2.2 kg.

![Example room plan: floor-reach tension plan, section through the room center, mounting table and cut list](examples/example-room-plan.svg)

How to read the plan:

- **Color** shows the peak line tension in each cell under the best tension split.
- **Red** cells exceed the 28 N brake (including near-wall cells where no non-negative tension split stays at or below 28 N).
- **Hatched** cells are slack-only (peak tension stays at or below the 28 N brake, but at least one line falls under the minimum tension).
- **The section** cuts through the room center. It shows the band near the anchor plane where tension passes 28 N, and it marks the highest safe hub.

### Why slack cells exist

All four lines pull upward on the hub, so none of them can pull against another: raising the tension in one line lowers it in another. Near a wall, with a light load, the lines to the far corners carry almost nothing.

The robot can still reach slack-only cells (peak tension stays at or below the 28 N brake), but a nearly loose line positions the hub less reliably; cells where every non-negative split exceeds 28 N are marked red (over brake) and are unreachable. Adding payload pulls more of the room into the safe band; in the example room the safe share at floor reach goes from 34% bare to 84% with 2.2 kg. Use `--min-tension` to test how sensitive the plan is to the slack threshold.

### Model limits

- **Statics only.** Acceleration, swing and controller behavior are not modeled. The 5.54 kg room-center figure is a static upper bound, and the published 2.2 kg is the real limit.
- **Ideal lines and eyelets.** Lines are treated as inextensible straight segments with no sag, and eyelets as frictionless. Real eyelet friction raises tension on the routed lines.
- **Point hub.** The gripper and payload are lumped at the hub, so the rod's swing is handled only by the separate pendulum estimate.
- **No motor limits.** Motor torque and speed limits are not modeled; the 28 N brake is the only limit applied.
- **Simple wire model.** The power-line budget treats both conductors as plain 30 AWG copper at room temperature, and it ignores the slip ring's contact resistance.

## Verify on the live BOM before ordering

Check these items on neufangled.com/bom at checkout:

- **STS3215 variant.** Confirm the voltage and gear ratio the gripper expects.
- **Camera mix and price.** At Raspberry Pi list prices ($25 standard, $35 Wide), 2x Camera Module 3 + 1x Wide comes to $85, not $97. The $97 line probably includes cables or a different mix.
- **FSR model**, and the braid's pound-test rating.
- **Power-line length.** Check the length supplied in the $55 set against the calculator's minimum for the surveyed room.
- **Foxtech price.** Confirm it is still $61 per DM-H6215.
- **Remainder lines.** Get real prices for SM-09 to SM-14, which replace the $58.25 allocation.
- **Non-PETG parts.** Check for any printed part in another material (such as a resin finger gear). Such parts are outside the $631.05 repo BOM.

## Risks

| Risk | Early sign | Response |
|---|---|---|
| AliExpress lines are late; they are the critical path | No tracking movement by Dec 15 | Buy US-stock substitutes that match the BOM part; see the gates in [ORDER_SCHEDULE.md](ORDER_SCHEDULE.md) |
| Foxtech motors ship late or from overseas | Order confirmation shows no ship date or a late estimate | Decide by Dec 15. Buying singly elsewhere costs about $91 each (+$120 for four) |
| No printer in Virginia | No Bambu reply by about Dec 19 | Makerspace or print service |
| No room passes the survey | A corner without a stud | Survey another room. Never use drywall anchors |
| Guest or client-isolated Wi-Fi | A Pi is not reachable by its `.local` name | Use the main home network |
| Supplied power line is too short | Measured length is below the calculator minimum | Put the power line on a direct spool, or ask Neufangled |
| Host OS unsupported | `stringman-headless` will not install on the host | Use another host that meets the 8-core recommendation |
| Gripper brownouts | Pi Zero 2 W resets when the servos stall | Stop and inspect the power line and slip ring; ask Neufangled before changing parts |
| Brake trips below 2.2 kg | Trip during the payload ladder | Stop; recheck the entered geometry and the tension readings |
| Furniture collisions | No obstacle avoidance | Clear the floor; keep a person on the gamepad |
