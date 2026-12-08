# Stringman order schedule

This schedule works backward from the winter-break build window, Dec 17 – Jan 11, at the family home in Virginia.

- **Status.** Nothing has been ordered yet.
- **Prices** are from [bom.csv](bom.csv), which totals **$631.05** (using cross-BOM unified `$20.00` `STS3215-C001` and `$15.00` `PETG-1KG` pricing; upstream Neufangled listed benchmark is `$634.05`), with no shipping, tax or import fees.
- **Wave numbering cross-reference:** Stringman's local `Wave 0` (order Dec 8–9, including the 7-day Neufangled PCBs to gate bench work) and `Wave 1` (order Dec 12–14) correspond to `tools/order_planner.py`'s repo-wide lead-time waves (`Wave 1 >= 14 days`, `Wave 2 = 1–13 days`, `Wave 3 = 0 days / carry-overs`).
- **Lead times** are estimates from the vendor type, not quotes or stock promises. Re-check each one at checkout.
- **Delivery.** Ship every order to the Virginia house, never to Owen Hall. Move-out there is Dec 20, and the robot cannot be installed there: the anchors need studs.

## Critical path

The longest chain is the AliExpress lines. The anchors need the supplies and small hardware, and the gripper needs the servos, slip ring, rangefinder and FSR. Nothing can be installed until those arrive.

The chain below runs backward from the end of the break. All dates are estimates.

| Latest date | Milestone | Waits on |
|---|---|---|
| Jan 11 (Mon) | Break ends; robot left installed or taken down | Everything below |
| Jan 3–9 | Teleop, about 50 demonstrations, LeRobot training, MCP trial | A commissioned robot |
| Jan 2–3 | Install (about 1 hour), calibrate (about 30 minutes), go/no-go, payload ladder | Assembled anchors and gripper; a room that passed the survey |
| Dec 30 – Jan 2 | Bench-spin DM-H6215 motors on SM-07 supplies, test gripper Wide camera on SM-14 22-pin ribbon, assemble anchors and gripper; bench bring-up | Motors, supplies, hardware, servos, slip ring, sensors, prints |
| About Dec 29–30 | AliExpress lines arrive (21-day estimate from a Dec 8–9 order: SM-07, SM-09, SM-10, SM-11, SM-14) | Wave 0 |
| About Dec 22–23 | Foxtech motors arrive (14-day estimate; mechanical fit check — powered bench-spin waits for SM-07) | Wave 0 |
| About Dec 18–19 | Seeed STS3215-C001 gripper servos arrive (10-day estimate: SM-06) | Wave 0 |
| About Dec 15–16 | Neufangled PCBs and wires set arrives (7-day estimate) | Wave 0 |
| About Dec 15–19 | Wave 1 parts arrive (3–5 day estimates from a Dec 12–14 order) | Wave 1 |
| Dec 18–23 | PETG prints | Wave 1 PETG and a printer route decided by about Dec 19 |

That leaves about 12–13 days (Dec 29–30 to Jan 11) between the estimated AliExpress arrival and the end of the break. Any slip past about Jan 3 comes straight out of the demonstration time, so the gates below act early.

| Date | Gate | If it fails |
|---|---|---|
| Dec 12 (Sat) | Every Wave 0 order shows a ship date or tracking | Contact the vendor; hold Wave 1 until the Foxtech and Neufangled orders confirm |
| Dec 15 (Tue) | Every AliExpress line shows tracking movement | Buy a US-stock substitute that matches the BOM part (see Fallbacks) |
| Dec 15 (Tue) | Foxtech ship-from location and delivery estimate are known and land before Dec 31 | Decide whether to buy the motors singly elsewhere at about $91 each (+$120 for four) |
| Dec 29 (Tue) | All parts on hand or arriving within days | Hardware store or Prime for screws and bearings; Walmart or a tackle shop for braid |
| Jan 3 (Sun) | Anchors and gripper assembled | Keep to simulation and bench work; install at the next break |

## Wave 0: order Dec 8–9 (long lead)

These lines have the longest estimated leads or gate the bench work. Order all of them on Dec 8–9.

| BOM id | Item | Vendor | Line | Lead (estimate) | Arrives (estimate) | Watch for |
|---|---|---|---|---|---|---|
| SM-01 | 4x Damiao DM-H6215 hub motors | Foxtech (official BOM link) | $244.00 | 14 days | About Dec 22–23 | Use the BOM's Foxtech link: $61 each, not about $91 singly |
| SM-02 | Neufangled custom PCBs and twisted power-line wires set | Neufangled Robotics | $55.00 | 7 days | About Dec 15–16 | Arpeggio revision; the pilot boards had a BNO085 IMU |
| SM-06 | 2x Feetech STS3215-C001 servos (7.4 V, 1/345) | Seeed Studio | $40.00 | 10 days | About Dec 18–19 | 7.4 V 1/345 C001 (7.5 V rail in `gripper_hat.kicad_sch`; NEVER 12 V C047) |
| SM-07 | 2x 24 V 5 A supplies | AliExpress (BOM listing) | $39.40 | 21 days | About Dec 29–30 | 24 V, never 12 V; US plug |
| SM-09 | Slip ring, 2 circuits, 5 A | AliExpress (BOM listing) | $8.00 | 21 days | About Dec 29–30 | The BOM's exact ring |
| SM-10 | VL53L1X rangefinder module | AliExpress (BOM listing) | $5.50 | 21 days | About Dec 29–30 | VL53L1X, not VL53L0X |
| SM-11 | Force-sensing resistor | AliExpress (BOM listing) | $4.25 | 21 days | About Dec 29–30 | Model per BOM |
| SM-14 | Small hardware kit (bearings, screws, carabiners, fan, carbon tube, Pi Zero camera ribbon) | AliExpress (BOM listing) | $15.51 | 21 days | About Dec 29–30 | Wood screws for studs, not drywall anchors |

Wave 0 subtotal: **$411.66**.

## Wave 1: order Dec 12–14 (short lead)

These lines ship from US stock in days. They wait for the Dec 12 gate, so that no money is spent on them if the long-lead orders stall.

| BOM id | Item | Vendor | Line | Lead (estimate) | Arrives (estimate) | Watch for |
|---|---|---|---|---|---|---|
| SM-03 | 2x Raspberry Pi 3 Model A+ | Raspberry Pi approved reseller | $50.00 | 5 days | About Dec 17–19 | 3 Model A+, not 3B+ |
| SM-04 | Raspberry Pi Zero 2 W | Raspberry Pi approved reseller | $15.00 | 5 days | About Dec 17–19 | Zero 2 W, not Zero W |
| SM-05 | 2x Camera Module 3 + 1x Camera Module 3 Wide | Raspberry Pi approved reseller | $97.00 | 5 days | About Dec 17–19 | The gripper camera is the Wide |
| SM-08 | 3x microSD | Amazon (BOM listing) | $32.40 | 3 days | About Dec 15–17 | Brand storefront only |
| SM-12 | Braided fishing line | Amazon or local tackle shop | $9.99 | 3 days | About Dec 15–17 | Braid, not monofilament |
| SM-13 | PETG filament, 1 kg | Bambu Lab / Amazon | $15.00 | 3 days | About Dec 15–17 | PETG, not PLA |

Wave 1 subtotal: **$219.39**.

## Carry-over

SM-15 is the precision screwdriver set (PH00, PH0, PH1), carried over from the SO-101 build at $0.00. It is free only if the SO-101 order arrives first. Otherwise, buy a set for about $6.

## Totals

| Group | Lines | Amount |
|---|---|---|
| Wave 0 | SM-01, SM-02, SM-06, SM-07, SM-09, SM-10, SM-11, SM-14 | $411.66 |
| Wave 1 | SM-03, SM-04, SM-05, SM-08, SM-12, SM-13 | $219.39 |
| Carry-over | SM-15 | $0.00 |
| **Total at BOM listed prices** | 15 lines | **$631.05** |

The split of the $58.25 remainder across SM-09 to SM-14 is an estimate, and so is every arrival date. Re-price on neufangled.com/bom before checkout.

## Fallbacks

Use these only after a gate fails, and only with a part that matches the BOM line.

- **Supplies (SM-07):** a US-stock 24 V 5 A supply with the same connector.
- **Screws, bearings, carabiners (SM-14):** a local hardware store or Prime.
- **Braid (SM-12):** Walmart or a local tackle shop. Match the BOM's pound-test rating.
- **Servos, slip ring, rangefinder, FSR (SM-06, SM-09, SM-10, SM-11):** a US reseller of the same part number. Check the STS3215 variant and the slip ring's size before paying.
- **Motors (SM-01):** buying singly elsewhere costs about $91 each, +$120 for four. Decide at the Dec 15 gate.

## Receiving

- Someone at the Virginia house receives packages before Dec 17.
- On arrival, check each package against its BOM id.
- Do not change a line's `status` in [bom.csv](bom.csv) until the part is in hand. The tests in this folder assert that nothing has been bought yet, so update them in the same commit.
- Keep order confirmations and tracking numbers in one place. The Dec 12 and Dec 15 gates depend on them.
