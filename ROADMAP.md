# Roadmap

Plan as of December 8, 2026. Nothing has been ordered, bought or built, so every date below is a plan rather than a record. Live totals are in the [README build matrix](README.md#build-matrix) and [docs/dashboard.html](docs/dashboard.html); `python3 tools/order_planner.py` recomputes the order dates from the BOMs.

## Strategy

Two rules, set on December 8, 2026:

1. **LeRobot first.** Every committed build is open source and learns from demonstration through Hugging Face's LeRobot. The SO-101 pair comes first because everything plugs into it: AmazingHand mounts on its wrist, the two arms become XLeRobot, and its grippers are TK1's hands. Stringman is the same idea at room scale, with LeRobot and an MCP server.
2. **Simulate before buying.** Each build has a host-side tool that runs before its parts are bought, and the Total Kinematics designs are proven in CAD, MuJoCo and Steel 0.3.0 before any motor is paid for. Expensive mistakes should happen on screen, not in a shopping cart. See [study/SIM_FIRST_PLAYBOOK.md](study/SIM_FIRST_PLAYBOOK.md).

TK1, hand1 and dog1 sit behind the kits on purpose: each gets cheaper and less risky once the SO-101 stack works.

## Build sequence

| Order | Build | Why it is here | Gate before buying | Done when |
| --- | --- | --- | --- | --- |
| 1 | [SO-101 leader + follower arms](builds/so-101/SO101-BUILD.md) | Everything else plugs into it. | The listing confirms the C044 and C046 variants (if it cannot, do not buy), and the gauge prints fit a servo: the 24.70 mm pocket has zero clearance. | Leader and follower are calibrated, teleop works and one narrow ACT task is trained. |
| 2 | [Stringman cable robot](builds/stringman/STRINGMAN-BUILD.md) | The winter-break build, and a working reference for agent-controlled hardware over MCP. | `room_calculator.py` passes for the Virginia room: studs in all four corners, outlets near two opposite corners, ordinary home Wi-Fi and nothing hanging into the work area. | Installed (about an hour) and calibrated (about 30 minutes) at home before January 11. |
| 3 | [AmazingHand](builds/amazinghand/BUILD_GUIDE.md) | Useless until the arms exist; then it reuses their driver board and 5 V supply. | DIY or the $99 Seeed kit is decided. | The hand follows SO-101 gripper commands through `so101_hand_bridge.py`. |
| 4 | [XLeRobot mobile manipulator](builds/xlerobot/XLEROBOT-BUILD.md) | Phase two of the SO-101 pair rather than a separate robot. | The arm pair works, since the cart carries both arms. | It records a chore under teleop and a LeRobot policy learns to repeat it. |
| 5 | [Rocky desk companion](builds/rocky-desk/ROCKY-BUILD.md) | The cheapest and fastest build: a face, a voice and a camera. | The pin plan keeps GPIO35-37 free for the N16R8's PSRAM and powers the INMP441 mic from 3.3 V. | It turns its head and answers on voice commands. |
| 6 | [Hexapods](builds/hexapods/HEXAPOD-GUIDE.md) | An 18-servo walker that can be proven in simulation first. | `hexapod_sim.py --preflight` passes for the power design: one 10 A 6 V UBEC per side, never straight off the 2S pack. | It walks a tripod gait. |
| 7 | TK1, hand1 and dog1 | Total Kinematics designs that reuse the parts and lessons above. | The simulation gates and sponsorship outcomes below. | Each design's own repository defines its hardware gates. |

Rocky and the hexapods depend on nothing above them, so they can swap places or fill gaps while parts for the larger builds are in transit.

## Winter break in Virginia

The build window is December 17 to January 11 at the family home in Virginia. Stringman is built there rather than in Owen Hall for two reasons: its anchors screw into wall studs, and the Owen Hall move-out is December 20.

The planner's three order waves, with parts due in hand by December 17:

| Wave | Lead time | Typical vendors | Latest order date |
| --- | --- | --- | --- |
| 1 | 14 days or more | AliExpress, Foxtech | November 26 for the 21-day lines, December 3 for the 14-day lines |
| 2 | 1 to 13 days | Seeed, Amazon, US retail, Waveshare, igus, Neufangled | December 5 for the 12-day lines, December 7 for the 10-day lines, December 10 to 14 for the rest |
| 3 | 0 days | Local pickup, plus parts another build already buys | Any time |

As of December 8, every line with a lead of 10 days or more has missed December 17 but still lands inside the window if ordered now: Stringman's five AliExpress lines around December 29; the four Foxtech DM-H6215 motors and AmazingHand's two packs of dowel pins around December 22; AmazingHand's igus bushings and Feetech cable set around December 20; and the Seeed STS3215 (SO-101, Stringman, XLeRobot) and SCS0009 servos, with XLeRobot's omni wheels and second wrist camera, around December 18. Every other line has a lead of 7 days or less and still makes December 17 if ordered by its date. No line arrives after January 11 if ordered today.

## Total Kinematics gates

| Design | Next step | Open before hardware |
| --- | --- | --- |
| TK1 | Order 1: the bench kit and stand | The simulation models only foot contact, so a workshop hoist is mandatory; `hip_roll` needs 13.28 Nm cyclic against the RS03's 13.00 Nm standstill rating. |
| hand1 | Webcam hand-landmark teleop, so the first demo needs no glove or leader arm | No position or current sensors yet; the 295 N wrist tendon crimp pull test has not been run. |
| dog1 | Walk in MuJoCo, then evaluate Steel 0.3.0 | The MAD motors need the 5 mm longer shaft (D36), and the XDrive mount clashes on 10 of 12 boards. |
| glove1 | On print and powered-wear hold since the December 7 audit | Four CAD blockers: 188 to 476 MPa carriage stress, 0.00 mm rack clearance, 11 of 13 pockets missing XL330 cable cutouts, and a stand-in hand. |

Details live in [study/TOTAL_KINEMATICS_PORTFOLIO.md](study/TOTAL_KINEMATICS_PORTFOLIO.md) and [study/ARCHITECTURES_AND_LIGHTWEIGHTING.md](study/ARCHITECTURES_AND_LIGHTWEIGHTING.md).

## Sponsorship and discounts

| Sponsor | State on December 8 | What happens next |
| --- | --- | --- |
| Bambu Lab, Let's Make It Fund | Application #6702 sent December 5: an H2D AMS Combo ($1,749), an AMS HT and 12 spools of PA6-CF, PETG Basic, TPU 95A HF and PLA Basic, the printer for TK1, hand1 and dog1 | No reply by about December 19 means Bambu cannot proceed. |
| PCBWay, Future Innovators Program | Replied December 7: 50% off the CNC work ($618 quote) and sheet-metal work ($730 quote), plus up to $200 in account credit; not yet claimed | Claiming it takes STEP and DXF files for formal quotes, plus proof of student status. |
| MAD Components | Declined sponsorship; motors are $76 each, about 13 in stock against the 12 dog1 needs, and $729.60 shipped to Purdue with the 20% university discount | The order has been on hold since December 7. |
| ODrive | 10% educational discount code saved | Use it once dog1's drives are specified; it expires March 7, 2027 and can be reactivated. |

## Decisions

Made:

- **November 25:** self-source the SO-101 pair instead of buying WowRobo's $259 unassembled kit. Self-sourcing costs $89.18 more at US-retail BOM prices ($348.18 vs $259, +34.4%); the payoff is owning the print tolerances and knowing every part.
- **December 7:** Stringman takes the PCBs-and-wires route. Buy Neufangled's $55 custom PCB and wire set, self-source everything else, and build to the Arpeggio spec, whose gripper has no BNO085 IMU.
- **December 7:** put dog1's MAD motor order on hold, and put glove1's printing and powered wear on hold after the audit.

Open:

- **AmazingHand:** DIY, priced in its BOM, or the $99 Seeed right-hand kit, which undercuts DIY for one hand. DIY only wins for self-printed TPE shells, custom colors or the SO-ARM wrist mount.
- **SO-101 delivery:** Owen Hall or Virginia. Ordered on December 8, the Seeed servos arrive around December 18, after the December 17 deadline, so Virginia is the address that still works for a winter-break build.

## Calendar

| Date | Gate |
| --- | --- |
| December 8 | Order every line with a lead of 10 days or more now if the break builds stay on; Stringman's AliExpress lines and the Foxtech DM-H6215 motors take longest. |
| December 10, 12, 13 and 14 | Last order dates for the 7-, 5-, 4- and 3-day lines to arrive by December 17. |
| December 17 | The break window opens in Virginia. |
| About December 19 | Bambu reply cutoff for application #6702. |
| December 20 | Owen Hall move-out. |
| January 11, 2027 | The break window closes. |
| March 7, 2027 | The ODrive education code expires; it can be reactivated. |
