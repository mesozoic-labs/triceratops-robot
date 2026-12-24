# Motor rig

**Status, December 2026: designed and checked on the computer. Not approved for purchase, not bought, not built.**
Every number here is calculated, estimated or from a data sheet. Nothing is measured.

One motor on a plate, on a board, on a table, with a stop button that cuts the power. The rig measures one X4 and one
X6, one after the other. Its answers decide which of the two goes on six joints of the robot: the four hip pitch
joints and the two hind knees.

![The rig with an X4](../../docs/guide/images/rig/overview.png)

- Build it: [chapter 4 of the guide](../../docs/guide/04-build-the-rig.md)
- Wire it: [chapter 5](../../docs/guide/05-wire-the-rig.md)
- Run the tests: [chapter 9](../../docs/guide/09-test-the-motors.md)
- What it costs: [below](#prices)

The guide and this page call the motor with its gear and electronics a **drive**.

## What it answers

The questions stand in the order in which their answers decide the robot.

| Question | Setup | What the rig does | How exact (calculated) | Enough to decide? |
| --- | --- | --- | --- | --- |
| 1. How heavy does the rotor feel at the output (reflected inertia)? | free, then B | The same torque steps in both directions, first with the bare face plate, then with the steel disc. The drive's own encoder gives the acceleration. | 1.8 to 4.5 % | Yes. The two ways to read the maker's figure for the X4 are a factor of ten apart. |
| 2. Which way is positive? Does the zero survive a power cycle? | free | The face plate turns freely. A pencil line across it and the drive plate shows the zero. | about 0.5° (estimated) | Yes |
| 2. What do the gains mean, and how much torque does one ampere make? | A | The arm presses on the load cell, in both directions, up to 21 N·m (X4) and 37.8 N·m (X6). | 0.4 to 1.0 % | Yes. The two scales in the manual differ by a factor of 2 for stiffness and of 10 for damping. |
| 3. What torque does a drive hold for good at 0 rpm? | A | Locked arm for 60 to 90 minutes. Thermistors on the drive, on its plate and in the air. | torque 1 %, heat of the mount see [below](#what-is-less-exact-than-on-a-full-bench) | Yes for the X4, where 7.5 N·m and 5.9 N·m must be told apart. |
| 3. And while it turns at 10 to 30 rpm? | C, an extra | The drive turns against a cork ring, and the load cell feels the torque. | each reading 1 %, but the torque wanders | Probably. How steadily cork rubs is not known. |
| 4. How long from command to torque? | A | Torque steps, with the load cell read 1,000 times per second or faster. | the rig adds 0.4 to 1.5 ms, which you can subtract | Yes. The limit is 10 ms ([D9](../../hardware/triceratops_build/DECISION_LOG.md)). |
| 5. What happens above 83 rpm at 48 V, and where does the braking energy go? | free, then B | The drive speeds the disc up and brakes it. The disc stores up to 13 J. | 2 to 5 %, like the inertia | Yes for one drive. Twelve drives that brake at once need a test of their own. |

## What the answers decide

The [December 2026 review](https://github.com/mesozoic-labs/mesozoic-labs/blob/main/docs/reviews/TRICERATOPS_60CM_BUILD_REVIEW_2026_12.md)
let the robot walk in simulation with several sets of drives. Its section 10.5 says what follows from the tests. In
short, for the six joints:

| The X4's rotor, at the output | The X4 holds for good | Then |
| --- | --- | --- |
| 0.039 kg·m² or less | 7.5 N·m or more | X4 on all six, as planned |
| near 0.106 kg·m² | 7.5 N·m or more | X4 if the robot crawls. X6 on the two hind knees if it has to trot. |
| 0.039 kg·m² or less | about 5.9 N·m | X6 on the two hind knees, and mounts that lead the heat away better |
| near 0.106 kg·m² | about 5.9 N·m | X6 on all six, or a robot that only crawls |

Eight X6 in place of two add 2.8 kg and about $950 to the robot. The review counted on 12 N·m for the X6. That figure
comes from another model of the maker's, so the X6's own hold in setup A matters as much as the X4's.

## The setups

Frame, drive and clear sheet stay. Only what sits on the face plate changes, in 15 to 60 minutes (estimated).

**Free.** Nothing on the face plate. The picture is at the top of this page.

**A, locked arm.** The arm is tied to the front rail through a load cell. It presses and pulls without play.

![Setup A: the lever arm on the load cell](../../docs/guide/images/rig/setup-a.png)

**B, disc.** 3.8 kg of steel turn with the output: an inertia that you check with a scale and a tape measure.

![Setup B: the steel disc on the output](../../docs/guide/images/rig/setup-b.png)

**C, brake.** The same disc now stands still, held by the load cell. A spring presses it on a cork ring that turns with
the output. An extra for about $32: build it when you want to know what a drive holds while it turns.

![Setup C: the disc as a brake](../../docs/guide/images/rig/setup-c.png)

## What is less exact than on a full bench

A larger bench was drawn first: three X4 and one X6, two drives face to face, everything under a closed hood. It came
to about $7,500, so this rig takes its place ([D70](../../hardware/triceratops_build/DECISION_LOG.md)). What that costs
in knowledge, all calculated or estimated:

| Setup | This rig | The larger bench |
| --- | --- | --- |
| A, torque | 0.4 to 0.7 % (mean of loading and unloading). Plain screws hold the arm, so the lever length is only known to 0.4 mm. | 0.3 to 0.6 %, with a ground shoulder screw |
| A, delay | The arm swings at 47 to 189 Hz and delays the reading by 0.4 to 1.5 ms. | 60 to 236 Hz, 0.3 to 1.2 ms |
| A, hold at 0 rpm | In the open air of the room: a draft changes the result. No test on a plastic mount. | Under a hood, in air that gets 14 K warmer. A second set of plates from nylon. |
| B, inertia | 1.8 to 4.5 %, with 0.048 kg·m² on the output | 1.7 to 3.8 %, with 0.062 kg·m² |
| C, torque while turning | Up to about 30 rpm. The cork may grab, fade and wear. The load cell measures the torque itself. | A second drive brakes at any speed, but without a torque sensor |
| all | One drive of each kind. Nobody learns how much the next ones differ. | Three X4 |

**The mount is the largest uncertainty in the hold test, not the reading.** The drive plate is one piece of 559 cm²
(X4) or 525 cm² (X6). The yoke of the leg, as drawn in December 2026, has 671 cm² in five plates with screwed joints
between them. The lever arm takes heat from the output as well, about a quarter of all at most, and so does the thigh of
the leg. So rig and leg may cool a drive differently by about 20 % (estimated). The torque that a drive holds changes by
half of that at most, about 10 %, because its heat grows with the square of the torque. The two cases for the X4, 7.5
and 5.9 N·m, are 24 % apart. The [temperatures](#heat) let you work out any other mount.

## How it is made, and why

- **Flat parts.** Eight parts are cut from sheet by a laser or water jet. Two you saw from wood. Only the face plate
  needs threads, six of M6. This works because the output of both drives stands 3 mm out of the mounting face: two flat
  spacers fill the way through the drive plate. No turned flange is needed.
- **Frame.** Six pieces of 40 mm T-slot profile with slot 8, which is sold all over the world, cut from two bars of 1 m.
  The force of the locked arm runs in a loop: arm, load cell, bracket, rails, posts, insulators, plate, drive. It never
  reaches the table.
- **Drive plate.** 6 mm of aluminium with nearly as much surface as the leg's yoke, so that the rig does not flatter
  the drive. It is painted matte black, because the leg's plates are anodized and radiate heat. A bare plate would get
  about 35 % warmer. Where the drive and the screws press, the metal stays bare: heat has to cross there, and paint
  under a screw gives way. Four plastic insulators keep the plate 35 mm away from the frame: they let 0.03 W/K through,
  the plate gives off about 0.46.
- **One plate for each drive.** A plate with a place for both would have twice the surface and cool each drive twice as
  well as the leg can.
- **Spacers and face plate** stay on the drive in every test. Six M3 screws hold them on the X4 by friction up to
  23 N·m, and clean metal holds more than this low estimate. If they ever slip, by 0.4 mm at most, pins and screws stop
  them, and all together hold about 44 N·m. The screws are bent then and have to be replaced. On the X6 twelve M4 screws
  hold 124 N·m by friction.
- **Lever arm.** Two holes: 110 mm for the X4, 160 mm for the X6. At the robot's limits they press with 191 N and
  236 N. The load cell takes 490 N.
- **Load line.** The load cell hangs between two rod ends with a plastic liner and no play. Lock nuts hold it, so it
  presses and pulls.
- **Disc.** 320 mm across, 6 mm of steel. A larger one would need higher posts.
- **Brake.** The spring sits on the center bolt, and its force runs back through the same bolt. So the drive's bearing
  feels none of it. If the cork grabs, the brake is a locked arm; if it slips, the drive turns at the speed you asked
  for. Neither is dangerous. Pads on the rim of the turning disc were the first idea: they need a caliper, a holder for
  the load cell and more parts.
- **Board.** 600 × 600 mm of plywood on two battens. The battens leave room for the screw heads and give the clamps a
  firm place.

## Why a clear sheet and tape are enough

What can hurt you:

| Danger | How bad | What protects |
| --- | --- | --- |
| Disc or face plate catches a finger, a sleeve or hair | At most 176 rpm, the rim moves at 2.9 m/s. 13 J at most: nothing breaks and flies. But a drive can break a finger. | Clear sheet in front, tape on the other three sides, stop button |
| Arm and load line crush a finger | 191 to 236 N at the robot's limits, up to 375 N at the X6's peak | the same |
| Disc falls on your foot | 3.8 kg | sturdy shoes, one hand on the disc |
| Drive, plate and brake disc are hot after a long test | up to about 85 °C | wait half an hour |

The sheet stands between you and everything that turns: 72 mm in front of the disc and 20 mm in front of the center
bolt. It is 405 mm wide and high, the disc 320 mm. The stop button stands 104 mm in front of the sheet, on your side,
so your hand never goes near the danger to reach it. On the other three sides 50 mm of yellow tape on the board says
where hands stop. From its inner edge it is 90 mm to the disc and 75 mm to the tip of the arm.

A closed hood with a switch would also stop a hand that reaches in while a drive has power. The rig does without it,
because one adult sits in front, starts each run and has the button in reach, and no test needs a hand on the rig while
the power is on.

This is not a guard in the sense of a machine standard, and nobody has checked it against one. Do not use the rig with
children, visitors or an audience around it. Do not leave it alone while a drive has power, also not during the long
hold.

## Table and clamps

- A sturdy table, at least 1.6 × 0.7 m. The board takes 0.6 m at its right end. To the left of it stand the electronics
  box, its supply and the computer. The top may be up to 100 mm thick.
- The rig weighs about 11 kg, 15 kg with the disc.
- Two F-clamps that open 150 mm, one on each front corner. Only a drive that speeds up the disc pushes against the
  table. With 37.8 N·m, the most that the robot asks of an X6, each clamp has to hold 75 N, factor 2 included. With the
  X6's peak of 60 N·m it is 153 N. A clamp tightened by hand holds many times that.

## Sheets and load cells that fit

The drawings are in millimeters. The DXF files are the same for metric and US sheet.

| Part | Metric | US size | What to know |
| --- | --- | --- | --- |
| Drive plates, face plate, ring, lever arm | 6 mm, 6061 aluminium | 1/4 in | Take the same thickness for all of them. |
| Spacers | 5 mm, 6061 aluminium | 3/16 in | **With 1/4 in plates only 3/16 in spacers.** 5 mm would leave the X6's screws 3.6 mm of thread, and they need 4. With 6 mm plates both fit. |
| Disc | 6 mm steel | 1/4 in | Its inertia changes from 0.0483 to 0.0511 kg·m². You weigh it anyway. |
| Board | 18 mm plywood | 3/4 in, really 18.3 mm | 17 to 18.5 mm |
| Clear sheet | 405 × 405 × 4 mm | 16 × 16 × 3/16 in | Polycarbonate. Acrylic breaks into sharp pieces. |
| Load cell | 60 to 88 mm high, M8 threads | | The insulators slide along the posts until the arm is level. |

[`check.py`](check.py) puts the rig together from each kind of sheet and looks at every screw: is it long enough, does
it hit the bottom of its hole, does anything touch?

## What the test programs need

[`constants.json`](constants.json) holds the most torque, the largest jump, lever lengths, inertias, the arm's weight,
load cell data and the stiffness of the locked arm, in SI units. The build program writes it from the model. `sheet` has
one entry for metric and one for US sheet.

### Inertia of the rotor

Let a₁ be the acceleration with the bare face plate and a₂ the one with the disc, both with the same torque. Take each
as the mean of speeding up and braking with that torque: then friction drops out.

- Rotor plus face plate: J = J_added × a₂ / (a₁ − a₂). The torque is not needed.
- Torque: T = J_added × a₁ × a₂ / (a₁ − a₂). Compare it with the torque per ampere from setup A. If both agree, both
  tests are right.
- J_added is m × (D² + d²) / 8 from your own disc, plus 0.00032 kg·m² for the ring, the six screws and the small holes.
  D is the outside diameter, d the hole in the middle.
- Subtract the spacers and the face plate from J: 0.00016 kg·m² (X4) or 0.00020 (X6).

### Torque from the load cell

Force = change of the reading in mV/V ÷ slope. Torque = force × lever length, corrected by the weight of the arm.

1. Read the zero before the load cell is fitted, lying on its side with nothing on it.
2. Calibrate it once: hang it from a hook by one rod end, and hang about 5, 10 and 20 kg from the other one. Anything
   that hangs will do. Weigh it piece by piece on the scale that weighs the disc: 10 g in 5 kg are 0.2 %. The slope
   counts, not the 2 mV/V of the data sheet.
3. The arm and the upper half of the load line press on the load cell with their own weight: 0.37 N·m with the 110 mm
   hole, 0.48 N·m with the 160 mm hole. Subtract it.
4. Take every torque twice, once coming from below and once from above. The mean is free of most of the friction in the
   rod ends.
5. Read the zero again after a long hold. The load cell creeps by up to 50 g an hour.

**Most torque that a program may ask for:** 21 N·m from an X4 and 37.8 N·m from an X6. Up to there nothing slips, and
every part holds twice as much before it bends or breaks. No question needs more. At the drives' own peak of 36 and
60 N·m the plates on the X4's output may slip. Nothing should break, but the factor is down to 1.2.

**On the locked arm the torque must not jump to these values.** After a jump the arm swings on by nearly as much again.
Let the torque rise over 0.2 s or longer, or jump by 8 N·m at most with an X4 and by 15 N·m with an X6.

### Holding torque at 0 rpm

A motor that stands still heats its three windings unevenly, and the angle of its rotor decides how. So run the test in
three positions and keep the hottest result: as built, then with the upper rod end one turn farther out, then one turn
farther in than as built. To turn it:

1. Take the power off as before every change and lift the sheet out.
2. Take the upper M8 × 40 out and swing the load line to the right.
3. Loosen the upper thin nut, turn the rod end by one full turn, and tighten the nut again. At least 8.8 mm of thread
   stay in the load cell.
4. Swing the line back and put screw, washers and locknut in as before.

One turn moves the arm by 0.65° at 110 mm, which is 23° at the X4's rotor. At 160 mm it is 0.45°, or 9° at the X6's
rotor. That is enough: a position that you did not try can heat one winding by 6 % more at most, which is 3 % of the
torque ([calculated](#calculations)). The drives report the current of each phase (command `0x9D`), so a recording can
show how uneven it was.

### Heat

At 0 rpm no power leaves as motion. So every watt that the supply sends into the drive becomes heat: read volts times
amperes from the supply.

- Winding to plate: (motor's own sensor − thermistor 2) ÷ watts. This belongs to the drive and does not depend on the
  mount. It is the number that nobody can calculate.
- Mount to air: watts ÷ (thermistor 2 − thermistor 3). This belongs to the rig. About 0.7 W/K are expected with an X4,
  its own case included.
- With both numbers you can work out what the same drive holds on any other mount.
- To see what the arm takes away: when the hold is over, press the stop button, tape thermistor 3 to the arm and read it
  within a minute.

### Delay

Start each step from about 2 N·m, so that all play is closed. Go up by 5 to 8 N·m with an X4 and by 10 to 15 N·m with
an X6. The arm swings on the load cell after each step. Read the frequency f of that swing from the recording: the rig's
own delay, until 10 % of the step have arrived, is 0.072 ÷ f. Subtract it. At 140 Hz that is 0.5 ms.

### Brake

Torque = force × 0.110 m, corrected by 0.26 N·m for the weight of the load line. The nut sets the torque, the load cell
tells you how large it really is. Turn the nut only with the power off.

## Parts to make

<!-- made by cad/rig/build.py: made parts -->

| Number | Part | Quantity | Material | Sheet | Mass each |
| --- | --- | --- | --- | --- | --- |
| [TR-R-101](../../machine/rig/TR-R-101_drive_plate_x4.pdf) | Drive plate X4 | 1 | 6061-T6 aluminium, laser cut | 6 mm plate, or 1/4 in | 417 g |
| [TR-R-102](../../machine/rig/TR-R-102_drive_plate_x6.pdf) | Drive plate X6 | 1 | 6061-T6 aluminium, laser cut | 6 mm plate, or 1/4 in | 391 g |
| [TR-R-111](../../machine/rig/TR-R-111_spacer_x4.pdf) | Spacer X4 | 2 | 6061-T6 aluminium, laser cut | 5 mm plate, or 3/16 in | 10 g |
| [TR-R-112](../../machine/rig/TR-R-112_spacer_x6.pdf) | Spacer X6 | 2 | 6061-T6 aluminium, laser cut | 5 mm plate, or 3/16 in | 28 g |
| [TR-R-113](../../machine/rig/TR-R-113_face_plate.pdf) | Face plate | 1 | 6061-T6 aluminium, laser cut | 6 mm plate, or 1/4 in | 120 g |
| [TR-R-114](../../machine/rig/TR-R-114_ring.pdf) | Ring | 1 | 6061-T6 aluminium, laser cut | 6 mm plate, or 1/4 in | 84 g |
| [TR-R-121](../../machine/rig/TR-R-121_lever_arm.pdf) | Lever arm | 1 | 6061-T6 aluminium, laser cut | 6 mm plate, or 1/4 in | 236 g |
| [TR-R-122](../../machine/rig/TR-R-122_disc.pdf) | Disc | 1 | S235 steel, laser cut | 6 mm plate, or 1/4 in, any mild steel | 3,773 g |
| [TR-R-141](../../machine/rig/TR-R-141_base_board.pdf) | Base board | 1 | plywood, sawn and drilled by hand | 18 mm plywood, or 3/4 in, whose real thickness is 23/32 in | 4,401 g |
| [TR-R-142](../../machine/rig/TR-R-142_batten.pdf) | Batten | 2 | softwood, sawn and drilled by hand | straight wood 60 to 70 mm wide and 18 to 20 mm thick, for example 1 × 3 lumber | 324 g |

<!-- end: made parts -->

Files for the workshop: [`machine/rig/`](../../machine/rig/). STEP and DXF for the parts from sheet, and a drawing of
each part as PDF. The two wooden parts have only a drawing and a STEP file.

Bought parts: [`bill.json`](bill.json). `again` marks what the leg or the robot uses later, `only_for` what only the
brake needs. The electronics have their own list in [`electrical/rig/bill.yaml`](../../electrical/rig/bill.yaml).

## Prices

US dollars, before tax and shipping. Nothing is ordered, and no shop has made an offer.

- **read**: a shop's price in a search result on that day. The shops' own pages could not be opened from where this was
  written. Check price, stock and size before you order.
- **records**: from this project's own notes.
- **estimated**: no price was seen. The list says what such a part usually costs.
- **Parts from sheet** are estimated from their size: material, length of the cut, threads and $5 for handling each
  piece. [`prices.py`](prices.py) shows the rates.

The owner's limit is $3,000 for the whole rig with 8 % sales tax and $200 for shipping, tools not included.

Ask the shop before you order the drives:

- Which X6 does it ship? You need the X6-P20-60-E, not the X6-P20-50-E-L.
- Which firmware do the drives have? Write the version down.
- Are both EtherCAT cables of each drive in the box, and one RJ45 adapter plate for each kind of drive? EtherCAT is the
  second, faster data line of the drives. The rig does not use it, but a later trial does. Bought later, these small
  parts cost about $40.

<!-- made by cad/rig/build.py: prices -->

**Parts that a laser cuts** (estimated, no quote)

| Number | Part | Pieces | Low | Likely | High |
| --- | --- | --- | --- | --- | --- |
| TR-R-101 | Drive plate X4 | 1 | 16.38 | 25.20 | 40.32 |
| TR-R-102 | Drive plate X6 | 1 | 17.11 | 26.33 | 42.12 |
| TR-R-111 | Spacer X4 | 2 | 10.06 | 15.47 | 24.76 |
| TR-R-112 | Spacer X6 | 2 | 12.46 | 19.17 | 30.68 |
| TR-R-113 | Face plate | 1 | 17.92 | 27.57 | 44.10 |
| TR-R-114 | Ring | 1 | 9.67 | 14.88 | 23.80 |
| TR-R-121 | Lever arm | 1 | 13.97 | 21.50 | 34.40 |
| TR-R-122 | Disc | 1 | 24.97 | 38.42 | 61.47 |
|  | together |  | 122.54 | 188.53 | 301.65 |

**Bought parts**

| Part | Order | Low | Likely | High | Price from | Note |
| --- | --- | --- | --- | --- | --- | --- |
| `PROFILE-S8-40x40x250`, `PROFILE-S8-40x40x320`, `PROFILE-S8-40x40x345` | 2 bars of 1 m, here 1 pack of 4 | 49.99 | 49.99 | 80.00 | [read, 2026-12-23](https://www.homedepot.com/p/335665143) | You cut the six pieces yourself. High: a profile shop that cuts to length, estimated. Two bars are left over |
| `BRACKET-S8-40` | 1 pack of 10 | 15.99 | 15.99 | 55.00 | [read, 2026-12-23](https://www.newegg.com/p/0ZD-02CT-01S53) | Without screws and nuts. High: CAD 76.13 at bearingscanada.com, with 20 slot nuts and 20 screws |
| `SLOTNUT-S8-M8` | 1 pack of 25 | 11.99 | 11.99 | 37.45 | [read, 2026-12-24](https://www.walmart.com/ip/Uxcell-M8-Roll-in-Spring-T-Nut-with-Spring-Sheet-Carbon-Steel-for-3030-4040-Series-8mm-Slot-25-Pack/750063646) | High: five packs of 4 at $7.49, zoro.com G7572014. Try one nut in your profile before you open the rest |
| `INSULATOR-35-M8` | 1 pack of 4, with screws | 17.69 | 17.69 | 23.99 | [read, 2026-12-23](https://www.walmart.com/c/kp/standoff-insulator) | Seen in a list of offers. 8 pieces for $23.99: https://www.walmart.com/ip/16136756869. The depth of the threads varies: 9 mm is needed |
| `PLYWOOD-18-610x610` | 1 panel 2 × 2 ft, 3/4 in | 15.89 | 15.89 | 26.83 | [read, 2026-12-23](https://homedepot.com/p/Columbia-Forest-Products-3-4-in-x-2-ft-x-2-ft-PureBond-Birch-Plywood-Project-Panel-4582/311925829) |  |
| `LUMBER-19x64x1300` | 1 board 1 × 3 in, 8 ft | 2.51 | 5.00 | 8.33 | estimated, 2026-12-24 | Seen only in packs: $25.08 for ten furring strips, $41.63 for five planed boards, homedepot.com |
| `PAINT-MATTE-BLACK` | 1 can, 12 oz | 4.76 | 7.26 | 9.59 | [read, 2026-12-24](https://www.homedepot.com/p/202315061) | Rust-Oleum High Heat, flat black, 7778830. Low: another listing of the same can. High: acehardware.com |
| `CLAMP-F-150` | 2 | 19.90 | 21.96 | 48.10 | [read, 2026-12-23](https://www.homedepot.com/p/DEWALT-6-in-600-lbs-Bar-Clamp-with-2-1-2-in-Throat-Depth-DWHT83827/303120291) | Do not buy them if you have two. Low: Yost F106 at penntoolco.com. High: Bessey TGJ2.506 |
| `SHEET-PC-405x405x4` | 1 sheet 16 × 16 × 3/16 in | 12.79 | 12.79 | 30.00 | [read, 2026-12-23](https://www.zoro.com/zoro-select-colorless-polycarbonate-polycarbonate-sheet-16-l-x-16-w-x-316-thick-bulk-ps-pc-322/i/G7863543/) | High: a local shop that cuts it to size, estimated |
| `LOADCELL-S-50KG` | 1 | 40.00 | 40.00 | 235.00 | [read, 2026-12-23](https://www.robotshop.com/products/phidgets-steel-s-type-load-cell-50kg-c3) | Phidgets, class C3, M8, overload 75 kg, 3 m of cable. Its height was not seen: ask before you order, 60 to 88 mm fit. High: Zemic H3-C3-50kg |
| `ROD-END-M8-MALE` | 2 | 14.32 | 14.32 | 40.00 | [read, 2026-12-23](https://123bearing.com/bearing-housing/rod-end/tsm/sa8-t-k) | SA8-T-K, $7.16 each. The T stands for a PTFE liner: without it the ball has play. High: a brand's part, estimated |
| `ISO4762-M8x16-8.8` | 1 pack of 100 | 12.00 | 18.29 | 28.39 | [read, 2026-12-24](https://www.zoro.com/zoro-select-m8-125-cylindrical-socket-head-cap-screw-16-mm-l-100-pk-sc22080160-100p1/i/G1553876/) | Class 12.9, does as well. Low: two small packs, estimated. High: 50 pieces, zoro.com G202507281 |
| `ISO4762-M8x30-8.8` | 6 | 4.00 | 7.00 | 12.00 | estimated, 2026-12-24 |  |
| `ISO4762-M8x40-8.8` | 2 | 2.00 | 4.00 | 15.95 | estimated, 2026-12-24 | High: ten in stainless steel, zoro.com G1949818 |
| `TEENUT-M8` | 1 bag of 2 | 1.47 | 2.75 | 3.75 | [read, 2026-12-24](https://www.homedepot.com/b/Hardware-Fasteners-Nuts-T-Nuts/Everbilt/N-5yc1vZc2a4Z402) | Everbilt 803828: three listings, three prices. Ten with an 11 mm barrel: $8.19, zoro.com G700934060 |
| `ISO4762-M6x20-8.8` | 6 | 2.00 | 4.00 | 8.00 | estimated, 2026-12-24 |  |
| `ISO4762-M4x20-12.9` | 1 pack of 100 | 8.00 | 20.49 | 20.49 | [read, 2026-12-24](https://www.zoro.com/zoro-select-m4-070-socket-head-cap-screw-socket-black-oxide-alloy-steel-20-mm-length-100-pk-m4c20kcs/i/G1277272/) | Low: a pack of 25, estimated |
| `ISO4762-M3x12-12.9` | 6 or a small pack | 4.00 | 7.00 | 10.00 | estimated, 2026-12-24 | About as much as M3 × 20 |
| `ISO4762-M3x14-12.9` | 1 pack of 100 | 9.89 | 9.89 | 25.00 | [read, 2026-12-23](https://www.zoro.com/zoro-select-m3-050-socket-head-cap-screw-socket-plain-18-8-stainless-steel-14-mm-length-100-pk-scx203014-100p1/i/G1742745) | Stainless steel A2: tighten these to 0.9 N·m. High: class 12.9, RS PRO 606-392, EUR 23.20 for 200 |
| `ISO4762-M3x20-12.9` | 1 pack of 100 | 6.95 | 6.95 | 10.00 | [read, 2026-12-24](https://www.zoro.com/zoro-select-m3-050-socket-head-cap-screw-black-oxide-steel-20-mm-length-100-pk-m070000300020/i/G9464585/) |  |
| `ISO4017-M8x70-8.8` | 1 | 1.00 | 3.00 | 6.00 | estimated, 2026-12-24, [see](https://belmetric.com/m8x1-25-hex-bolt-steel-8-8-din-931-933/) | This shop sells single M8 bolts from $0.24. Ask for DIN 933, threaded up to the head: DIN 931 is wrong. A carton of 300 costs $119.57 at fastenersuperstore.com |
| `ISO4026-M8x20-45H` | 4 | 2.00 | 4.00 | 7.00 | estimated, 2026-12-24 |  |
| `ISO4035-M8-04` | 3 or a small pack | 2.00 | 4.00 | 6.00 | estimated, 2026-12-24 | In US shops: jam nut M8, DIN 439 |
| `DIN985-M8-8`, `DIN985-M4-8` | 1 pack of 100 M8, one M4 | 3.00 | 9.50 | 12.00 | [read, 2026-12-24](https://www.zoro.com/i/G9009183/) | $9.15 for the M8, the rest is estimated. Low: four single nuts |
| `ISO7089-M3-200HV`, `ISO7089-M4-200HV`, `ISO7089-M8-200HV`, `DIN6797-A-M8` | small packs | 4.00 | 9.00 | 16.00 | estimated, 2026-12-24 |  |
| `DIN9021-M8` | 1 pack of 100 | 6.79 | 6.79 | 8.30 | [read, 2026-12-23](https://www.zoro.com/i/G2296341/) | High: two packs of 8 at $4.15, zoro.com G702519623 |
| `ISO8734-3x20` | 1 pack of 10 | 9.89 | 9.89 | 12.00 | [read, 2026-12-24](https://www.zoro.com/zoro-select-dowel-pin-416ss-3-diax20mm-l-pk10-mdp15-8/i/G0341704/) | Hardened. The soft stainless ones for about half the price are not strong enough |
| `WOODSCREW-4x30`, `WOODSCREW-4x16` | 2 small packs | 4.00 | 8.00 | 12.00 | estimated, 2026-12-24 |  |
| `THREADLOCK-MEDIUM` | 1 tube, 6 ml | 5.94 | 6.39 | 10.99 | [read, 2026-12-24](https://www.homedepot.com/p/Loctite-0-2-fl-oz-Threadlocker-Blue-242-1773398/307999743) | Loctite 242. Low: heb.com. High: Loctite 243, walmart.com |
| `TAPE-WARNING-50` | 1 roll, 54 ft | 10.97 | 10.97 | 20.01 | [read, 2026-12-24](https://homedepot.com/p/Empire-2-in-x-54-ft-Adhesive-Marking-Tape-76-0050/308810458) |  |
| `TAPE-POLYIMIDE-12` | 1 roll, 1/2 in | 7.29 | 9.95 | 21.00 | [read, 2026-12-24](https://www.walmart.com/ip/JVCC-EGPF-01-Kapton-Polyimide-Film-Tape-1-2-in-x-36-yds-Amber-Transparent/173548636) | High: uline.com S-7595 |
| together |  | 313.02 | 374.74 | 859.17 |  |  |

**Only for the brake, setup C (extra)**

| Part | Order | Low | Likely | High | Price from | Note |
| --- | --- | --- | --- | --- | --- | --- |
| `CORK-COASTER-100x6` | 1 pack of 6 | 6.00 | 9.00 | 15.00 | estimated, 2026-12-23, [see](https://www.widgetco.com/products/1-4-x-4-round-cork-coasters-6-pack) | Right kind and size, but no price was seen. Five are left as spares |
| `F8-16M` | 1 | 10.49 | 10.49 | 16.50 | [read, 2026-12-23](https://www.zoro.com/ezo-thrust-bearing-8mmbore-dia-grooved-875lb-f8-16m/i/G2401546) | High: ten pieces at lily-bearing.com |
| `DIESPRING-20x10x25-RED` | 1 | 3.00 | 7.00 | 15.00 | estimated, 2026-12-23, [see](https://www.berger-tools.co.uk/Die_Springs/R_-_Red_Die_Spring_Iso10243_-_Heavy_Load/PartPage/R20-025/) | GBP 1.30 there. What a US shop asks for one spring was not seen |
| `TAPE-DOUBLE-SIDED` | 1 roll | 4.00 | 6.00 | 10.00 | estimated, 2026-12-24 |  |
| together |  | 23.49 | 32.49 | 56.50 |  |  |

**Drives**

| Part | Order | Low | Likely | High | Price from | Note |
| --- | --- | --- | --- | --- | --- | --- |
| `RMD-X4-P36-36-E-L` | 1 | 269.00 | 269.00 | 400.00 | records, 2026-11-18, [DECISION_LOG.md](../../hardware/triceratops_build/DECISION_LOG.md), F9 | Price of the maker's US shop. Other shops: $379 with duty at openelab.com, $400 at aifitlab.com (24 Dec 2026) |
| `RMD-X6-P20-60-E` | 1 | 428.00 | 428.00 | 606.00 | records, 2026-11-18, [DECISION_LOG.md](../../hardware/triceratops_build/DECISION_LOG.md), F9 and E4 | Price of the maker's US shop. High: 41.5 % US duty on top, if it ships from China. The shop may send the X6-P20-50-E-L: ask first |
| together |  | 697.00 | 697.00 | 1,006.00 |  |  |

**The whole rig**

|  | Low | Likely | High |
| --- | --- | --- | --- |
| mechanics | 436 | 563 | 1,161 |
| brake, an extra | 23 | 32 | 56 |
| drives | 697 | 697 | 1,006 |
| electrics | 835 | 1,029 | 1,585 |
| sum | 1,991 | 2,322 | 3,808 |
| with 8 % sales tax and $200 for shipping | 2,350 | 2,708 | 4,313 |

<!-- end: prices -->

The likely sum stays below $3,000. The high sum does not. It counts a dear load cell, dear laser parts and the X6 with
41.5 % import duty all at once.

If it gets too dear, save in this order: leave out the brake; borrow the two clamps; have the aluminium parts quoted by
two shops. The X4, the load cell and the rod ends go on to the leg, and the X6 to the robot. They are not lost.

## Files

| File | What it does |
| --- | --- |
| [`model.py`](model.py) | Every made part and every setup. Dimensions stand at the top. |
| [`bought.py`](bought.py) | Shapes of bought parts that only the rig has, and the sheets that fit |
| [`check.py`](check.py) | Do screws meet threads, does anything overlap or touch while it turns, can a laser cut it, is it strong enough? |
| [`calc.py`](calc.py) | The calculations below |
| [`prices.yaml`](prices.yaml), [`prices.py`](prices.py) | The price list and its sums |
| [`pictures.py`](pictures.py) | The pictures for this page and for the guide |
| [`build.py`](build.py) | Writes the files for the workshop, the bill and the tables |

```bash
python -m cad.rig.check                 # about a minute
python -m cad.rig.build                 # checks, then writes what has changed
python -m cad.rig.build --check         # only says what is out of date
python -m cad.rig.calc                  # prints the tables below
python -m cad.rig.prices                # prints the price list
xvfb-run -a python -m cad.rig.pictures step-04          # one picture; without a name all of them
python -m pytest cad/tests/test_rig.py  # about a minute
```

[`cad/README.md`](../README.md) says how to install the programs and how to change a part.

## Calculations

<!-- made by cad/rig/build.py: calculations -->

**Forces and strength**

At the most torque that the robot asks of a drive (X4 21 N·m, X6 37.8 N·m) a factor of 2 must be left. At the most that
the drive itself can do for seconds (X4 36 N·m, X6 60 N·m) nothing may break.

| What | Drive | Value | Limit | Factor | Factor at the drive's peak | Note |
| --- | --- | --- | --- | --- | --- | --- |
| Load cell, rated load | X4 | 191 N | 490 N | 2.6 | 1.5 | at more it reads wrong |
| Load cell, safe overload | X4 | 191 N | 736 N | 3.9 | 2.2 | at more it is spoiled |
| Drive's output bearing | X4 | 397 N | 1,300 N | 3.3 | 1.9 | maker's radial load; side force and tilting together |
| Drive on its plate, friction | X4 | 21 N·m | 43.2 N·m | 2.1 | 1.2 | 6 × M3 |
| Spacers on the output, friction alone | X4 | 21 N·m | 23.4 N·m | 1.1 | does not count | 6 × M3; above it they may slip by up to 0.4 mm |
| Spacers on the output after a slip | X4 | 21 N·m | 44.2 N·m | 2.1 | 1.2 | friction, pins and bent screws together; the output taken as 6061 aluminium |
| Load cell, rated load | X6 | 236 N | 490 N | 2.1 | 1.3 | at more it reads wrong |
| Load cell, safe overload | X6 | 236 N | 736 N | 3.1 | 2.0 | at more it is spoiled |
| Drive's output bearing | X6 | 401 N | 2,000 N | 5.0 | 3.1 | maker's radial load; side force and tilting together |
| Drive on its plate, friction | X6 | 37.8 N·m | 109 N·m | 2.9 | 1.8 | 10 × M3 |
| Spacers on the output, friction | X6 | 37.8 N·m | 124 N·m | 3.3 | 2.1 | 12 × M4 |
| Arm or disc on the face plate, friction | X6 | 37.8 N·m | 180 N·m | 4.8 | 3.0 | 6 × M6 |
| Lever arm, bent and twisted | X6 | 8.83 MPa | 240 MPa | 27.2 | 17.1 |  |
| Upper M8 screw, bending | X6 | 88.4 MPa | 640 MPa | 7.2 | 4.6 | as if the washers did not help |
| Rod end | X6 | 236 N | 8,200 N | 34.7 | 21.9 | lowest static load found for this size |
| Lower bracket, bending | X6 | 38.8 MPa | 140 MPa | 3.6 | 2.3 | its ribs left out |
| Slot nut of the lower bracket | X6 | 592 N | 4,000 N | 6.8 | 4.3 | the bracket tips over its heel |
| Insulator, bending | X6 | 5.27 N·m | 45 N·m | 8.5 | 5.4 | strength of a smaller kind; that of SM-35 was not found |
| Insulators on their posts, friction | X6 | 150 N | 562 N | 3.7 | 2.4 | tightened by hand, 3 N·m assumed. The insulator and the slot nut both hold |
| Slot nut under a post | X6 | 392 N | 4,000 N | 10.2 | 6.4 | two brackets on each post |
| Rail screw in the board | X6 | 544 N | 3,125 N | 5.7 | 3.6 | against its preload at 5 N·m |
| Base board, bending between the rails | X6 | 1.51 MPa | 20 MPa | 13.2 | 8.3 | a strip 200 mm wide carries it |
| Face plate, bent by the brake's spring | X6 | 120 MPa | 240 MPa | 2.0 | does not count | setup C at 12 N·m with slippery cork |

**Error of the torque reading** (N·m)

| Source | X4 at 8.5 N·m | X4 at 21 N·m | X6 at 12 N·m | X6 at 37.8 N·m |
| --- | --- | --- | --- | --- |
| load cell, 0.05 % of its range | 0.027 | 0.027 | 0.039 | 0.039 |
| its zero, 10 K warmer than when it was zeroed | 0.027 | 0.027 | 0.039 | 0.039 |
| calibration with known weights, 0.2 % | 0.017 | 0.042 | 0.024 | 0.076 |
| lever length, 0.4 mm of play in the screw holes | 0.031 | 0.076 | 0.030 | 0.095 |
| load line 2° out of square | 0.005 | 0.013 | 0.007 | 0.023 |
| weight of the arm, corrected to 5 % | 0.018 | 0.018 | 0.024 | 0.024 |
| friction in the upper rod end | 0.061 | 0.152 | 0.060 | 0.188 |
| all together, one reading | 0.083 | 0.180 | 0.093 | 0.232 |
| all together, mean of loading and unloading | 0.057 | 0.105 | 0.074 | 0.145 |

One reading is good to 1.0 % (X4, 8.5 N·m), 0.9 % (X4, 21 N·m), 0.8 % (X6, 12 N·m), 0.6 % (X6, 37.8 N·m). The mean of
loading and unloading is good to 0.7 %, 0.5 %, 0.6 %, 0.4 %.

In the long hold the load cell creeps as well, by up to 50 g an hour (maker). That adds 0.05 N·m with an X4 and 0.08 N·m
with an X6. Read the zero again after the hold: the difference shows it.

**Known inertia and what the test makes of it**

| What turns with the output | 6 mm sheet (kg·m²) | 1/4 in sheet (kg·m²) |
| --- | --- | --- |
| adapter X4 | 0.000161 | 0.000169 |
| adapter X6 | 0.000195 | 0.000203 |
| disc with ring and screws | 0.048651 | 0.051485 |
| arm with ring and screws | 0.001570 | 0.001657 |
| bare disc, by m (D² + d²) / 8 | 0.0483 (3.77 kg) | 0.0511 (3.99 kg) |

With your own scale and tape measure the disc's inertia is good to 0.4 %.

| Rotor | Inertia at the output (kg·m²) | rad/s² without disc | with disc | ms to 60 rpm | Errors of the accelerations count | Error of the result |
| --- | --- | --- | --- | --- | --- | --- |
| X4, a tenth of the maker's figure | 0.0106 | 278 | 50 | 23 and 124 | × 1.2 | 1.8 % |
| X4, maker's figure | 0.1063 | 28 | 19 | 223 and 325 | × 3.2 | 4.5 % |
| X6, maker's figure | 0.0254 | 117 | 40 | 54 and 155 | × 1.5 | 2.2 % |

Both runs with 3 N·m, each acceleration known to 1 % (assumed). With 3 % the error of the result is three times as
large. The maker's figure for the X4 can be read in two ways, as it stands or as a tenth of it. This test decides even
then.

**The disc at speed, and after a stop**

| Drive and speed | Energy (J) | Turns on after a stop (s) |
| --- | --- | --- |
| X4, a tenth of the maker's figure at 83 rpm | 2.2 | 2.6 |
| X4, a tenth of the maker's figure at 111 rpm | 4.0 | 3.5 |
| X4, maker's figure at 83 rpm | 5.9 | 6.7 |
| X4, maker's figure at 111 rpm | 10.5 | 9.0 |
| X6, maker's figure at 108 rpm | 4.7 | 0.5 |
| X6, maker's figure at 176 rpm | 12.6 | 0.9 |

The rim moves at 2.9 m/s at most. After a stop only the drive's own friction brakes the disc (0.2 N·m in an X4, 1.6 N·m
in an X6, maker).

**Tipping**

The rig weighs about 11 kg with an X6, without disc and arm. Only a drive that speeds up the disc pushes against the
table. The weight alone holds 33 N·m. At 37.8 N·m each side needs a clamp that holds 75 N or more, factor 2 included (19
N at 21 N·m with an X4). At the X6's peak of 60 N·m it would be 153 N.

**Heat**

| Path away from the drive | W/K |
| --- | --- |
| drive plate X4, painted | 0.48 |
| drive plate X4, if it were bare | 0.30 |
| drive plate X6, painted | 0.46 |
| drive plate X6, if it were bare | 0.28 |
| four insulators together | 0.03 |
| face plate, ring and arm, bare, if they were as warm as the drive | 0.26 |

Assumed: for each degree that it is warmer than the room, a square meter of painted plate gives off 9 W and one of bare
metal 5.5 W. The spots that stay without paint count as painted, which is 3 % too much at most. The drive's own case
adds about 0.2 W/K.

| Hold at 0 rpm | Heat in the copper | Plate warmer than the room | 63 % of that after | If the plate were bare |
| --- | --- | --- | --- | --- |
| X4, 8.5 N·m | 17 W | 26 K | 14 min | 35 K |
| X6, 12 N·m | 26 W | 40 K | 19 min | 54 K |

**Three positions in the hold test**

| Drive | One turn of the rod end moves the arm by | and the rotor by | The pattern of the three windings repeats every | A worse position can heat a winding more by | In torque |
| --- | --- | --- | --- | --- | --- |
| X4 | 0.65° | 23° | 5.5° | 5 % | 2 % |
| X6 | 0.45° | 9° | 6.0° | 6 % | 3 % |

**Brake (setup C)**

|  | X4, 8.5 N·m at 30 rpm | X6, 12 N·m at 30 rpm |
| --- | --- | --- |
| Heat in the friction ring | 27 W | 38 W |
| Force of the spring, friction 0.35 | 607 N | 856 N |
| the same, friction 0.50 and 0.25 | 425 and 849 N | 599 and 1199 N |
| Spring pressed together by | 2.0 to 3.9 mm | 2.8 to 5.6 mm |
| Pressure on the cork, at most | 0.16 MPa | 0.22 MPa |
| Force in the load line | 77 N | 109 N |
| Disc warmer than the room, near the cork | 39 K | 56 K |

One turn of the nut changes the torque by about 3.8 N·m. The cork lets 0.06 W/K through, so the drive feels little of
the brake's heat. Spring and thrust bearing carry 1,620 N and 3,000 N.

**The locked arm gives way, and that delays the reading**

| µm for each newton in the load line | X4, 110 mm lever | X6, 160 mm lever | X4, 160 mm lever |
| --- | --- | --- | --- |
| load cell | 0.71 | 0.71 | 0.71 |
| base board, bent between the rails | 0.23 | 0.23 | 0.23 |
| posts, bent forward | 0.07 | 0.07 | 0.07 |
| rails, bent | 0.09 | 0.11 | 0.11 |
| insulators | 0.06 | 0.10 | 0.10 |
| lever arm | 0.11 | 0.25 | 0.25 |
| all together | 1.27 | 1.47 | 1.47 |
| as stiffness at the output (kN·m/rad) | 10 | 17 | 17 |

| Rotor on the locked arm | Lever | Swings at (Hz) | 10 % of a step reaches the cell after (ms) |
| --- | --- | --- | --- |
| X4, a tenth of the maker's figure | 110 mm | 140 | 0.5 |
| X4, a tenth of the maker's figure | 160 mm | 189 | 0.4 |
| X4, maker's figure | 110 mm | 47 | 1.5 |
| X4, maker's figure | 160 mm | 64 | 1.1 |
| X6, maker's figure | 160 mm | 128 | 0.6 |

<!-- end: calculations -->

## Limits

- **No load above about 30 rpm.** The brake would get too hot, and nothing else on the rig can take power from a drive
  that turns.
- **One X4 and one X6.** How much two drives of the same kind differ stays unknown until the leg's drives arrive.
- **No test on a plastic mount.** Work it out from the temperatures.
- **The rig's own delay** is up to 1.5 ms. Differences of less than about 0.3 ms cannot be seen (estimated).
- **Shocks** are not covered: no drop tests, no hammering, no running into a hard stop.
- **The stop button cuts the power, it does not brake.** With an X4 the disc may turn for another 9 seconds.

## Open points

Check these on the real parts, before or while you build.

1. **The delivered drives.** All holes follow the maker's 3D models of the X4-P36-36-E-L and the X6-P20-60-E. Read the
   labels and measure the hole circles before you order the parts from sheet. The maker's shop in the US may send the
   X6-P20-50-E-L in place of the X6-P20-60-E. Its 3D model has the same holes, pins and output, so it fits the same
   plates. But it is another motor, with 1.8 N·m per ampere in place of 2.1 (maker), and its results would not count for
   the robot as planned.
2. **Bearings of the drives.** The maker gives a radial load, 1.3 kN for the X4 and 2 kN for the X6, but no limit for
   tilting. The factors of 3.3 and 5.0 rest on the size of the roller circle: 35.5 mm for the X4, from the bearing's
   type name, and 55 mm for the X6, estimated.
3. **Load cell.** The one in the price list was not seen with its height. Ask before you order: 60 to 88 mm fit, and its
   threads must be at least 12 mm deep. How far it bends is assumed, 0.35 mm at its rated load, and that decides the
   delay of the locked arm.
4. **Insulators.** Two makers give threads 10 and 11 mm deep. The rig needs 9. How strong this size is was not found:
   the factor of 8.5 uses the strength of a smaller kind.
5. **Cork.** Friction of 0.25 to 0.5, wear, smell and grabbing are guesses. One table gives 0.35 for cork on iron. Try
   the brake with an X4 and 3 N·m first.
6. **Holes from a laser** may be up to a few tenths of a millimeter off or tapered. Not checked with a shop. Try each
   screw and pin by hand before you put the parts together.
7. **Heat.** 9 W/m²K for a painted plate and 5.5 for a bare one come from the usual formulas for still air and from
   tables of emissivity. The hold test measures the real value.
8. **Slot joints and screws** are taken as rigid. The real frame is softer, so the arm swings more slowly than
   calculated. The delay test measures that too.

## Other motors on this rig

The face plate has six M6 threads on a circle of 80 mm. The insulators hold any plate with four 9 mm holes in a square
of 130 mm. So one new plate and one new pair of spacers bring another motor onto the rig, for example a servo for the
head or the tail of the robot ([`robot/expression.yaml`](../../robot/expression.yaml)). Those make 2 N·m at most. Take a
smaller load cell for them, for example 5 kg: the one of 50 kg errs by 0.03 N·m in the 110 mm hole.

## Sources

- **Drives:** the maker's 3D models, data sheets and motor tables, read with
  [`cad/common/fetch_maker_files.py`](../common/fetch_maker_files.py). X4: data sheet of 8 August 2026. X6: motor table
  of 3 September 2026. Both give the moment of inertia without saying on which side of the gear.
- **Load cell:** [Phidgets' guide](https://phidgets.com/docs/Load_Cell_Guide) and
  [a shop's page](https://www.active-robots.com/steel-s-type-load-cell-50kg-c3.html) for creep, overload and cable.
  [Transcell BSA](https://www.transcell.com/wp-content/uploads/BSA-V18.7.pdf) for another one that fits.
- **Insulators:** sizes from [Baoan](https://baoanjsc.com.vn/products/standoff-busbar-insulator-china-sm-series-SM-35_524828_en.aspx)
  and [Tobins](https://www.tobins.com.au/TechInfo/SM_Busbar_Insulators.pdf), which also gives 27 N·m for the M8 screws.
- **Friction of cork:** [table at Engineers Edge](https://engineersedge.com/coeffients_of_friction.htm).
- **Die spring:** [Berger Tools R20-025](https://www.berger-tools.co.uk/Die_Springs/R_-_Red_Die_Spring_Iso10243_-_Heavy_Load/PartPage/R20-025/).
- **Emissivity:** [table at The Engineering ToolBox](https://www.engineeringtoolbox.com/emissivity-coefficients-d_447.html),
  0.77 for anodized aluminium, 0.09 for bare sheet.

All but the maker's files were read in search results, not on the pages themselves. Check them against the data sheet of
what you buy.
