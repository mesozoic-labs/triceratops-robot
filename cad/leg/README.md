# Left hind leg

**Status, December 2026: designed and checked on the computer. Not approved for purchase, not bought, not built.**
Every number here is calculated, estimated or from a data sheet. Nothing is measured. This version works, but it is
[too heavy for the robot](#mass): wait for the lighter one before you order.

One complete hind leg, from the plate that bolts to the robot down to the rubber sole. Three motors of the type
MyActuator RMD-X4-P36-36 move it. The guide and this page call such a motor with its gear and electronics a **drive**.

![The leg with the names of its parts](../../docs/guide/images/leg/overview.png)

- **Order it:** [measure the drives first](#before-you-order-measure-the-drives), then
  [the made parts](../../docs/guide/03-order-made-parts.md) and
  [the bought parts](../../docs/guide/10-order-the-leg.md)
- **Build it:** [chapter 11 of the guide](../../docs/guide/11-build-the-leg.md)
- **Wire it:** [chapter 12](../../docs/guide/12-wire-the-leg.md)
- **Zero and test it:** [chapter 13](../../docs/guide/13-zero-and-test-the-leg.md)
- **Files for the workshop:** [`machine/leg/`](../../machine/leg/) and [`print/leg/`](../../print/leg/). They are not in the
  repository yet, because the lighter leg will replace them. `python -m cad.leg.build` writes them on your computer

## How it works

<!-- made by cad/leg/build.py: joints -->

| Joint | Positive means | Free to move | Metal meets metal at | Torque that the software allows |
| --- | --- | --- | --- | --- |
| Hip roll | foot outward | -13.5° to 24° | -17° and 28° | 21 N·m |
| Hip pitch | foot back | -38° to 38° | -42° and 42° | 21 N·m |
| Knee | knee bends | -47° to 36° | -51° and 40° | 18.9 N·m |
| Ankle |  | -22° to 22°, metal, no rubber | the same | no drive, two springs |

<!-- end: joints -->

**Hip roll.** The spine TR-L-101 bolts to the robot. The roll drive sits at its rear end, a bearing at its front end.
Between the two hangs the yoke, and the whole leg swings sideways with it.

**Hip pitch.** The yoke is a box of five plates. The pitch drive sits on its inner side and turns the inner plate of
the upper link. The outer plate of the upper link turns in a bearing in the outer arm of the yoke.

![The hip module and the yoke, seen from the robot's side](../../docs/guide/images/leg/hip.png)

**Knee.** The knee drive sits outside on the upper link and turns a crank between its two plates. A rod hands the
motion on to the lower link. Both cranks are equally long, and the rod is as long as the way from the drive's axis to
the knee. So the knee turns exactly as far as its drive, with the same torque.

![Crank, rod and stops without the outer plate and the guards](../../docs/guide/images/leg/inside.png)

**Ankle and foot.** No drive. Two springs hold the foot level and let it tilt. The sole is printed from rubber and
stretched over its plate like a phone case, so you can change it in a minute. A round pocket in the foot takes a flat
load cell later. Until then a printed disc of the same size fills it.

**The drives only turn.** Opposite every output sits a bearing that carries the other half of the load.

**Stops.** Every joint ends at a stop close to its own axis: first a plug of urethane, which gives way, then metal on
metal. Crank and rod never take a blow from a stop. The [numbers](#stops) are below.

**Zero.** One 6 mm pin through two plates holds a joint exactly at zero while its drive is told where zero is. You
can do that with the leg complete.

**Both kinds of drive.** The leg is drawn for three X4. The rig decides whether hip pitch and knee need an X6 instead.
Both fit: [two to four parts change](#with-an-x6-at-hip-pitch-or-knee).

## Before you order: measure the drives

The parts fit the drives as the maker draws them. Nobody has compared those drawings with a real drive yet. The rig
([chapter 4](../../docs/guide/04-build-the-rig.md)) uses the same type of X4, so measure that one, **with its supply
off**, before you order anything for the leg. Two dowels of 3 mm, a few M3 screws, a caliper and a kitchen scale are
enough.

<!-- made by cad/leg/build.py: measure -->

| What | X4, expected | X6, expected | How |
| --- | --- | --- | --- |
| Type on the label | RMD-X4-P36-36-E-L | RMD-X6-P20-60-E | read it |
| Housing, diameter | 55 mm | 80 mm | caliper |
| Mounting face to the rear end | 58 mm | 64.5 mm | caliper |
| Hub, diameter and height over the mounting face | 35 mm, 3 mm | 53 mm, 3 mm | caliper |
| Threads in the housing | 6 × M3, 6 mm deep | 10 × M3, 6 mm deep, they start 3 mm deep | turn a screw in by hand |
| Threads in the hub | 6 × M3, 6 mm deep | 12 × M4, 5 mm deep | turn a screw in by hand |
| Pins of the housing | 2 holes 3 mm on a 48 mm circle | 2 pins 5 mm on a 72.5 mm circle | look |
| Over two dowels or pins of the housing | 51.00 mm | 77.50 mm | caliper |
| Pin holes of the hub | 3 holes 3 mm on a 26 mm circle | no holes | look |
| Over two dowels in the hub | 25.52 mm |  | caliper |
| Connectors, distance behind the mounting face | 45 to 56 mm | 45.5 to 56 mm | caliper |
| Connectors, angle from the pins of the housing | 45° | 25.5° | lay it on the printed drawing |
| Room that a plug with the start of its wires may take | 32 × 24 × 11 mm | 32 × 24 × 10.5 mm | push a plug in, drive unpowered |
| Mass | 360 g | 820 g | kitchen scale |

<!-- end: measure -->

Then print the drawing of the roll plate, [`machine/leg/`](../../machine/leg/) TR-L-102, on paper at 100 %. Check the
scale with a ruler and lay the drive on it. Screw holes, dowel holes and connectors have to line up.

**If a length, a hole or a thread differs by more than 0.1 mm**, correct it in
[`cad/common/drives.py`](../common/drives.py) and run the [commands below](#change-something). All parts follow. The
checks say what no longer fits.

**If only the connectors sit elsewhere**, the parts may still fit:

- Every drive also fits when it is turned by half a turn: dowels and screws meet their holes again.
- An X4 also fits in steps of 60°, but then without its two dowels. Its six screws hold it by friction, with the
  factor that the [table of joints](#friction-in-the-screwed-joints) gives.
- Whatever you choose, enter the new angle in `drives.py` and run the check. It keeps the room for both plugs of each
  drive free in every pose.

## Parts

### Made parts

For one left leg with three X4. The link opens the drawing, or for a printed part the 3D view. The last column is for
the right leg.

<!-- made by cad/leg/build.py: made parts -->

| Number | Part | Quantity | Material | Stock | Mass each | Right leg |
| --- | --- | --- | --- | --- | --- | --- |
| [TR-L-601](../../machine/leg/TR-L-601_foot_core.pdf) | Foot core | 1 | 6061-T6 aluminium, milled | 30 mm × 25 mm bar | 31 g | same |
| [TR-L-604](../../print/leg/TR-L-604_load_cell_dummy.stl) | Load cell dummy | 1 | PA12 nylon (MJF), printed |  | 2 g | same |
| [TR-L-602](../../machine/leg/TR-L-602_sole_carrier.pdf) | Sole carrier | 1 | 6061-T6 aluminium, milled | 4 mm plate | 26 g | same |
| [TR-L-603](../../print/leg/TR-L-603_sole.stl) | Sole | 2 | TPU (MJF), printed |  | 37 g | same |
| [TR-L-403](../../machine/leg/TR-L-403_rod_stud.pdf) | Rod stud | 1 | 4140 steel, turned | 8 mm hexagon bar | 19 g | same |
| [TR-L-501](../../machine/leg/TR-L-501_lower_link_outer_plate.pdf) | Lower link outer plate | 1 | 7075-T6 aluminium, milled | 3 mm plate | 37 g | same, as inner plate |
| [TR-L-503](../../machine/leg/TR-L-503_lower_link_core.pdf) | Lower link core | 1 | 7075-T6 aluminium, milled | 12 mm plate | 76 g | same |
| [TR-L-404](../../print/leg/TR-L-404_ball_spacer.stl) | Ball spacer | 4 | PA12 nylon (MJF), printed |  | 0.1 g | same |
| [TR-L-502](../../machine/leg/TR-L-502_lower_link_inner_plate.pdf) | Lower link inner plate | 1 | 7075-T6 aluminium, milled | 3 mm plate | 37 g | same, as outer plate |
| [TR-L-301](../../machine/leg/TR-L-301_upper_link_outer_plate_x4.pdf) | Upper link outer plate X4 | 1 | 7075-T6 aluminium, milled | 6 mm plate | 135 g | mirror image |
| [TR-L-206](../../machine/leg/TR-L-206_hub_disc.pdf) | Hub disc | 3 | 6061-T6 aluminium, turned | 40 mm round bar | 8 g | same |
| [TR-L-401](../../machine/leg/TR-L-401_crank_hub_half.pdf) | Crank, hub half | 1 | 7075-T6 aluminium, milled | 20 mm plate | 24 g | mirror image |
| [TR-L-402](../../machine/leg/TR-L-402_crank_bearing_half.pdf) | Crank, bearing half | 1 | 7075-T6 aluminium, milled | 12 mm plate | 17 g | mirror image |
| [TR-L-303](../../machine/leg/TR-L-303_stop_block.pdf) | Stop block | 3 | 6061-T6 aluminium, milled | 20 mm × 16 mm bar | 15 g | same |
| [TR-L-304](../../machine/leg/TR-L-304_stop_block_short_plug.pdf) | Stop block, short plug | 1 | 6061-T6 aluminium, milled | 20 mm × 16 mm bar | 16 g | same |
| [TR-L-302](../../machine/leg/TR-L-302_upper_link_inner_plate.pdf) | Upper link inner plate | 1 | 7075-T6 aluminium, milled | 6 mm plate | 127 g | mirror image |
| [TR-L-504](../../machine/leg/TR-L-504_knee_axle.pdf) | Knee axle | 1 | 7075-T6 aluminium, turned | 25 mm round bar | 27 g | same |
| [TR-L-701](../../print/leg/TR-L-701_front_guard_x4.stl) | Front guard X4 | 1 | PA12 nylon (MJF), printed |  | 32 g | mirror image |
| [TR-L-702](../../print/leg/TR-L-702_rear_strip.stl) | Rear strip | 1 | PA12 nylon (MJF), printed |  | 6 g | mirror image |
| [TR-L-705](../../print/leg/TR-L-705_knee_bumper_x4.stl) | Knee bumper X4 | 1 | TPU (MJF), printed |  | 15 g | same |
| [TR-L-102](../../machine/leg/TR-L-102_roll_plate.pdf) | Roll plate | 1 | 6061-T6 aluminium, milled | 6 mm plate | 67 g | mirror image |
| [TR-L-104](../../machine/leg/TR-L-104_roll_stop_block_outward.pdf) | Roll stop block, outward | 1 | 6061-T6 aluminium, milled | 14 or 15 mm plate | 13 g | mirror image |
| [TR-L-105](../../machine/leg/TR-L-105_roll_stop_block_inward.pdf) | Roll stop block, inward | 1 | 6061-T6 aluminium, milled | 14 or 15 mm plate | 13 g | mirror image |
| [TR-L-101](../../machine/leg/TR-L-101_hip_spine.pdf) | Hip spine | 1 | 6061-T6 aluminium, milled | 10 mm plate | 110 g | mirror image |
| [TR-L-201](../../machine/leg/TR-L-201_yoke_rear_wall.pdf) | Yoke rear wall | 1 | 7075-T6 aluminium, milled | 6 mm plate | 81 g | mirror image |
| [TR-L-209](../../machine/leg/TR-L-209_roll_stop_pad.pdf) | Roll stop pad | 1 | 6061-T6 aluminium, milled | 6 mm plate | 2 g | same |
| [TR-L-203](../../machine/leg/TR-L-203_pitch_drive_plate_x4.pdf) | Pitch drive plate X4 | 1 | 7075-T6 aluminium, milled | 6 mm plate | 77 g | mirror image |
| [TR-L-202](../../machine/leg/TR-L-202_yoke_front_wall.pdf) | Yoke front wall | 1 | 7075-T6 aluminium, milled | 6 mm plate | 37 g | mirror image |
| [TR-L-205](../../machine/leg/TR-L-205_yoke_top_plate.pdf) | Yoke top plate | 1 | 7075-T6 aluminium, milled | 6 mm plate | 45 g | mirror image |
| [TR-L-208](../../machine/leg/TR-L-208_trunnion.pdf) | Trunnion | 2 | 7075-T6 aluminium, turned | 50 mm round bar | 23 g | same |
| [TR-L-103](../../machine/leg/TR-L-103_front_bulkhead.pdf) | Front bulkhead | 1 | 6061-T6 aluminium, milled | 6 mm plate | 37 g | same |
| [TR-L-210](../../machine/leg/TR-L-210_yoke_outer_arm.pdf) | Yoke outer arm | 1 | 7075-T6 aluminium, milled | 6 mm plate | 52 g | mirror image |
| [TR-L-704](../../print/leg/TR-L-704_cable_guide.stl) | Cable guide | 1 | PA12 nylon (MJF), printed |  | 7 g | mirror image |
| [TR-L-708](../../print/leg/TR-L-708_cable_bracket.stl) | Cable bracket | 1 | PA12 nylon (MJF), printed |  | 21 g | mirror image |
| [TR-L-703](../../machine/leg/TR-L-703_knee_boot.pdf) | Knee boot | 1 | neoprene foam with fabric, cut with scissors | 2 mm wetsuit material | 17 g | same |

<!-- end: made parts -->

**The right leg** needs a mirror image of some parts. A workshop makes them from the same files: write "make mirrored"
next to the part number. A print service can do the same. All other parts, made and bought, fit both legs. Build the
lower link with rod and foot the same way for both (steps 1 to 5 of chapter 11). In the right leg its plate TR-L-501
looks inward and TR-L-502 outward.

### Bought parts

Screws, bearings, springs and the rest are listed in [`bill.json`](bill.json) and, with the step in which you need
them, in [chapter 11](../../docs/guide/11-build-the-leg.md).

### With an X6 at hip pitch or knee

These parts exist only for an X6. Do not order them before the rig has given its answer.

<!-- made by cad/leg/build.py: x6 parts -->

| Number | Part | Quantity | Material | Stock | Mass each | Right leg |
| --- | --- | --- | --- | --- | --- | --- |
| [TR-L-204](../../machine/leg/x6-option/TR-L-204_pitch_drive_plate_x6.pdf) | Pitch drive plate X6 | 1 | 7075-T6 aluminium, milled | 6 mm plate | 80 g | mirror image |
| [TR-L-207](../../machine/leg/x6-option/TR-L-207_hub_disc_x6.pdf) | Hub disc X6 | 1 | 7075-T6 aluminium, milled | 60 mm round bar | 23 g | same |
| [TR-L-305](../../machine/leg/x6-option/TR-L-305_upper_link_outer_plate_x6.pdf) | Upper link outer plate X6 | 1 | 7075-T6 aluminium, milled | 6 mm plate | 147 g | mirror image |
| [TR-L-707](../../print/leg/x6-option/TR-L-707_front_guard_x6.stl) | Front guard X6 | 1 | PA12 nylon (MJF), printed |  | 30 g | mirror image |
| [TR-L-706](../../print/leg/x6-option/TR-L-706_knee_bumper_x6.stl) | Knee bumper X6 | 1 | TPU (MJF), printed |  | 21 g | same |

<!-- end: x6 parts -->

What changes in the list, for each of the two places:

<!-- made by cad/leg/build.py: x6 changes -->

| X6 at the | Leave out | Take instead |
| --- | --- | --- |
| hip pitch | 1 × `TR-L-203`, 1 × `TR-L-206`, 6 × `ISO4762-M3x16-12.9`, 6 × `ISO4762-M3x8-12.9`, 2 × `ISO8734-3x10`, 1 × `RMD-X4-P36-36-E-L` | 1 × `TR-L-204`, 1 × `TR-L-207`, 12 × `ISO10642-M4x8-10.9`, 10 × `ISO4762-M3x10-12.9`, 6 × `ISO4762-M3x12-12.9`, 1 × `RMD-X6-P20-60-E` |
| knee | 1 × `TR-L-206`, 1 × `TR-L-301`, 1 × `TR-L-701`, 1 × `TR-L-705`, 4 × `ISO4762-M3x12-12.9`, 2 × `ISO4762-M3x8-12.9`, 2 × `ISO8734-3x10`, 1 × `RMD-X4-P36-36-E-L` | 1 × `TR-L-207`, 1 × `TR-L-305`, 1 × `TR-L-706`, 1 × `TR-L-707`, 12 × `ISO10642-M4x8-10.9`, 10 × `ISO4762-M3x10-12.9`, 1 × `RMD-X6-P20-60-E` |

<!-- end: x6 changes -->

**Assembly with an X6.** In the step that brings the drive's hub disc, screw TR-L-207 to the drive first, with the
countersunk M4 × 8 mm screws, threadlocker and 2 N·m. From then on this disc is the drive's output: the same three
dowels and the M3 screws go into it. An X6 has two pins on its housing, so the two 3 × 10 mm dowels of that drive are
left over.

**An X6 is stronger than this leg.** It can give 60 N·m for a moment. The leg is calculated for 36 N·m, so its limit
in the software has to be 36 N·m or less.

## What was checked

`python -m cad.leg.check` puts the leg together on the computer and tests it, with all four combinations of X4 and X6:

<!-- made by cad/leg/build.py: checked -->

| Drives | Result | Smallest gap between parts that move against each other |
| --- | --- | --- |
| Pitch X4, knee X4 | no problem | 0.5 mm, rear wall to outer plate |
| Pitch X6, knee X4 | no problem | 0.5 mm, rear wall to outer plate |
| Pitch X4, knee X6 | no problem | 0.5 mm, rear wall to outer plate |
| Pitch X6, knee X6 | no problem | 0.5 mm, rear wall to outer plate |

<!-- end: checked -->

It tests that

- every screw meets its thread or nut, reaches deep enough and does not touch the bottom;
- every dowel sits in both parts, and tight in only one of them;
- no two parts take the same room;
- at each step of the assembly a hex key reaches every screw, and every part has a way in;
- rubber and metal of each stop meet at the right angle, within 0.15°;
- nothing touches while roll, pitch, knee and ankle move through their whole range, up to metal on metal;
- both plugs of every drive have room in every pose;
- a bar of 6.2 mm, thinner than a child's finger, does not reach crank or rod from outside;
- the zero pins go through at zero and meet only their own holes;
- the cables keep clear of all parts and never bend tighter than 25 mm.

These are models compared with models. They cannot find a mistake in the maker's drawings or a badly made part.

### Smallest gaps

<!-- made by cad/leg/build.py: gaps -->

| Between | Smallest gap | Where |
| --- | --- | --- |
| rear wall to outer plate | 0.5 mm | roll 0, pitch 42, flexion 0, ankle 0 |
| rear wall to inner plate | 0.5 mm | roll 0, pitch 42, flexion 0, ankle 0 |
| top plate to outer plate | 0.5 mm | roll 0, pitch -42, flexion 0, ankle 0 |
| top plate to inner plate | 0.5 mm | roll 0, pitch -42, flexion 0, ankle 0 |
| drive plate to pitch disc | 0.9 mm | roll 0, pitch 25, flexion 0, ankle 0 |
| outer plate to knee disc | 0.9 mm | roll 0, pitch 0, flexion 36, ankle 0 |
| roll plate to stop pad | 0.9 mm | roll -17, pitch 0, flexion 0, ankle 0 |
| roll plate to roll disc | 0.9 mm | roll 13, pitch 0, flexion 0, ankle 0 |
| leg to the robot's middle plane | 1.6 mm | all poses |
| sole below the next part, at zero | 13.5 mm | all poses |
| sole below the next part, any pose | 8.5 mm | all poses |
| leg to the front leg | 20.4 mm | all poses |

Seen from the side, nothing on the lower leg and the foot is farther than 47.3 mm from the line knee to ankle. The
software counts on that when it keeps the front and the hind leg apart.

<!-- end: gaps -->

The gaps of 0.5 mm are at the metal stops and are meant to be that small.

### Strength

A factor of 2 means: twice the load would bend the part for good. The head of each column says which factor is
wanted. A number in brackets says where a row needs another one. The column "reversed" compares with what the material
endures without end, which is much less.

| Case | Load |
| --- | --- |
| peak | A hard landing: the floor pushes on the foot as hard as the drives can hold with 30 N·m each, in any direction and pose, up to three times the weight of the robot |
| stall | The same with 36 N·m, the most an X4 gives for a moment |
| foot | 250 N up, 100 N forward or back and 75 N sideways at the sole |
| stop | A joint runs into its rubber stop with 29 N·m |
| hard stop | The same with 73 N·m, as if the stop had no give. Nothing may break |
| reversed | 21 N·m back and forth, millions of times. The floor pushes with up to 1.5 times the weight of the robot |

<!-- made by cad/leg/build.py: strength -->

| Part | What is checked | Highest load | in case | peak (2) | stall (1.5) | foot (2) | stop (2) | hard stop (1) | reversed (1.5) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| TR-L-501 to 503 lower link | highest stress, finite elements | 64 MPa | reversed | 4.3 | 3.6 | 6.8 | 9.6 | 3.8 | 2.5 |
| TR-L-301, 302 upper link | highest stress, finite elements | 70 MPa | reversed | 3.7 | 3.1 | 4.9 | 8.6 | 3.4 | 2.3 |
| TR-L-201 to 205, 210 yoke | highest stress, finite elements | 70 MPa | reversed | 4.3 | 3.6 | 7.5 | 6.1 | 2.4 | 2.3 |
| Rod ends | static load rating | 4,143 N | hard stop | 5.2 | 4.3 (2) | 4.8 | 5.0 | 2.0 |  |
| TR-L-403 rod stud | buckling between the pins | 4,143 N | hard stop | 3.4 | 2.8 (2) | 3.2 | 3.3 | 1.3 |  |
| TR-L-403 rod stud | tension and pressure in the M6 thread | 55 MPa | reversed | 8.2 | 6.8 | 7.6 | 7.8 | 3.1 | 3.1 |
| Crank rod pin | bending | 169 MPa | reversed | 4.2 | 3.5 | 3.8 | 4.0 | 1.6 | 2.0 |
| Link rod pin | bending | 143 MPa | reversed | 4.9 | 4.1 | 4.5 | 4.7 | 1.9 | 2.3 |
| TR-L-401, 402 crank | pressure beside the pin | 27 MPa | reversed | 12.8 | 10.7 | 11.8 | 12.2 | 4.9 | 5.8 |
| TR-L-501, 502 link plates | pressure beside the rod pin | 46 MPa | reversed | 7.7 | 6.4 | 7.1 | 7.3 | 2.9 | 3.5 |
| TR-L-401 crank, hub half | bending of the arm | 41 MPa | reversed | 8.6 | 7.2 | 8.0 | 8.2 | 3.3 | 3.9 |
| TR-L-402 crank, bearing half | bending of the arm | 42 MPa | reversed | 8.4 | 7.0 | 7.8 | 8.0 | 3.2 | 3.8 |
| Crank core dowels | shear | 53 MPa | reversed | 7.6 | 6.3 | 4.8 | 7.9 | 3.1 | 3.6 |
| TR-L-401, 402 crank | pressure beside the core dowels | 33 MPa | reversed | 10.6 | 8.8 | 6.7 | 10.9 | 4.3 | 4.8 |
| Crank bearing 6804 | static load rating | 1,065 N | foot | 2.4 (1.5) | 2.0 (1.25) | 2.2 (1.5) | 2.2 (1.5) | 0.9 (no limit) |  |
| Hub dowels, roll | shear, if the screws hold nothing | 76 MPa | reversed | 5.3 | 4.4 | 4.0 | 5.5 | 2.2 | 2.5 |
| TR-L-201 rear wall | pressure beside the hub dowels | 40 MPa | reversed | 8.8 | 7.4 | 6.6 | 9.1 | 3.6 | 4.0 |
| Hub dowels, pitch | shear, if the screws hold nothing | 459 MPa | hard stop | 5.3 | 4.4 | 5.0 | 3.2 | 1.3 | 2.5 |
| TR-L-302 upper link, inner plate | pressure beside the hub dowels | 240 MPa | hard stop | 8.8 | 7.4 | 8.3 | 5.3 | 2.1 | 4.0 |
| Hub dowels, knee | shear, if the screws hold nothing | 76 MPa | reversed | 5.3 | 4.4 | 3.3 | 5.5 | 2.2 | 2.5 |
| TR-L-401 crank, hub half | pressure beside the hub dowels | 40 MPa | reversed | 8.8 | 7.4 | 5.6 | 9.1 | 3.6 | 4.0 |
| TR-L-501, 502 link plates | bending of the crank arm | 35 MPa | reversed | 10.0 | 8.3 | 9.3 | 9.6 | 3.8 | 4.5 |
| Knee bearings 6804 MAX | static load rating | 1,721 N | peak | 1.6 (1.5) | 1.4 (1.25) | 2.1 (1.5) | 2.3 (1.5) | 0.9 (no limit) |  |
| TR-L-504 knee axle | bending | 11 MPa | reversed | 30.7 | 26.9 | 41.4 | 45.0 | 17.9 | 14.6 |
| TR-L-501 to 503 lower link | bending and twist halfway down, by hand | 52 MPa | reversed | 6.7 | 5.6 | 9.2 | 18.0 | 7.2 | 3.0 |
| TR-L-301, 302 upper link | twist, in the rims beside the large bores, by hand | 46 MPa | reversed | 7.6 | 6.4 | 13.5 | 16.1 | 6.4 | 3.4 |
| M4 screws of the link core | shear, if friction holds nothing | 34 MPa | reversed | 10.7 | 8.9 | 33.2 | 27.5 | 10.9 | 3.4 |
| Ankle bushing | pressure, sideways load at one end | 55 MPa | peak | 4.6 | 3.8 | 10.6 |  |  |  |
| TR-L-602 sole carrier | bending, load at one end of the sole | 44 MPa | reversed | 3.4 | 3.1 | 5.7 |  |  | 2.2 |
| TR-L-303, 304 stop blocks | pressure of metal on metal | 8 MPa | hard stop |  |  |  | 90.4 | 35.9 |  |
| Stop block dowels | shear at the outer plate, if the screws hold nothing | 212 MPa | hard stop |  |  |  | 6.9 | 2.7 |  |
| TR-L-301 upper link, outer plate | pressure beside a stop dowel | 111 MPa | hard stop |  |  |  | 11.4 | 4.5 |  |
| TR-L-503 link core | shear of the four M4 screws per side beside the knee stops | 38 MPa | hard stop |  |  |  | 34.5 | 13.7 |  |
| TR-L-201 rear wall | bending of the stop nose | 173 MPa | hard stop |  |  |  | 7.3 | 2.9 |  |
| Roll stop dowels | shear, if the screws hold nothing | 145 MPa | hard stop |  |  |  | 10.0 | 4.0 |  |
| TR-L-102 roll plate | pressure beside a stop dowel | 76 MPa | hard stop |  |  |  | 9.1 | 3.6 |  |
| Outer arm bearing 6804 | static load rating | 924 N | peak | 2.5 (1.5) | 2.1 (1.25) | 4.3 (1.5) | 4.8 (1.5) | 1.9 (no limit) |  |
| Pitch drive | maker's radial load on its own bearing | 1,135 N | peak | 1.1 (1) | 1.0 (no limit) | 2.5 (1) | 2.7 (1) | 1.1 (no limit) |  |
| Front roll bearing 6804 | static load rating | 509 N | peak | 4.6 (1.5) | 3.8 (1.25) | 5.8 (1.5) | 5.4 (1.5) | 2.2 (no limit) |  |
| Roll drive | maker's radial load on its own bearing | 621 N | stop | 2.8 (1) | 2.4 (no limit) | 3.3 (1) | 2.1 (1) | 0.8 (no limit) |  |
| TR-L-210 outer arm | bending, as if only the top plate held it | 8 MPa | reversed | 44.0 | 36.7 | 75.9 | 83.5 | 33.2 | 19.9 |
| TR-L-208 trunnion | bending of the journal | 8 MPa | reversed | 45.0 | 37.5 | 77.5 | 85.2 | 33.9 | 20.3 |
| TR-L-201 rear wall | bending beside the hub | 8 MPa | reversed | 42.3 | 35.2 | 50.7 | 57.3 | 22.8 | 19.9 |
| Dowels rear wall to drive plate | shear, if the screws hold nothing | 90 MPa | reversed | 4.1 | 3.6 | 6.1 | 7.1 | 2.8 | 2.1 |
| TR-L-203 drive plate | pressure beside these dowels | 35 MPa | reversed | 9.2 | 7.9 | 13.5 | 15.9 | 6.3 | 4.5 |
| Dowels front wall to drive plate | shear, if the screws hold nothing | 59 MPa | reversed | 6.6 | 5.7 | 7.6 | 7.2 | 2.8 | 3.2 |
| Dowels roll plate to spine | shear, if the screws hold nothing | 509 MPa | hard stop | 3.9 | 3.2 | 3.0 | 2.9 | 1.1 | 1.8 |
| TR-L-102 roll plate | pressure beside these dowels | 267 MPa | hard stop | 3.5 | 2.9 | 2.8 | 2.6 | 1.0 | 1.8 |
| TR-L-102 roll plate | bending beside the spine | 32 MPa | hard stop | 28.2 | 23.5 | 21.5 | 21.7 | 8.6 | 14.1 |
| M6 screws of the hip interface | pull on one slot nut | 1,109 N | peak | 3.6 | 3.0 | 4.7 | 10.2 | 4.1 |  |

<!-- end: strength -->

"Finite elements" means that the whole link was calculated in one piece, with the program CalculiX. All other rows are
calculated by hand formulas in [`strength.py`](strength.py) from the dimensions of the model.

"No limit" stands where a bearing may get small dents. After a blow against a stop, turn the joint by hand without
power. If it runs rough, change the bearing.

The weight of the robot is taken as the 15.5 kg of [`robot.yaml`](../../robot/robot.yaml). Four legs like this one bring
it to about 20 kg, see [Mass](#mass). Then no factor falls by more than a quarter, and most stay the same, because the
torque of the drives sets the load. All of them stay above what is wanted.

### Friction in the screwed joints

What the screws hold by friction alone, compared with the peak load. Below 1 the dowels take the rest. They are strong
enough to take everything, see the rows with "dowels" above. Calculated with a friction coefficient of 0.15, which has
not been tried.

<!-- made by cad/leg/build.py: grip -->

| Joint | Screws | Tighten to | Friction holds, peak load = 1 | Dowels that carry it alone |
| --- | --- | --- | --- | --- |
| Housing of the roll drive | 6 × M3 | 1.4 N·m | 1.68 | 2 × 3 mm |
| Housing of the pitch drive | 6 × M3 | 1.4 N·m | 1.68 | 2 × 3 mm |
| Housing of the knee drive | 6 × M3 | 1.4 N·m | 1.68 | 2 × 3 mm |
| Hub of the roll drive | 6 × M3 | 1.4 N·m | 0.91 | 3 × 3 mm |
| Hub of the pitch drive | 6 × M3 | 1.4 N·m | 0.91 | 3 × 3 mm |
| Hub of the knee drive | 4 × M3 | 1.4 N·m | 0.61 | 3 × 3 mm |
| Rear wall to drive plate | 5 × M3 | 1.4 N·m | 0.68 | 2 × 3 mm |
| Front wall to drive plate | 4 × M3 | 1.4 N·m | 0.92 | 2 × 3 mm |
| Outer arm to top plate and rear wall | 8 × M3 | 1.4 N·m | 2.10 | none |
| Top plate to drive plate | 4 × M3 | 1.4 N·m | 1.52 | none |
| Roll plate to spine | 3 × M4 | 3 N·m | 0.72 | 2 × 4 mm |
| Front bulkhead to spine | 3 × M4 | 3 N·m | 1.17 | 2 × 4 mm, after 0.1 mm |
| Lower link plates on their core | 10 × M4 | 2 N·m | 0.88 | the countersinks |
| Stop block, for 29 N·m on a stop | 1 × M4, two faces | 3 N·m | 1.07 | 1 × 4 mm |

<!-- end: grip -->

### Stops

<!-- made by cad/leg/build.py: stops -->

| Stop | Metal meets metal at | Rubber touches | Squashed by | Force | Torque | Energy |
| --- | --- | --- | --- | --- | --- | --- |
| Pitch, foot back | 42° | 4° earlier | 2.25 of 8 mm | 951 N | 34 N·m | 1.1 J |
| Pitch, foot forward | -42° | 4° earlier | 2.25 of 8 mm | 951 N | 34 N·m | 1.1 J |
| Knee bent | 40° | 4° earlier | 2.25 of 8 mm | 951 N | 35 N·m | 1.1 J |
| Knee straight | -51° | 4° earlier | 1.60 of 5.5 mm | 1162 N | 32 N·m | 0.9 J |
| Roll, foot outward | 28° | 4° earlier | 2.77 of 10 mm | 958 N | 38 N·m | 1.0 J |
| Roll, foot inward | -17° | 3.5° earlier | 2.43 of 10 mm | 746 N | 30 N·m | 0.7 J |

<!-- end: stops -->

Force, torque and energy are what the rubber has taken when metal meets metal, calculated for a slow push. When the
power fails, the robot drops onto the stops of its four knees, and about 5 J arrive there (December 2026 review), so
1.25 J at each. The plug takes most of that, the metal the rest. More is not possible within 4 degrees unless the plug
pushes much harder than the 29 N·m that the joint is meant to feel.

### Zero pins

<!-- made by cad/leg/build.py: zero -->

| Pin | Distance from the joint | Off by, root of the sum of squares | Off by, if all tolerances add up |
| --- | --- | --- | --- |
| Roll | 58 mm | 0.04° | 0.12° |
| Pitch | 48 mm | 0.05° | 0.14° |
| Knee | 50 mm | 0.05° | 0.13° |

<!-- end: zero -->

The first of the two angles is the likely one. The second needs every tolerance at its limit and all of them in the
same direction.

### Cables

Three pieces of cable cross a joint. They hang free in a bow and are held at both ends. The calculation treats them as
elastic rods.

<!-- made by cad/leg/build.py: cables -->

| Free piece | Drives | Length between the ties | Tightest bend, radius | The same if it is 5 mm too long or too short |
| --- | --- | --- | --- | --- |
| knee drive to guide | X4 at pitch and knee | 125 mm | 31 mm | 30 mm |
| guide to bracket | X4 at pitch and knee | 110 mm | 29 mm | 27 mm |
| pitch drive to bracket | X4 at pitch and knee | 115 mm | 28 mm | 26 mm |
| knee drive to guide | X6 at pitch and knee | 115 mm | 28 mm | 26 mm |
| guide to bracket | X6 at pitch and knee | 110 mm | 29 mm | 27 mm |
| pitch drive to bracket | X6 at pitch and knee | 120 mm | 26 mm | 24 mm |

<!-- end: cables -->

The wires that end at the drives, laid along the leg, are this long:

<!-- made by cad/leg/build.py: wires -->

| Wires | From, to | Way along the leg | Cut to | In `electrical/wiring.yaml` |
| --- | --- | --- | --- | --- |
| 613, 614 | JP, JN to P17, roll drive | 342 mm | 380 mm | 300 mm, **too short** |
| 615, 616 | JP, JN to P18, pitch drive | 215 mm | 250 mm | 300 mm |
| 617, 618 | JP, JN to P19, flexion drive | 429 mm | 460 mm | 550 mm |
| 621, 622 | P17 to P18 | 505 mm | 540 mm | 350 mm, **too short** |
| 623, 624 | P18 to P19 | 547 mm | 580 mm | 400 mm, **too short** |

<!-- end: wires -->

### Heat

A drive that holds still under load gets warm. How much it can hold for long depends on how well its mount gives the
heat to the air. The motor rig will measure what a drive holds on the rig's own plate. The leg cools less than that
plate, and least of all at the hind knee:

<!-- made by cad/leg/build.py: heat -->

| Mount | Drive | Watts for each degree above the room | at worst | Torque it holds, the rig = 100 % | at worst |
| --- | --- | --- | --- | --- | --- |
| Plate of the motor rig | X4 | 0.68 |  | 100 % |  |
| Plate of the motor rig | X6 | 0.66 |  | 100 % |  |
| Hip pitch | X4 | 0.56 | 0.52 | 97 % | 95 % |
| Hip pitch | X6 | 0.58 | 0.53 | 96 % | 94 % |
| Hind knee | X4 | 0.49 | 0.44 | 94 % | 91 % |
| Hind knee | X6 | 0.53 | 0.47 | 94 % | 90 % |

<!-- end: heat -->

Calculated by [`leg_heat.py`](../rig/leg_heat.py) for bare, anodized plates in a room without wind. "At worst" means
that the plates touch each other poorly and that the air between the two plates of the upper link hardly moves. The
outer plate carries the knee drive and meets the inner one only at the four stop blocks: the inner one stays cooler and
helps less. Leave the plates bare. A skin over them needs openings and a new calculation.

After a change of the plates, run `python -m cad.rig.leg_heat` and put its numbers into `LEG` in
[`calc.py`](../rig/calc.py). It finds the plates by their names in `assembly.py`.

## Mass

<!-- made by cad/leg/build.py: masses -->

| Moves together | Made parts, g | Bought parts, g | Drive, g | **All, g** | Center of mass x, y, z, mm | Training model, g | Its center of mass |
| --- | ---: | ---: | ---: | ---: | --- | ---: | --- |
| Hip module | 260 | 85 | 360 | **705** | -46, -80, 0 | 448 | -71, -71, 0 |
| Yoke | 335 | 71 | 360 | **765** | -4, -35, 4 | 384 | -1, -49, 0 |
| Upper link | 476 | 192 | 360 | **1029** | 63, 18, -73 | 588 | 58, 2, -68 |
| Lower link | 177 | 65 | 0 | **242** | 73, 1, -198 | 144 | 75, -9, -196 |
| Foot | 96 | 12 | 0 | **107** | 0, 0, -303 | 90 | 0, 0, -296 |
| **Whole leg** | 1343 | 425 | 1080 | **2848** | | 1654 | |

<!-- end: masses -->

Positions are in millimeters from the hip pitch axis: x forward, y outward, z up. Crank and rod count with the upper
link. Cables, grease and the knee boot are missing. [`masses.json`](masses.json) has the same with moments of inertia,
for the simulation.

**The leg is too heavy for the robot.** From yoke to sole it weighs about 1.4 kg without drives. The aim was 1.0 kg,
and the robot of the [December 2026
review](https://github.com/mesozoic-labs/mesozoic-labs/blob/main/docs/reviews/TRICERATOPS_60CM_BUILD_REVIEW_2026_12.md)
walked with 0.5 kg. Four such legs bring it to about [20 kg instead of 15.5 kg](../../simulation/CHANGES.md)
(calculated). The review expects that a hind knee gets too warm from about 16 kg on. A lighter version is being worked
on. The factors above show where there is room.

On a stand the weight does no harm. This version takes an X4 or an X6, its plates are closed against fingers, and
nothing in it is thinner than a workshop likes.

## What can pinch or burn

- **At the hip, between the upper link and the walls of the yoke.** The gaps close at the end of the pitch range and
  no guard covers them. The same holds for the nose of the yoke between the two roll stops.
- **Between foot and lower link.** Only the ankle springs push here, with about 40 N each. That hurts, but no more.
- **Drives and their plates** get hot. By the maker's data an X4 is 71 K warmer than the room after 90 minutes at
  8.5 N·m.
- **A drive that has power can move at any time.** Keep both hands off the leg and the stop button within reach. The
  guards protect a hand that slips. They are not made to hold on to.

## What is still open

- **Nothing has been compared with a real part.** Drives, connectors and plugs are drawn from the maker's drawings.
- **Rod ends:** the tolerance of the bore and the collar of 13 mm are not confirmed. The dowels have to be pressed in.
- **Ankle bushing:** the dowel may be a little too tight in it. If the foot does not swing freely, polish the dowel
  with fine emery cloth.
- **Load cell TE FX29:** its button, cable exit and order code are not confirmed. Leave the dummy disc in until then.
- **Urethane plugs** are calculated for a slow push. A fast blow makes rubber harder, how much is not known. Look at
  the plugs after every hard stop and cut new ones when they are torn.
- **Tightening torques** are calculated and have not been tried on a real joint.
- **Cables** bend in the calculation with an estimated stiffness. The last step of the assembly asks you to try every
  joint by hand.
- **Threads in the edges of 6 mm plates** leave 1.5 mm of metal on each side. That is common for M3, but cross-thread
  one and the plate is lost. Start these screws by hand.
- **Fall on the side:** the bumper on the knee drive takes the first touch. How much it takes has not been calculated.
- **Right leg:** a front guard that is made mirrored shows the engraved words mirrored. It needs a file of its own
  before anybody orders a right leg.

## Change something

You need the [environment for the CAD programs](../README.md#install). Run everything from the root of the repository.

| Command | What it does | Takes about |
| --- | --- | --- |
| `python -m cad.leg.check --quick` | all tests of the leg with three X4, in larger steps | 5 minutes |
| `python -m cad.leg.check` | the same with all drives and in smaller steps, writes `check.json` | 15 minutes |
| `python -m cad.leg.stress` | finite elements, writes `stress.json` | 30 minutes |
| `python -m cad.leg.strength` | the tables of strength, friction and stops | 1 minute |
| `python -m cad.leg.cables` | free pieces of cable and lengths of the wires | 1 minute |
| `python -m cad.leg.masses` | the table of masses | 1 minute |
| `python -m cad.leg.build` | all files for the workshop, the lists and the tables on this page | 5 minutes |
| `xvfb-run -a python -m cad.leg.pictures` | the pictures | 10 minutes |
| `python -m pytest cad/tests/test_leg.py` | a short test of everything | 1 to 2 minutes |

`build` writes nothing as long as `check.json` or `stress.json` belong to an older leg, or a factor is too low.

| File | What is in it |
| --- | --- |
| [`layout.py`](layout.py) | where the axes and the layers of plates are |
| [`model.py`](model.py) | every made part |
| [`bought.py`](bought.py) | bought parts that only the leg uses, and what the steps need besides parts |
| [`assembly.py`](assembly.py) | where each part sits, and in which step it comes |
| [`steps.py`](steps.py) | the steps in words, every screw with its torque |
| [`cables.py`](cables.py) | how the cables lie and bend |
| [`check.py`](check.py), [`sweep.py`](sweep.py) | the tests |
| [`strength.py`](strength.py), [`stress.py`](stress.py) | loads, hand formulas, finite elements |
| [`masses.py`](masses.py), [`build.py`](build.py), [`pictures.py`](pictures.py) | what their names say |

## Where the numbers come from

- **Drives:** the maker's drawings and 3D models, see [`cad/common/drives.py`](../common/drives.py).
- **Axes, ranges, torques:** [`robot/robot.yaml`](../../robot/robot.yaml), which follows the December 2026 review.
- **Loads:** the simulations in the same review. The first steps of an untuned trot loaded a foot with 3.8 to 4.8
  times the weight of the robot, a controller in training with 2.2 times. The table above counts on 3 times.
- **Aluminium:** 6061-T6 yields at 276 MPa and endures 96.5 MPa back and forth, 7075-T6 503 and 159 MPa (handbook
  values for 500 million cycles).
- **Bearings 6804:** calculated with a static load of 2,320 N (SKF 61804). Other makers name more, such as
  [NSK](https://www.nsk.com/engineering/6804zzp6-apn.html) with 2,470 N. The knee takes a type with more balls and
  2.7 kN ([Enduro 6804 LLU MAX](https://www.bike24.com/p2174401.html)).
- **Rod ends SKF SI 6 E and SIL 6 E:** static load 8.15 kN
  ([RS](https://uk.rs-online.com/web/p/rod-ends/0463328)).
- **Ankle springs:** 1.25 × 11.25 × 29.5 mm, 4.51 N/mm
  ([RS](https://docs.rs-online.com/5c60/A700000007511992.pdf)).
- **Urethane:** 33 to 40 MPa for 90 to 95 Shore A
  ([Fibro](https://static.shop.fibro.com/assets/PL/document/246_6_english.pdf),
  [Meusburger](https://www.meusburger.com/en-gb/1000233872)).
- **Load cell TE FX29:** 19.7 mm across and 4.95 mm high
  ([TE](https://www.te.com/content/dam/te-com/documents/sensors/global/Channel/fx29-ecard.pdf)).

Several of these pages could not be opened, and their values come from what a search engine showed of them. Compare
them with the data sheet of the part that you buy.
