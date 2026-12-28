# Left hind leg

**Status, December 2026: designed and checked on the computer. Not approved for purchase, not bought, not built.**
Every number here is calculated, simulated, estimated or from a data sheet. Nothing is measured.

<!-- made by cad/leg/build.py: risk -->

**Open risk: the bearings inside the drives.** When the robot stumbles, the bearing at the output of the knee drive gets
1,973 N from the side and the one of the hip pitch drive 2,025 N (calculated from simulated stumbles). The maker allows
1,300 N: the factors are 0.66 and 0.64, and they should be 1 or more. Nothing in the leg can change that, and nobody
publishes what such a bearing stands once in a while. **The first leg on the stand shows it.** Order the drives of the
other legs after that.

The maker sells the same drive with a crossed roller bearing, RMD-X4-P36-36-E, for $321 instead of $269 (its shop page
of 24 December 2026). It allows 1,500 N, so the factors would be 0.76 and 0.74. But it turns harder when something
pushes from outside, 1.14 instead of 0.2 N·m, and whether it fits the same holes is not known. The leg is not drawn for
it.

**Made for a robot of up to 20.4 kg.** With the electric parts chosen so far the robot comes to about 20 kg
(calculated): [how heavy it may be](../../hardware/triceratops_build/LOADS_AND_WEIGHT.md). The loads were simulated with
18.5 kg. For 20.4 kg a stumble is counted 10 % harder, and everything else in the leg still keeps the factor it needs
(calculated). The two bearings above get worse: 0.60 and 0.58. The 10 % are an average: single stumbles of a robot of
20.3 kg hit its hips up to 1.3 times as hard (simulated). Then small spots yield, in the foot and beside pins, dowels
and stop blocks, and nothing breaks (calculated). In a robot that is heavier still, two things give way first. From
20.9 kg on, the bearing inside the pitch drive misses its factor at the highest torque of the drives (calculated). And
in a fall on the side the bumper round the knee drive is used up, so that metal hits the floor (simulated).

<!-- end: risk -->

One complete hind leg, from the plate that bolts to the robot down to the rubber sole. Three motors of the type
MyActuator RMD-X4-P36-36 move it. The guide and this page call such a motor with its gear and electronics a **drive**.

![The leg with the names of its parts](../../docs/guide/images/leg/overview.png)

- **Order it:** [measure the drives first](#before-you-order-measure-the-drives), then
  [the made parts](../../docs/guide/03-order-made-parts.md) and
  [the bought parts](../../docs/guide/10-order-the-leg.md)
- **Build it:** [chapter 11 of the guide](../../docs/guide/11-build-the-leg.md). Until that chapter is written, the same
  steps with their pictures are in [ASSEMBLY.md](ASSEMBLY.md)
- **Wire it:** [chapter 12](../../docs/guide/12-wire-the-leg.md)
- **Zero and test it:** [chapter 13](../../docs/guide/13-zero-and-test-the-leg.md)
- **Files for the workshop:** [`machine/leg/`](../../machine/leg/) and [`print/leg/`](../../print/leg/). In both, the
  folder `right` holds the parts of a right leg and `x6-option` those for a stronger knee drive

## How the leg got lighter

This leg replaces a heavier one that was never built. The old one weighed 1.4 kg from the yoke to the sole, without its
drives. Four such legs would have made the robot too heavy for its own hind knees: they would have got too warm on a
long walk (simulated). So the leg was drawn again.

![The heavier leg and this one, drawn at the same scale](../../docs/guide/images/leg/lighter.png)

<!-- made by cad/leg/build.py: lighter -->

|  | Before | Now | Change |
| --- | --- | --- | --- |
| From the yoke to the sole, without drives | 1,423 g | 961 g | -32 % |
| Hip module, without its drive | 345 g | 238 g | -31 % |
| Whole leg with three X4 | 2,848 g | 2,279 g | -20 % |
| Parts to make, different ones | 35 | 27 | -23 % |
| Screws | 118 | 95 | -19 % |
| Made parts of the first leg, likely price, estimated | $1,726 | $1,446 | -16 % |
| Cooling of the knee drive, watts for each degree above the room | 0.49 | 0.51 | +4 % |
| Cooling of the pitch drive, watts for each degree above the room | 0.56 | 0.56 | 0 % |
| Cooling of the roll drive, watts for each degree above the room | 0.43 | 0.39 | -11 % |

<!-- end: lighter -->

**What made it lighter:**

- **Pockets where the metal does nothing.** Finite elements show where the load runs. Ribs stay there, and between them
  a floor of 1.2 or 1.5 mm.
- **Lined bushings on hardened pins** instead of ball bearings, axles and rod ends. They are small, stand blows better,
  and each costs a few dollars.
- **One printed foot** with its springs hidden inside, instead of two milled parts.
- **Stops in a small frame and a block of metal** that also hold the two plates of the thigh apart. The rubber rods lie
  in grooves and need no screws.
- **A crank of 32 mm** instead of 28 mm. The rod pulls an eighth less, and with it everything it pulls on.
- **The hip module in 7075** instead of 6061. That alloy costs more and takes almost twice the load.

**What was given up for it:**

- **The load cell in the foot.** There is no round pocket for it any more. [A second foot](#a-foot-that-measures) could
  take one later.
- **A hard sole.** The old one was printed from TPU. The new one is soft, so that it takes the sting out of a stumble,
  but it will [wear faster](#the-sole). You cast it yourself, and a new one costs a few dollars of rubber.
- **An X6 at the hip pitch.** Only the knee still takes the stronger drive.
- **Thick plates.** A workshop has to hold floors of 1.2 mm. The pages of the shops name [least walls, mostly 0.8 mm,
  but no least floor](#where-the-numbers-come-from), so ask before you order. If all floors come out 0.1 mm thicker, the
  leg gets about 10 g heavier (calculated).
- **Joints that come apart.** Two pins are glued in, one in the crank and one in the lower link. A worn one means a new
  part: heat that softens the glue would soften the metal too.
- **A stiffer leg.** The floor pushes with 250 N from below and 75 N from the side: then the metal parts let the foot
  move by about 6 mm, 1.4 to 1.7 times as far as in the old leg (calculated).
- **A tenth of the cooling at the roll drive** (calculated). Its plate is smaller. This drive works least of the three.

## How it works

<!-- made by cad/leg/build.py: joints -->

| Joint | Positive means | Free to move | Metal meets metal at | Torque that the software allows |
| --- | --- | --- | --- | --- |
| Hip roll | foot outward | -13.5° to 24° | -17° and 28° | 21 N·m |
| Hip pitch | foot back | -38° to 38° | -42° and 42° | 21 N·m |
| Knee | knee bends | -47° to 36° | -51° and 40° | 18.9 N·m |
| Ankle |  | -22° to 22°, metal, no rubber | the same | no drive, two springs |

<!-- end: joints -->

**Hip roll.** The spine TR-L-101 bolts to the robot. The roll drive sits at its rear end. At its front end a short stub
axle turns in a lined bushing. Between the two hangs the yoke, and the whole leg swings sideways with it.

**Hip pitch.** The yoke is a box of five plates. The pitch drive sits on its inner side and turns the inner plate of
the upper link. The outer plate of the upper link carries the second stub axle. It turns in the outer arm of the yoke.

![The hip module and the yoke, seen from the robot's side](../../docs/guide/images/leg/hip.png)

**Knee.** The knee drive sits outside on the upper link and turns a crank between its two plates. A rod hands the
motion on to the lower link. Both cranks are equally long, and the rod is as long as the way from the drive's axis to
the knee. So the knee turns exactly as far as its drive, with the same torque.

![Crank, rod and stops without the outer plate and the guards](../../docs/guide/images/leg/inside.png)

**Lower link.** An open box, milled from one side, with a cover screwed on. Closed like that it twists far less than an
open one.

**Ankle and foot.** No drive. The foot is printed from nylon. Two springs lie inside it, one in front of the end of the
lower link and one behind. They hold the foot level and let it tilt. The sole is cast from soft urethane and
stretched over the foot, so you can change it in a minute without tools.

**The drives do not carry the leg alone.** Opposite every output sits a plain bushing with a dry lining. It takes a part
of the load off the bearing inside the drive and needs no grease.

**Stops.** Every joint ends at a stop close to its own axis: first a rod of urethane, which gives way, then metal on
metal. Crank and rod never take a blow from a stop. The [numbers](#stops) are below.

**A fall on the side.** The robot lands on the soft bumper round the knee drive. Its hollow columns buckle and give way.

**Zero.** One 6 mm pin through two plates holds a joint at zero, [within about 0.1°](#zero-pins), while its drive is
told where zero is. You can do that with the leg complete.

**Both kinds of drive.** The leg is drawn for three X4. The rig decides whether the knee needs an X6 instead.
It fits: [three parts change](#with-an-x6-at-the-knee). At the hip pitch an X6 does not fit. If the rig should ask for
one there as well, the last answer in [its table](../rig/README.md#what-the-answers-decide), this leg has to be drawn
again.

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
the right leg: a mirror image has a file of its own, with the words on it the right way round.

<!-- made by cad/leg/build.py: made parts -->

| Number | Part | Quantity | Material | Stock | Mass each | Right leg |
| --- | --- | --- | --- | --- | --- | --- |
| [TR-L-501](../../machine/leg/TR-L-501_lower_link_box.pdf) | Lower link, box | 1 | 7075-T6 aluminium, milled | 16 mm plate | 74 g | [TR-L-501R](../../machine/leg/right/TR-L-501R_lower_link_box_right_leg.pdf) |
| [TR-L-403](../../machine/leg/TR-L-403_rod.pdf) | Rod | 1 | 7075-T6 aluminium, milled | 12 mm plate | 17 g | the same |
| [TR-L-502](../../machine/leg/TR-L-502_lower_link_cover.pdf) | Lower link, cover | 1 | 7075-T6 aluminium, milled | 3 mm plate | 26 g | [TR-L-502R](../../machine/leg/right/TR-L-502R_lower_link_cover_right_leg.pdf) |
| [TR-L-601](../../print/leg/TR-L-601_foot.stl) | Foot | 1 | PA12 nylon (MJF), printed |  | 32 g | the same |
| [TR-L-603](../../machine/leg/TR-L-603_sole.pdf) | Sole | 2 | Polyurethane, 40 Shore A, cast |  | 31 g | the same |
| [TR-L-301](../../machine/leg/TR-L-301_upper_link_outer_plate_x4.pdf) | Upper link outer plate X4 | 1 | 7075-T6 aluminium, milled | 6 mm plate | 128 g | [TR-L-301R](../../machine/leg/right/TR-L-301R_upper_link_outer_plate_x4_right_leg.pdf) |
| [TR-L-401](../../machine/leg/TR-L-401_crank_x4.pdf) | Crank X4 | 1 | 7075-T6 aluminium, milled | 30 mm plate | 30 g | [TR-L-401R](../../machine/leg/right/TR-L-401R_crank_x4_right_leg.pdf) |
| [TR-L-306](../../machine/leg/TR-L-306_upper_link_frame.pdf) | Upper link frame | 1 | 7075-T6 aluminium, milled | 30 mm plate | 54 g | the same |
| [TR-L-304](../../machine/leg/TR-L-304_stop_block_straight_knee.pdf) | Stop block, straight knee | 1 | 7075-T6 aluminium, milled | 20 mm × 30 mm bar | 12 g | the same |
| [TR-L-302](../../machine/leg/TR-L-302_upper_link_inner_plate.pdf) | Upper link inner plate | 1 | 7075-T6 aluminium, milled | 6 mm plate | 101 g | [TR-L-302R](../../machine/leg/right/TR-L-302R_upper_link_inner_plate_right_leg.pdf) |
| [TR-L-701](../../print/leg/TR-L-701_front_guard.stl) | Front guard | 1 | PA12 nylon (MJF), printed |  | 12 g | the same |
| [TR-L-705](../../print/leg/TR-L-705_knee_bumper_x4.stl) | Knee bumper X4 | 1 | TPU (MJF), printed |  | 30 g | the same |
| [TR-L-102](../../machine/leg/TR-L-102_roll_plate.pdf) | Roll plate | 1 | 7075-T6 aluminium, milled | 6 mm plate | 56 g | [TR-L-102R](../../machine/leg/right/TR-L-102R_roll_plate_right_leg.pdf) |
| [TR-L-104](../../machine/leg/TR-L-104_roll_stop_block_outward.pdf) | Roll stop block, outward | 1 | 7075-T6 aluminium, milled | 14 or 15 mm plate | 9 g | [TR-L-104R](../../machine/leg/right/TR-L-104R_roll_stop_block_outward_right_leg.pdf) |
| [TR-L-105](../../machine/leg/TR-L-105_roll_stop_block_inward.pdf) | Roll stop block, inward | 1 | 7075-T6 aluminium, milled | 14 or 15 mm plate | 9 g | [TR-L-105R](../../machine/leg/right/TR-L-105R_roll_stop_block_inward_right_leg.pdf) |
| [TR-L-101](../../machine/leg/TR-L-101_hip_spine.pdf) | Hip spine | 1 | 7075-T6 aluminium, milled | 10 mm plate | 73 g | [TR-L-101R](../../machine/leg/right/TR-L-101R_hip_spine_right_leg.pdf) |
| [TR-L-201](../../machine/leg/TR-L-201_yoke_rear_wall.pdf) | Yoke rear wall | 1 | 7075-T6 aluminium, milled | 6 mm plate | 65 g | [TR-L-201R](../../machine/leg/right/TR-L-201R_yoke_rear_wall_right_leg.pdf) |
| [TR-L-209](../../machine/leg/TR-L-209_roll_stop_pad.pdf) | Roll stop pad | 1 | 6061-T6 aluminium, milled | 6 mm plate | 2 g | the same |
| [TR-L-203](../../machine/leg/TR-L-203_pitch_drive_plate.pdf) | Pitch drive plate | 1 | 7075-T6 aluminium, milled | 6 mm plate | 52 g | [TR-L-203R](../../machine/leg/right/TR-L-203R_pitch_drive_plate_right_leg.pdf) |
| [TR-L-202](../../machine/leg/TR-L-202_yoke_front_wall.pdf) | Yoke front wall | 1 | 7075-T6 aluminium, milled | 5 mm plate | 37 g | [TR-L-202R](../../machine/leg/right/TR-L-202R_yoke_front_wall_right_leg.pdf) |
| [TR-L-205](../../machine/leg/TR-L-205_yoke_top_plate.pdf) | Yoke top plate | 1 | 7075-T6 aluminium, milled | 6 mm plate | 31 g | [TR-L-205R](../../machine/leg/right/TR-L-205R_yoke_top_plate_right_leg.pdf) |
| [TR-L-206](../../machine/leg/TR-L-206_hub_disc.pdf) | Hub disc | 2 | 6061-T6 aluminium, turned | 40 mm round bar | 6 g | the same |
| [TR-L-103](../../machine/leg/TR-L-103_front_bulkhead.pdf) | Front bulkhead | 1 | 7075-T6 aluminium, milled | 5 mm plate | 20 g | the same |
| [TR-L-210](../../machine/leg/TR-L-210_yoke_outer_arm.pdf) | Yoke outer arm | 1 | 7075-T6 aluminium, milled | 5 mm plate | 24 g | [TR-L-210R](../../machine/leg/right/TR-L-210R_yoke_outer_arm_right_leg.pdf) |
| [TR-L-704](../../print/leg/TR-L-704_cable_guide.stl) | Cable guide | 1 | PA12 nylon (MJF), printed |  | 6 g | [TR-L-704R](../../print/leg/right/TR-L-704R_cable_guide_right_leg.stl) |
| [TR-L-708](../../print/leg/TR-L-708_cable_bracket.stl) | Cable bracket | 1 | PA12 nylon (MJF), printed |  | 12 g | [TR-L-708R](../../print/leg/right/TR-L-708R_cable_bracket_right_leg.stl) |
| [TR-L-703](../../machine/leg/TR-L-703_knee_boot.pdf) | Knee boot | 1 | neoprene foam with fabric, cut with scissors | 2 mm wetsuit material | 17 g | the same |

<!-- end: made parts -->

**The right leg** goes together as in a mirror. Parts, screws and torques are the same, except for the parts in the last
column.

**Ask the workshop two things before you order.** Can it hold floors of 1.2 and 1.5 mm in 7075? Does it start from plate
that was stretched (T651)? Plate that was not bends like a banana when one side is milled away.

### The sole

Cast it yourself. You need two printed halves of a mold, once for all four feet, and a liquid urethane of 40 Shore A.
The sizes fit Smooth-On VytaFlex 40: two bottles, mixed one to one. One sole takes about 34 g. The list above counts
two for a leg, one of them as a spare.

<!-- made by cad/leg/build.py: mold -->

| Number | Part | Quantity | Material | Stock | Mass each | Right leg |
| --- | --- | --- | --- | --- | --- | --- |
| [TR-L-605](../../print/leg/sole-mold/TR-L-605_sole_mold_shell.stl) | Sole mold, shell | 1 | PA12 nylon (MJF), printed |  | 30 g | the same |
| [TR-L-606](../../print/leg/sole-mold/TR-L-606_sole_mold_core.stl) | Sole mold, core | 1 | PA12 nylon (MJF), printed |  | 32 g | the same |

<!-- end: mold -->

1. Seal the two halves with clear varnish and let them dry. Printed nylon is porous. Spray them with release agent.
2. Weigh both liquids into one cup, stir slowly for three minutes, and pour it into the shell up to about a third.
3. Push the core in on its four pegs, slowly, one end first. Rubber comes out of the four vents. Tape or weigh it down.
4. Wait 16 hours. Pull the core out, then peel the sole out of the shell. Cut off the four threads from the vents.

Wear gloves and open a window. Read the data sheet of the liquid: the times above are from the maker of VytaFlex 40.

**How soft it is** (simulated with finite elements; real rubber of 40 Shore A can be a third softer):

| The floor pushes with | 100 N | 200 N | 400 N | 600 N | 900 N |
| --- | --- | --- | --- | --- | --- |
| The foot sinks in by | 0.8 mm | 1.4 mm | 2.3 mm | 2.9 mm | 3.6 mm |

Under a standing robot of 18.5 kg that is less than half a millimeter. In a stumble the sole takes about 17 % off the
hit (estimated from this curve). Small round cells in the rubber make it that soft.

**How long it lasts** (estimated): a foot of this robot carries 45 N on average, an adult's shoe about 350 N. Made of
the same rubber, the sole would wear an eighth as fast as the shoe. But 40 Shore A is softer than the 55 to 70 of a
shoe, and the maker of this rubber publishes no wear test. A guess is 100 km for 3 mm. The tread is 4.5 mm thick: cast a
new sole when half of it is gone.

**How it grips** on a smooth floor nobody has tried. Soft urethane grips better than hard one, but dust makes any rubber
slide: wipe the soles before you show the robot. Cast one sole first, load it with 5 kg and pull it sideways over your
own floor with a luggage scale. The slippery floor of the
[simulated walks](../../hardware/triceratops_build/walk/REPORT_WALK60.md) holds against 2 kg of pull then. If yours
holds less, clean both, or pour another rubber: the mold takes other two-part rubbers too.

**Other ways to a sole:**

| Way | What you get |
| --- | --- |
| Cast by a service in urethane. Most list 60 to 70 Shore A | 60 Shore A is 1.5 to 2 times as stiff as 40 (simulated). It should last longer |
| Printed in silicone, 40 to 60 Shore A, for example by Protolabs | no mold. As soft as cast, but it tears more easily and wears faster (judgment, no test) |
| Printed in TPU, the usual 88 to 90 Shore A | fits and lasts, but the material is about 45 times as stiff (from data sheets) and saves nothing in a stumble |

All three need only the shape of the sole, TR-L-603 in [`machine/leg/`](../../machine/leg/).

### Bought parts

Screws, bushings, springs and the rest are listed with their prices [below](#what-it-costs), in [`bill.json`](bill.json)
and, with the step in which you need them, in [ASSEMBLY.md](ASSEMBLY.md). Four slot nuts for the M6 × 12 screws at the
hip are not among them: they come with [the stand](../stand/README.md).

### With an X6 at the knee

These parts exist only for an X6. Do not order them before the rig has given its answer.

<!-- made by cad/leg/build.py: x6 parts -->

| Number | Part | Quantity | Material | Stock | Mass each | Right leg |
| --- | --- | --- | --- | --- | --- | --- |
| [TR-L-305](../../machine/leg/x6-option/TR-L-305_upper_link_outer_plate_x6.pdf) | Upper link outer plate X6 | 1 | 7075-T6 aluminium, milled | 6 mm plate | 136 g | [TR-L-305R](../../machine/leg/x6-option/right/TR-L-305R_upper_link_outer_plate_x6_right_leg.pdf) |
| [TR-L-402](../../machine/leg/x6-option/TR-L-402_crank_x6.pdf) | Crank X6 | 1 | 7075-T6 aluminium, milled | 30 mm plate | 45 g | the same |
| [TR-L-706](../../print/leg/x6-option/TR-L-706_knee_bumper_x6.stl) | Knee bumper X6 | 1 | TPU (MJF), printed |  | 37 g | the same |

<!-- end: x6 parts -->

What changes in the list:

<!-- made by cad/leg/build.py: x6 changes -->

| Leave out | Take instead |
| --- | --- |
| 1 × `TR-L-301` | 1 × `TR-L-305` |
| 1 × `TR-L-401` | 1 × `TR-L-402` |
| 1 × `TR-L-705` | 1 × `TR-L-706` |
| 10 × `ISO4762-M3x8-12.9` | 10 × `ISO10642-M4x8-10.9` |
| 5 × `ISO8734-3x10` | 10 × `ISO4762-M3x10-12.9` |
| 1 × `RMD-X4-P36-36-E-L` | 1 × `RMD-X6-P20-60-E` |

<!-- end: x6 changes -->

**Assembly with an X6.** The crank fits over the hub of the drive with a collar, so there are no dowels to press. Its
ten countersunk M4 × 8 mm screws get threadlocker and 2 N·m. An X6 has two pins on its housing, so the two 3 × 10 mm
dowels of that drive are left over.

<!-- made by cad/leg/build.py: x6 limit -->

**An X6 is stronger than this leg.** It can give 60 N·m for a moment. The leg is made for 36 N·m at hip pitch and knee.
In [`robot.yaml`](../../robot/robot.yaml) the `torque_limit` of these joints must not be higher. A test compares them.

<!-- end: x6 limit -->

### What it costs

<!-- made by cad/leg/build.py: prices -->

| One left hind leg, $ | Low | Likely | High |
| --- | --- | --- | --- |
| Milled and turned parts | 719 | 1,342 | 2,464 |
| Printed, cast and cut parts | 57 | 103 | 246 |
| Made parts together | 776 | 1,446 | 2,710 |
| Screws, pins, bushings and the rest | 149 | 285 | 578 |
| Three drives | 807 | 807 | 1,200 |
| One leg | 1,732 | 2,538 | 4,489 |
| Made parts of the right hind leg, ordered with the left one | 665 | 1,212 | 2,245 |

A right leg shares 11 of the 27 different parts with the left one. The others are mirrored, and each of them needs a
setup of its own. That is why it saves little to order both together. A second set of the same parts would only add
about $558.

<!-- end: prices -->

The made parts are an estimate by a rule in [`prices.py`](prices.py): metal, minutes on the mill, a setup for each side.
No workshop has been asked yet. The rule is good for comparing two legs, not for a budget: get two quotes.

The bought parts one by one, for one leg:

<!-- made by cad/leg/build.py: bought prices -->

| The leg needs | Order | Low | Likely | High | Price from | Note |
| --- | --- | --- | --- | --- | --- | --- |
| 3 × `RMD-X4-P36-36-E-L` | 3 | 807.00 | 807.00 | 1,200.00 | records, 2026-12-24, cad/rig/prices.yaml, RMD-X4-P36-36-E-L | $269 each in the maker's US shop. One comes from the motor rig |
| 2 × `IR-7x10x16` | 2 | 7.60 | 7.60 | 31.00 | [read, 2026-12-27](https://www.123bearing.com/bearing-housing/needle-roller-bearin/inner-ring/ir7-10-16) | The two stub axles. $3.80 each. IKO calls it LRT 71016, NTN 1R7X10X16. High: $15.50 each at motion.com |
| 4 × `BUSH-PTFE-8x10x8`, 3 × `BUSH-PTFE-10x12x8`, 3 × `BUSH-PTFE-6x8x10`, 3 × `BUSH-PTFE-6x8x8` | 4 + 3 + 3 + 3 | 13.00 | 26.00 | 52.00 | estimated, 2026-12-27 | SKF PCM 081008 E, 101208 E, 060810 E, 060808 E or GGB 0808DU, 1008DU, 0610DU, 0608DU. 0808DU: list price $2.25 at motion.com. One of each size is a spare |
| 1 × `SHAFT-HARD-8H6x40`, 1 × `SHAFT-HARD-8H6x20`, 1 × `SHAFT-HARD-6H6x32`, 1 × `SHAFT-HARD-6H6x20`, 1 × `SHAFT-HARD-6H6x16` | one bar of 8 mm and one of 6 mm, 400 mm long, or the five pieces cut | 12.00 | 28.00 | 60.00 | estimated, 2026-12-27 | Hardened, h6. RS sells 400 mm of 8 mm for GBP 11.79 (724-3392). It takes a grinding disc to cut it: let the shop do it |
| 4 × `THRUST-8x18x1.5-PLASTIC` | 4 | 3.90 | 3.90 | 10.00 | [read, 2026-12-27](https://uk.rs-online.com/web/p/bearing-accessories/2724778) | igus GTM-0818-015, GBP 0.72 each |
| 2 × `DIN2098-1.25x10x29.5` | 1 pack of 5 | 6.00 | 12.00 | 20.00 | estimated, 2026-12-27 | Ankle springs. McMaster-Carr 94125K216 has these sizes. Its price was not seen |
| 1 × `PU-ROD-D10-95A` | 1 rod of 300 to 500 mm | 8.00 | 25.00 | 46.00 | estimated, 2026-12-27 | 10 mm, 90 to 95 Shore A. $45.95 for 500 mm at fruugo.ca, its hardness was not seen |
| 2 × `DIN988-8x14x0.1`, 1 × `DIN988-8x14x0.2` | small packs | 4.00 | 9.00 | 18.00 | estimated, 2026-12-27 | Only if the knee has too much play |
| 27 × `ISO4762-M3x12-12.9` | 1 pack of 100 | 6.65 | 6.65 | 10.00 | records, 2026-12-24, cad/rig/prices.yaml, ISO4762-M3x12-12.9 | Ask for class 12.9 |
| 31 × `ISO4762-M3x8-12.9` | 1 pack of 100 | 5.00 | 7.00 | 20.00 | estimated, 2026-12-24 | 100 pieces of M3 × 10 cost $6.19 at zoro.com, G1830011 |
| 11 × `ISO10642-M3x8-10.9` | 1 pack of 100 | 5.79 | 5.79 | 10.00 | records, 2026-12-24, cad/head/prices.yaml, ISO4762-M3x16-12.9 | Flat heads, zoro.com G2650466 |
| 6 × `ISO4762-M3x35-12.9`, 3 × `ISO4762-M3x6-12.9`, 4 × `ISO10642-M3x20-10.9`, 1 × `ISO4029-M3x4-45H` | small packs | 10.00 | 22.00 | 45.00 | estimated, 2026-12-27 |  |
| 4 × `ISO4762-M4x12-12.9` | 1 pack of 10 | 3.00 | 7.89 | 10.00 | records, 2026-12-24, cad/head/prices.yaml, ISO4762-M4x10-12.9 | zoro.com G702508580 |
| 2 × `ISO10642-M4x10-10.9` | a small pack | 2.00 | 6.00 | 12.00 | estimated, 2026-12-27 |  |
| 4 × `ISO4762-M6x12-12.9` | 1 pack of 100 | 5.69 | 5.99 | 38.45 | records, 2026-12-24, cad/stand/prices.yaml, ISO4762-M6x12-12.9 |  |
| 1 × `ISO4762-M6x20-12.9`, 1 × `ISO4762-M6x25-12.9` | 2 small packs | 4.00 | 10.00 | 22.00 | estimated, 2026-12-27 | Class 12.9: the two stub axles hang on them. The rig's M6 × 20 are 8.8 and too weak |
| 9 × `ISO8734-3x10`, 10 × `ISO8734-3x12`, 2 × `ISO8734-3x20`, 4 × `ISO8734-4x12` | 2 packs of 10, 1, 1 | 20.00 | 45.00 | 65.00 | estimated, 2026-12-27 | Hardened, m6. Ten of 3 × 20 cost $9.89 at zoro.com, G0341704 |
| 1 × `THREADLOCK-MEDIUM` | 1 tube, 6 ml | 5.94 | 6.39 | 10.99 | records, 2026-12-24, cad/rig/prices.yaml, THREADLOCK-MEDIUM | The tube of the rig will do |
| 1 × `RETAINER-STRONG` | 1 bottle, 6 to 10 ml | 8.00 | 14.00 | 25.00 | estimated, 2026-12-27 | Loctite 638 or 648 or alike |
| 1 × `THERMAL-PASTE`, 1 × `GLUE-CYANOACRYLATE` | 1 small tube each | 5.00 | 10.00 | 18.00 | estimated, 2026-12-27 |  |
| 17 × `CABLE-TIE-2.5x150`, 1 × `CABLE-TIE-4.8x300`, 1 × `HOOK-LOOP-20x300` | 1 pack each | 8.00 | 15.00 | 25.00 | estimated, 2026-12-27 |  |
| 3 × `ROD-GROUND-6H6x100` | 3 | 5.00 | 12.00 | 30.00 | estimated, 2026-12-27 | The zero pins. Silver steel, or pieces of the bar of 6 mm above |

<!-- end: bought prices -->

## What was checked

`python -m cad.leg.check` puts the leg together on the computer and tests it, with an X4 and with an X6 at the knee:

<!-- made by cad/leg/build.py: checked -->

| Drives | Result | Smallest gap between parts that move against each other |
| --- | --- | --- |
| Pitch X4, knee X4 | no problem | 0.2 mm, rod to link box |
| Pitch X4, knee X6 | no problem | 0.2 mm, rod to link box |

<!-- end: checked -->

It tests that

- every screw meets its thread or nut, reaches deep enough and does not touch the bottom;
- every dowel sits in both parts, and tight in only one of them;
- every pin, bushing and stub axle sits where it belongs, with room at its ends;
- no two parts take the same room;
- at each step of the assembly a hex key reaches every screw, and every part has a way in;
- rubber and metal of each stop meet at the right angle, within 0.15°;
- nothing touches while roll, pitch, knee and ankle move through their whole range, up to metal on metal;
- both plugs of every drive have room in every pose;
- a bar of 6.2 mm, thinner than a child's finger, does not reach crank or rod from outside;
- the zero pins go through at zero and meet only their own holes;
- the cables keep clear of all parts and never bend tighter than 25 mm;
- no hole, pocket or channel that was drawn is missing in the finished part.

These are models compared with models. They cannot find a mistake in the maker's drawings or a badly made part.

### Smallest gaps

<!-- made by cad/leg/build.py: gaps -->

| Between | Smallest gap | Where |
| --- | --- | --- |
| rod to link box | 0.2 mm | roll 0, pitch 0, flexion -27, ankle 0 |
| crank to rod | 0.2 mm | roll 0, pitch 0, flexion -51, ankle 0 |
| rod to link cover | 0.2 mm | roll 0, pitch 0, flexion -51, ankle 0 |
| link cover to ankle bushing 2 | 0.2 mm | roll 0, pitch 0, flexion 0, ankle -22 |
| top plate to outer plate | 0.4 mm | roll 0, pitch -42, flexion 0, ankle 0 |
| top plate to inner plate | 0.4 mm | roll 0, pitch -42, flexion 0, ankle 0 |
| rear wall to outer plate | 0.4 mm | roll 0, pitch 42, flexion 0, ankle 0 |
| rear wall to inner plate | 0.4 mm | roll 0, pitch 42, flexion 0, ankle 0 |
| leg to the robot's middle plane | 1.6 mm | all poses |
| sole below the next part, at zero | 13.5 mm | all poses |
| sole below the next part, any pose | 9.6 mm | all poses |
| leg to the front leg | 19.8 mm | all poses |

Seen from the side, nothing on the lower leg and the foot is farther than 47.2 mm from the line knee to ankle. The
software counts on that when it keeps the front and the hind leg apart.

<!-- end: gaps -->

The gaps at the metal stops are meant to be that small.

### Strength

A factor of 2 means: twice the load would bend the part for good. The head of each column says which factor is
wanted. A number in brackets says where a row needs another one. The column "reversed" compares with what the material
endures without end, which is much less.

| Case | Load, for a robot of 18.5 kg |
| --- | --- |
| peak | A hard landing: the floor pushes on the foot as hard as the drives can hold with 30 N·m each, in any direction and pose, up to three times the weight of the robot |
| stumble | The hardest hits of a simulated robot that is pushed and trips over a bar: 110 N·m at the knee, 60 at the hip pitch, 30 at the roll joint, 1,003 N on the foot. Nothing may bend |
| foot | 250 N up, 100 N forward or back and 75 N sideways at the sole |
| stop | A joint runs into its rubber stop with 29 N·m |
| hard stop | Metal meets metal: 150 N·m at the knee, 48 at the hip pitch, 73 at the roll joint. Nothing may break |
| fall | The robot falls on its side and lands on the knee bumper, which gives way at 1,200 N. Nothing may bend |
| reversed | 15 N·m at the knee, 12 at the hip pitch, 10 at the roll joint, back and forth, millions of times. That is twice what the walk needs (simulated) |

<!-- made by cad/leg/build.py: strength -->

| Part | What is checked | Highest load | in case | peak (2) | stumble (1) | foot (2) | stop (2) | hard stop (1) | fall (1) | reversed (1) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| TR-L-601 foot | highest stress, finite elements | 17 MPa | peak | 2.4 | 1.2 | 3.5 | 4.8 | 2.9 |  | 2.1 |
| TR-L-501, 502 lower link | highest stress, finite elements | 180 MPa | peak | 2.8 | 1.4 | 3.8 | 5.5 | 1.8 |  | 3.0 |
| TR-L-401 crank | highest stress, finite elements | 411 MPa | stumble | 4.5 | 1.2 | 3.1 | 4.6 | 1.8 |  | 2.8 |
| TR-L-301, 302 upper link | highest stress, finite elements | 430 MPa | fall | 2.5 | 1.5 | 3.5 | 5.3 | 1.2 | 1.2 | 2.5 |
| TR-L-201 to 205, 210 yoke | highest stress, finite elements | 460 MPa | fall | 2.5 | 1.3 | 3.5 | 2.5 | 1.5 | 1.1 | 2.6 |
| M3 screws of the yoke | pull on one, if its joint opens about an edge, finite elements | 2,376 N | peak | 2.3 | 2.0 | 3.3 | 3.3 | 2.0 | 1.4 |  |
| TR-L-101 to 105 hip module | highest stress, finite elements | 444 MPa | fall | 2.9 | 1.8 | 2.6 | 3.6 | 1.7 | 1.1 | 2.7 |
| M4 screws of the hip module | pull on one, if its joint opens about an edge, finite elements | 5,354 N | fall | 4.5 | 2.8 | 4.0 | 8.0 | 3.4 | 1.8 |  |
| TR-L-402 crank for an X6 | highest stress, finite elements | 308 MPa | stumble | 6.0 | 1.6 | 3.9 | 6.2 | 2.4 |  | 3.8 |
| TR-L-305, 302 upper link with an X6 | highest stress, finite elements | 430 MPa | fall | 2.6 | 1.5 | 3.7 | 5.5 | 1.2 | 1.2 | 2.6 |
| TR-L-403 rod | buckling between the pins | 5,040 N | stumble | 7.6 | 2.1 | 7.1 | 7.3 | 2.9 |  |  |
| TR-L-403 rod | push or pull, and bending when the leg twists | 58 MPa | reversed | 7.0 | 3.4 | 6.8 | 6.8 | 4.2 |  | 2.8 |
| TR-L-403 rod | pull beside a bushing | 91 MPa | stumble | 20.4 | 5.6 | 18.8 | 19.4 | 7.7 |  | 12.9 |
| Rod bushings | pressure at one end, because the pins stand a little askew | 105 MPa | stumble | 5.7 | 2.4 | 5.5 | 5.6 | 3.1 |  |  |
| Crank rod pin | bending | 654 MPa | stumble | 5.6 | 1.5 | 5.2 | 5.4 | 2.1 |  | 3.7 |
| Link rod pin | bending | 535 MPa | stumble | 6.9 | 1.9 | 6.3 | 6.5 | 2.6 |  | 4.5 |
| TR-L-401 crank | pressure beside the rod pin | 126 MPa | stumble | 14.6 | 4.0 | 13.5 | 14.0 | 5.6 |  | 9.3 |
| TR-L-501, 502 lower link | pressure beside the rod pin | 280 MPa | stumble | 6.6 | 1.8 | 6.1 | 6.3 | 2.5 |  | 4.2 |
| TR-L-401 crank | bending of its two arms, by hand | 255 MPa | stumble | 7.2 | 2.0 | 6.7 | 6.9 | 2.7 |  | 4.6 |
| Crank journal | bending | 293 MPa | stumble | 12.5 | 3.4 | 11.6 | 12.0 | 4.7 |  | 8.3 |
| TR-L-401 crank | pressure of the journal at the mouth of its bore | 264 MPa | stumble | 7.0 | 1.9 | 6.5 | 6.7 | 2.7 |  | 4.4 |
| Crank bushing | pressure at one end, because its plate tilts | 170 MPa | stumble | 5.4 | 1.5 | 5.0 | 5.1 | 2.0 |  |  |
| Hub dowels, roll | shear, if the screws hold nothing | 145 MPa | foot | 5.3 | 5.3 | 4.0 | 5.5 | 2.2 |  | 5.2 |
| TR-L-201 rear wall | pressure beside the hub dowels | 74 MPa | foot | 9.0 | 9.0 | 6.8 | 9.3 | 3.7 |  | 8.6 |
| Hub dowels, pitch | shear, if the screws hold nothing | 193 MPa | stop | 5.3 | 2.7 | 5.0 | 3.0 | 2.7 | 3.9 | 4.4 |
| TR-L-302 upper link, inner plate | pressure beside the hub dowels | 99 MPa | stop | 9.0 | 4.5 | 8.5 | 5.1 | 4.5 | 6.6 | 7.1 |
| Hub dowels, knee | shear, if the screws hold nothing | 399 MPa | stumble | 5.3 | 1.4 | 3.3 | 5.5 | 2.2 |  | 3.5 |
| TR-L-401 crank | pressure beside the hub dowels | 131 MPa | stumble | 14.1 | 3.9 | 8.9 | 14.6 | 5.8 |  | 8.9 |
| Hub of an X4 | pressure of three dowels on its own holes, if the screws hold nothing. As if it were 6061: the maker does not say | 336 MPa | stumble | 4.2 | 1.1 | 2.7 | 2.4 | 1.7 |  | 2.1 |
| Hub of an X4 at a disc TR-L-206 | pressure of two dowels on its own holes, if the third does not go in. The friction of the screws helps | 119 MPa | stop | 31.2 | 2.6 | 6.6 | 3.3 | 1.8 | 6.2 |  |
| Crank on an X6 | shear of its 10 M4 screws, if friction holds nothing | 57 MPa | stumble | 33.4 | 9.1 | 21.1 | 34.6 | 13.7 |  | 14.9 |
| Knee bushings | pressure at one end, because their plates tilt | 183 MPa | stumble | 2.9 | 1.4 | 4.0 | 4.3 | 1.7 |  |  |
| Knee pin | bending beside the lower link | 473 MPa | stumble | 4.6 | 2.1 | 6.2 | 6.7 | 2.7 |  | 3.0 |
| TR-L-501, 502 lower link | pressure beside the knee pin | 142 MPa | peak | 3.5 | 2.3 | 8.3 | 7.6 | 3.0 |  | 2.9 |
| TR-L-501, 502 lower link | bending and twist halfway down, by hand | 206 MPa | stumble | 6.0 | 2.4 | 6.4 | 13.5 | 2.6 |  | 3.8 |
| TR-L-301, 302 upper link | twist, in the rims beside the large bores, by hand | 30 MPa | peak | 16.8 | 10.0 | 29.5 | 35.5 | 13.0 |  | 13.7 |
| M3 screws of the link's cover | shear, if friction holds nothing | 105 MPa | peak | 4.9 | 4.2 | 15.4 | 12.8 | 5.1 |  | 2.8 |
| Ankle bushings | pressure | 12 MPa | peak | 20.9 | 10.8 | 37.6 | 90.5 | 20.7 |  |  |
| Ankle pin | bending beside the lower link | 119 MPa | peak | 8.4 | 4.3 | 15.1 | 36.3 | 8.3 |  | 6.4 |
| TR-L-601 foot | pressure of the ankle bushings on their seats | 9 MPa | peak | 4.4 | 2.3 | 8.0 | 19.3 | 4.4 |  | 2.6 |
| TR-L-601 foot | pressure of the link's tongue on its slot, at the deep end | 12 MPa | peak | 3.4 | 1.7 | 3.4 | 4.4 | 2.9 |  | 2.3 |
| TR-L-304, 306 stop blocks | pressure of metal on metal | 46 MPa | hard stop |  |  |  | 56.7 | 11.0 |  |  |
| TR-L-304, 306 stop blocks | bending between the two plates, by hand | 162 MPa | hard stop |  |  |  | 16.1 | 3.1 |  |  |
| TR-L-304, 306 stop blocks | pressure of the back edge in the two recesses, if the screw holds nothing | 223 MPa | hard stop |  |  |  | 11.7 | 2.3 |  |  |
| M3 screws of the link's cover | shear of the four beside the knee stops | 122 MPa | hard stop |  |  |  | 22.0 | 4.3 |  |  |
| TR-L-201 rear wall | bending of the stop nose | 173 MPa | hard stop |  |  |  | 7.3 | 2.9 | 2.9 |  |
| Roll stop dowels | shear, if the screws hold nothing | 258 MPa | hard stop |  |  |  | 5.6 | 2.2 | 2.2 |  |
| TR-L-102 roll plate | pressure beside a stop dowel | 101 MPa | hard stop |  |  |  | 12.5 | 5.0 | 5.0 |  |
| Knee drive | maker's radial load on its own bearing | 1,973 N | stumble | 2.4 (1) | 0.7 | 2.2 (1) | 2.3 (1) | 4.3 (no limit) |  |  |
| Knee drive, if it is an X6 | maker's radial load on its own bearing | 1,973 N | stumble | 3.7 (1) | 1.0 | 3.4 (1) | 3.5 (1) | 6.6 (no limit) |  |  |
| Pitch drive | maker's radial load on its own bearing | 2,025 N | stumble | 1.1 (1) | 0.6 | 2.4 (1) | 2.6 (1) | 1.0 (no limit) | 0.5 (no limit) |  |
| Roll drive | maker's radial load on its own bearing | 1,086 N | stumble | 2.4 (1) | 1.2 | 2.8 (1) | 2.2 (1) | 0.9 (no limit) | 0.7 (no limit) |  |
| Outer arm bushing | pressure at one end | 186 MPa | fall | 4.0 | 3.6 | 6.9 | 7.6 | 3.0 | 1.3 |  |
| Front roll bushing | pressure at one end | 133 MPa | fall | 6.1 | 3.3 | 7.8 | 6.5 | 6.6 | 1.9 |  |
| Outer stub axle | push that would tilt it, held by its M6 with 6.7 kN | 2,795 N | fall | 3.5 (1.5) | 3.2 | 6.1 (1.5) | 6.7 (1.5) | 2.7 | 1.2 |  |
| Front stub axle | push that would tilt it, held by its M6 with 5.0 kN | 1,988 N | fall | 4.5 (1.5) | 2.4 | 5.8 (1.5) | 4.8 (1.5) | 4.9 | 1.4 |  |
| Thread of the outer stub axle in TR-L-301 | what its M6 pulls with oil on it, against what tears out | 228 MPa | stumble |  | 1.3 |  |  |  | 1.3 |  |
| Thread of the front stub axle in TR-L-202 | what its M6 pulls with oil on it, against what tears out | 224 MPa | stumble |  | 1.3 |  |  |  | 1.3 |  |
| Housing dowels, roll | shear, if the screws hold nothing | 319 MPa | hard stop | 4.7 | 3.8 | 3.8 | 4.5 | 1.8 | 4.2 | 4.5 |
| Housing dowels, pitch | shear, if the screws hold nothing | 164 MPa | peak | 3.5 | 1.9 | 4.4 | 3.6 | 3.0 | 2.1 | 3.1 |
| Housing dowels, knee | shear, if the screws hold nothing | 464 MPa | stumble | 4.6 | 1.2 | 3.2 | 4.6 | 6.1 |  | 3.0 |
| Housing of an X4 | pressure of its two dowels on their holes, if the screws hold nothing. As if it were 6061 | 321 MPa | stumble | 3.4 | 1.2 | 3.1 | 3.4 | 1.7 |  | 2.2 |
| TR-L-210 outer arm | bending, as if only the top plate held it | 48 MPa | fall | 31.3 | 28.0 | 54.2 | 59.4 | 23.6 | 10.5 | 29.0 |
| TR-L-201 rear wall | bending beside the hub, by hand | 64 MPa | fall | 28.3 | 19.7 | 34.0 | 38.4 | 15.3 | 7.8 | 25.4 |
| Dowels rear wall to drive plate | shear, if the screws hold nothing | 464 MPa | fall | 3.8 | 2.2 | 5.6 | 6.5 | 2.6 | 1.2 | 3.5 |
| TR-L-203 drive plate | pressure beside these dowels | 182 MPa | fall | 8.5 | 4.9 | 12.5 | 14.5 | 5.8 | 2.8 | 7.5 |
| TR-L-203 drive plate | shear between these dowels and its two faces | 148 MPa | fall | 6.0 | 3.5 | 8.9 | 10.3 | 4.1 | 2.0 | 5.3 |
| Dowels front wall to drive plate | shear, if the screws hold nothing | 249 MPa | fall | 5.7 | 2.7 | 6.3 | 5.3 | 5.4 | 2.3 | 4.6 |
| Dowels roll plate to spine | shear, if the screws hold nothing | 442 MPa | fall | 4.6 | 2.9 | 3.7 | 3.8 | 1.5 | 1.3 | 4.0 |
| TR-L-102 roll plate | pressure beside these dowels | 232 MPa | fall | 7.6 | 4.8 | 6.1 | 6.3 | 2.5 | 2.2 | 6.4 |
| TR-L-101 spine | shear between these dowels and its two faces | 134 MPa | fall | 7.6 | 4.9 | 6.1 | 6.3 | 2.5 | 2.2 | 6.4 |
| Dowels front bulkhead to spine | shear, if the screws hold nothing | 150 MPa | fall | 8.7 | 4.1 | 9.7 | 8.0 | 8.2 | 3.8 | 7.1 |
| TR-L-102 roll plate | bending beside the spine, by hand | 35 MPa | fall | 48.0 | 32.8 | 37.1 | 40.5 | 16.1 | 14.4 | 41.3 |
| M6 screws of the hip interface | pull on one slot nut | 3,857 N | fall | 3.6 | 3.2 | 4.7 | 10.2 | 4.1 | 1.0 |  |

<!-- end: strength -->

"Finite elements" means that a whole frame was calculated in one piece, by [`stress.py`](stress.py). Each frame was
worked out twice: once as if its screwed joints were glued, and once as if they could slide wherever nothing but the
friction of screws holds them. The worse of the two stands in the table. The same calculation says how hard a joint
pulls on its screws when one of its edges wants to open. All other rows are calculated by hand formulas in
[`strength.py`](strength.py) from the dimensions of the model.

Finite elements say nothing true about a few small places, so the table leaves them out: up to 1 mm round pins and
bushings, up to 5 mm beyond the screws of a drive, 1.6 mm round a flat joint with its dowels, and 8 mm round the four M6
screws at the hip. The model has sharp inner edges there that the real part does not have. Pins, dowels and the metal
beside them have rows of their own.

**A second calculation.** The foot, the crank, the two links, the yoke, the hip module and the seat of the outer stub
axle were calculated once more, from the STEP files and with another program, which is not in this repository. It knows
what the first one leaves out: plates that touch, slide and open, screws with their pull, dowels with play, and metal
that yields. Away from pins, dowels and screw heads its stresses are at most 15 % higher than those in the table, with
one exception. When a stumble pushes the foot sideways, the joints of the stop blocks open at their edges, and the two
plates of the upper link shift against each other. The highest stress in them is then 423 of 503 MPa, and 464 MPa in a
robot of 20.4 kg.

Beside the joints metal yields in spots of a few tenths of a millimeter. In a stumble by 0.7 % at the dowels of the
crank, by 1 % at the corners of the stop blocks and by 0.9 % in the lower link, at the hole for the rod's pin. In a fall
by 0.3 % in the yoke and by 0.9 % in the thread of the outer stub axle. No screw comes loose. The hardest pull on one in
the housing of a drive is 3.4 kN, in a fall. Its thread stands about 4.3 kN if that housing is 6061. The maker does not
name the metal. The long screws of the stop blocks get up to 4.3 kN in a stumble and yield at 5.4 kN.

"No limit" stands where a drive's own bearing gets more than its maker allows and nothing in the leg can change that.
After a fall or a blow, turn the joint by hand without power. If it runs rough, change the drive.

**A fall on the side.** Somebody pushes the standing robot over, and it lands on level ground on the bumpers of the two
knees of that side: 1.1 to 1.2 kN on each (simulated). The bumper gives way by about 13 of its 17 mm, no metal touches
the ground, and no plate bends for good, by calculation with 9 % to spare at the yoke. But the outer arm of the yoke
slips by about 0.2 mm under its six screws (calculated). After such a fall loosen these six, swing the leg to and fro
and tighten them again. The bearings inside the hip drives get more than their maker allows. A fall from a table or down
a stair was not calculated: expect a bent yoke.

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
| Crank on an X6 | 10 × M4 | 2 N·m | 2.75 | none, but the flat heads sit in cones |
| Rear wall to drive plate | 5 × M3 | 1.4 N·m | 0.64 | 2 × 3 mm. Thermal paste lies in this joint: do not count on its friction |
| Front wall to drive plate | 5 × M3 | 1.4 N·m | 1.00 | 2 × 3 mm. Thermal paste lies in this joint: do not count on its friction |
| Outer arm to top plate and rear wall | 6 × M3 | 1.4 N·m | 1.89 | none |
| Top plate to drive plate | 4 × M3 | 1.4 N·m | 1.49 | none |
| Roll plate to spine | 2 × M4 | 3 N·m | 0.61 | 2 × 4 mm |
| Front bulkhead to spine | 2 × M4 | 3 N·m | 0.89 | 2 × 4 mm, after 0.1 mm |
| Cover on the lower link | 9 × M3 | 1 N·m | 0.47 | the countersinks |
| Stop block, for 29 N·m on a stop | 1 × M3, two faces | 1.4 N·m | 0.74 | two recesses. Thermal paste lies in this joint: do not count on its friction |

<!-- end: grip -->

If one of three dowels does not go into the hub of a drive, the other two are enough at the hub discs TR-L-206 (see "Hub
of an X4 at a disc" above). At the crank TR-L-401 they are not.

### Stops

<!-- made by cad/leg/build.py: stops -->

| Stop | Metal meets metal at | Rubber touches | Squashed by | Force | Torque | Energy |
| --- | --- | --- | --- | --- | --- | --- |
| Pitch, foot back | 42° | 4° earlier | 2.40 of 10 mm | 1437 N | 48 N·m | 1.3 J |
| Pitch, foot forward | -42° | 4° earlier | 2.40 of 10 mm | 1437 N | 48 N·m | 1.3 J |
| Knee bent | 40° | 4° earlier | 2.50 of 10 mm | 1079 N | 39 N·m | 1.0 J |
| Knee straight | -51° | 4° earlier | 2.10 of 10 mm | 798 N | 24 N·m | 0.7 J |
| Roll, foot outward | 28° | 4° earlier | 2.77 of 10 mm | 958 N | 38 N·m | 1.0 J |
| Roll, foot inward | -17° | 3.5° earlier | 2.43 of 10 mm | 746 N | 30 N·m | 0.7 J |

<!-- end: stops -->

Force, torque and energy are what the rubber has taken when metal meets metal, calculated for a slow push. When the
power fails, the robot sinks onto the stops of its four knees, and 2 to 2.5 J arrive at each (simulated in two ways).
The rubber takes half of that or more, the metal the rest. For a moment it gets up to 150 N·m, and for that the leg is
calculated: "hard stop" in the table above.

### Play and wear

Every joint of a lined bushing has a little play. Calculated from the tolerances of pins and bushings:

| Joint | Play when new | What you hear or feel when it is worn |
| --- | --- | --- |
| Hip roll and hip pitch, at the end opposite the drive | 0 to 0.06 mm | a dull knock when the leg changes direction |
| Knee | 0 to 0.06 mm across the pin, 0.1 to 0.3 mm along it | a tick when the foot lands |
| Crank and rod | 0 to 0.06 mm at each of three places | a tick when push turns into pull |
| Ankle | 0 to 0.05 mm | a soft tick |

At the knee all of it together lets the lower link turn by at most 0.4° while its drive stands still. To cure a tick,
press the bushing out and a new one in.

### Zero pins

<!-- made by cad/leg/build.py: zero -->

| Pin | Distance from the joint | Off by, root of the sum of squares | Off by, if all tolerances add up |
| --- | --- | --- | --- |
| Roll | 45 mm | 0.05° | 0.15° |
| Pitch | 44 mm | 0.05° | 0.15° |
| Knee | 50 mm | 0.05° | 0.12° |

<!-- end: zero -->

The first of the two angles is the likely one. The second needs every tolerance at its limit and all of them in the
same direction.

### Cables

Three pieces of cable cross a joint. They hang free in a bow and are held at both ends. The calculation treats them as
elastic rods.

<!-- made by cad/leg/build.py: cables -->

| Free piece | Drives | Length between the ties | Tightest bend, radius | The same if it is 5 mm too long or too short |
| --- | --- | --- | --- | --- |
| knee drive to guide | X4 at pitch, X4 at knee | 115 mm | 30 mm | 28 mm |
| guide to bracket | X4 at pitch, X4 at knee | 105 mm | 28 mm | 26 mm |
| pitch drive to bracket | X4 at pitch, X4 at knee | 130 mm | 29 mm | 27 mm |
| knee drive to guide | X4 at pitch, X6 at knee | 105 mm | 28 mm | 26 mm |
| guide to bracket | X4 at pitch, X6 at knee | 105 mm | 28 mm | 26 mm |
| pitch drive to bracket | X4 at pitch, X6 at knee | 130 mm | 29 mm | 27 mm |

<!-- end: cables -->

The wires that end at the drives, laid along the leg, are this long:

<!-- made by cad/leg/build.py: wires -->

| Wires | From, to | Way along the leg | Cut to | In `electrical/wiring.yaml` |
| --- | --- | --- | --- | --- |
| 613, 614 | JP, JN to P17, roll drive | 315 mm | 350 mm | 350 mm |
| 615, 616 | JP, JN to P18, pitch drive | 230 mm | 260 mm | 260 mm |
| 617, 618 | JP, JN to P19, flexion drive | 429 mm | 460 mm | 460 mm |
| 621, 622 | P17 to P18 | 493 mm | 530 mm | 530 mm |
| 623, 624 | P18 to P19 | 547 mm | 580 mm | 580 mm |

<!-- end: wires -->

### Heat

A drive that holds still under load gets warm. How much it can hold for long depends on how well its mount gives the
heat to the air. The motor rig will measure what a drive holds on the rig's own plate. The leg cools less than that
plate:

<!-- made by cad/leg/build.py: heat -->

| Mount | Drive | Watts for each degree above the room | at worst | Torque it holds, the rig = 100 % | at worst |
| --- | --- | --- | --- | --- | --- |
| Plate of the motor rig | X4 | 0.68 |  | 100 % |  |
| Plate of the motor rig | X6 | 0.66 |  | 100 % |  |
| Hip pitch | X4 | 0.56 | 0.55 | 96 % | 96 % |
| Hind knee | X4 | 0.51 | 0.47 | 94 % | 93 % |
| Hind knee | X6 | 0.52 | 0.48 | 93 % | 91 % |
| Roll | X4 | 0.39 | 0.36 | 89 % | 87 % |

<!-- end: heat -->

Calculated by [`leg_heat.py`](../rig/leg_heat.py) for bare, anodized plates in a room without wind. "At worst" means
that the plates touch each other poorly and that the air between the two plates of the upper link hardly moves. Leave
the plates bare. A skin over them needs openings and a new calculation.

After a change of the plates, run `python -m cad.rig.leg_heat`. It finds the plates by their names in `assembly.py` and
keeps its numbers in [`heat.json`](heat.json).

## Mass

<!-- made by cad/leg/build.py: masses -->

| Moves together | Made parts, g | Bought parts, g | Drive, g | **All, g** | Center of mass x, y, z, mm | Training model, g | Its center of mass |
| --- | ---: | ---: | ---: | ---: | --- | ---: | --- |
| Hip module | 180 | 58 | 360 | **598** | -47, -78, 0 | 448 | -71, -71, 0 |
| Yoke | 223 | 63 | 360 | **646** | -2, -40, 3 | 384 | -1, -49, 0 |
| Upper link | 391 | 81 | 360 | **832** | 60, 23, -71 | 588 | 58, 2, -68 |
| Lower link | 99 | 38 | 0 | **138** | 75, 0, -198 | 144 | 75, -9, -196 |
| Foot | 63 | 3 | 0 | **66** | 0, 0, -302 | 90 | 0, 0, -296 |
| **Whole leg** | 957 | 243 | 1080 | **2279** | | 1654 | |

<!-- end: masses -->

Positions are in millimeters from the hip pitch axis: x forward, y outward, z up. Crank and rod count with the upper
link. Cables, glue, thermal paste and the knee boot are missing. [`masses.json`](masses.json) has the same with moments
of inertia, for the simulation.

The whole robot is planned with 18.5 kg. With the electric parts chosen so far it comes to about 20 kg (calculated). For
the plan, a leg may weigh 0.95 kg from the yoke to the sole and its hip module 0.25 kg, both without drives (calculated
from how warm the hind knees get on a simulated walk).

## What can pinch or burn

- **At the hip, between the upper link and the walls of the yoke.** These gaps close at the end of the pitch range, with
  up to 600 N at 60 mm from the axis (calculated), and no guard covers them. The same holds for the nose of the yoke
  between the two roll stops. On the finished robot the soft skin of the leg will cover both places: its weight is in
  the plan, 0.28 kg for all four legs. **Until then nobody has a hand there while the 48 V are on.** Do not show a bare
  leg to children while its drives have power.
- **Between foot and lower link.** Only the ankle springs push here, with about 50 N each. That hurts, but no more.
- **The ankle springs while you build.** They are pressed together and want out. Wear eye protection.
- **Drives and their plates** get hot. By the maker's data an X4 is 71 K warmer than the room after 90 minutes at
  8.5 N·m.
- **A drive that has power can move at any time.** Keep both hands off the leg and the stop button within reach. The
  guards protect a hand that slips. They are not made to hold on to.

## A foot that measures

The control of the robot may want to know one day how hard each foot pushes. A small load cell such as the TE FX29,
19.7 mm across and 5 to 5.5 mm high, fits into a second kind of foot. The leg above it stays as it is.

![Left the foot of this leg, cut open. Right a sketch of a foot with a load cell under the same printed
body](../../docs/guide/images/leg/measuring.png)

- The printed body stays, with its ears, springs and ankle pin. It gets a way out for the cell's cable and two holes.
- Under it lies the cell, and under the cell a plate of 7075, 2.5 mm thick, that carries the rubber.
- Two loose pins with heads hold the plate. They carry the push from the side and let it move up and down by a few
  tenths of a millimeter, so that all of the weight goes through the cell.
- The cell takes the place of rubber: 5.5 mm are left below it, instead of 13.5 mm. With 40 Shore A such a foot is about
  2.5 times as stiff as this one (simulated). So it is a foot for slow walks and for measuring, not for stumbling.

It is only a sketch, no part is drawn. The cell's order code, the shape of its button and its cable are not checked.

## What is still open

- **Nothing has been compared with a real part.** Drives, connectors and plugs are drawn from the maker's drawings.
- **The bearings inside the drives in a stumble**, see the top of this page.
- **Thin floors.** No workshop has looked at the drawings yet.
- **The sole.** Its stiffness is simulated, and real rubber can be a third softer. Grip and wear have not been tried.
- **Bushings and pins** are paired by their tolerances. One spare bushing of each size is in the list, because a pair
  can come out too tight or too loose.
- **Urethane rods** are calculated for a slow push. A fast blow makes rubber harder, how much is not known. Look at the
  rods after every hard stop and cut new ones when they are torn.
- **Tightening torques** are calculated and have not been tried on a real joint.
- **Cables** bend in the calculation with an estimated stiffness. The last step of the assembly asks you to try every
  joint by hand.
- **Threads in the edges of 6 mm plates** leave 1.5 mm of metal on each side. That is common for M3, but cross-thread
  one and the plate is lost. Start these screws by hand.
- **Noise.** Dry bushings can squeak. Nobody has heard this leg yet.

## Change something

You need the [environment for the CAD programs](../README.md#install). Run everything from the root of the repository.

| Command | What it does | Takes about |
| --- | --- | --- |
| `python -m cad.leg.check --quick` | all tests of the leg with three X4, in larger steps | 6 minutes |
| `python -m cad.leg.check` | the same with both drives and in smaller steps, writes `check.json` | 15 minutes |
| `python -m cad.leg.stress` | finite elements, writes `stress.json`. Needs 6 GB of memory | 2 hours |
| `python -m cad.leg.strength` | the tables of strength, friction and stops | 1 minute |
| `python -m cad.leg.cables` | free pieces of cable and lengths of the wires | 1 minute |
| `python -m cad.leg.masses` | the table of masses | 1 minute |
| `python -m cad.leg.prices` | the table of prices | 3 minutes |
| `python -m cad.rig.leg_heat` | how well the plates cool the drives, writes `heat.json` | 3 minutes |
| `python -m cad.leg.build` | all files for the workshop, the lists and the tables on this page | 12 minutes |
| `xvfb-run -a python -m cad.leg.pictures` | the pictures, except the one of the heavier leg, which is no longer in the model | 20 minutes |
| `python -m pytest cad/tests/test_leg.py` | a short test of everything | 5 minutes |

The times are from a computer with four cores that had other work to do. `build` writes nothing as long as `check.json`,
`stress.json` or `heat.json` belong to an older leg, or a factor is too low.

| File | What is in it |
| --- | --- |
| [`layout.py`](layout.py) | where the axes and the layers of plates are |
| [`model.py`](model.py), [`shapes.py`](shapes.py) | every made part, and the few shapes that they are made of |
| [`bought.py`](bought.py) | bought parts that only the leg uses, and what the steps need besides parts |
| [`assembly.py`](assembly.py) | where each part sits, and in which step it comes |
| [`steps.py`](steps.py) | the steps in words, every screw with its torque |
| [`cables.py`](cables.py) | how the cables lie and bend |
| [`check.py`](check.py), [`sweep.py`](sweep.py) | the tests |
| [`strength.py`](strength.py) | loads and hand formulas |
| [`stress.py`](stress.py), [`solver.py`](solver.py) | finite elements |
| [`prices.py`](prices.py), [`prices.yaml`](prices.yaml) | what one leg costs |
| [`masses.py`](masses.py), [`build.py`](build.py), [`pictures.py`](pictures.py) | what their names say |

## Where the numbers come from

- **Drives:** the maker's drawings and 3D models, see [`cad/common/drives.py`](../common/drives.py).
- **Axes, ranges, torques:** [`robot/robot.yaml`](../../robot/robot.yaml), which follows the December 2026 review.
- **Loads:** simulated walks, pushes, trips over a bar, falls and power cuts of a robot of 18.5 to 21 kg, in December
  2026. The gears inside the drives were taken as springs whose stiffness is estimated.
- **Aluminium:** 6061-T6 yields at 276 MPa and endures 96.5 MPa back and forth, 7075-T6 503 and 159 MPa (handbook
  values for 500 million cycles and polished samples). A milled and anodized surface endures about two fifths less
  (estimated). The column "reversed" does not count that. With it, and with joints that slide, the smallest factor there
  is 1.0 instead of 2.5, beside a screw of the front guard in TR-L-301 (calculated). The loads of that column are twice
  those of the walk.
- **Printed nylon PA12 (MJF):** 48 MPa tensile strength, 1,700 MPa stiffness (makers' data sheets). The table counts
  with 40 MPa. What it endures without end, 10 MPa, is estimated. Warm nylon is weaker, by about a sixth at 40 °C
  (estimated): on such a day the foot has nothing left over in the hardest stumble.
- **Thin walls and floors:** 0.8 mm is the least wall in metal that
  [JLCCNC](https://jlccnc.com/help/article/CNC-Machining-Design-Guideline),
  [Hubs](https://www.hubs.com/knowledge-base/how-design-parts-cnc-machining) and
  [Xometry](https://www.xometry.com/resources/machining/cnc-machining-thin-walls) name.
  [Protolabs](https://www.protolabs.com/services/cnc-machining/cnc-milling/design-guidelines) names 0.5 mm,
  [RapidDirect](https://www.rapiddirect.com/blog/cnc-thin-wall-machining-guide) 1.5 mm in general and 0.8 mm with care.
  None of them names a least floor for a pocket.
- **Lined bushings:** 250 N/mm² at rest (SKF leaflets at [RS](https://uk.rs-online.com/web/p/plain-bearings/2372249)).
- **Stub axles:** inner rings of needle bearings, 7 × 10 × 16 mm
  ([123bearing](https://www.123bearing.com/bearing-housing/needle-roller-bearin/inner-ring/ir7-10-16)).
- **Ankle springs:** 1.25 × 11.25 × 29.5 mm, 4.51 N/mm
  ([RS](https://docs.rs-online.com/5c60/A700000007511992.pdf)).
- **Urethane rods:** 33 to 40 MPa for 90 to 95 Shore A
  ([Fibro](https://static.shop.fibro.com/assets/PL/document/246_6_english.pdf),
  [Meusburger](https://www.meusburger.com/en-gb/1000233872)).
- **Sole:** Smooth-On names 40 Shore A, one to one, 30 minutes to pour and 16 hours to cure for VytaFlex 40. Printed
  silicone of 20 to 60 Shore A: [Protolabs](https://www.protolabs.com/services/3d-printing/elastomer/silicone/).
  Printed TPU, 75 to 85 MPa: [Protolabs](https://www.protolabs.com/media/1022889/ultrasint-tpu01-datasheet.pdf). That
  hard urethane grips less than soft one: [Gallagher](https://gallaghercorp.com/?p=30884).
- **Load cell TE FX29:** 19.7 mm across, 4.95 or 5.45 mm high, depending on the page
  ([TE](https://www.te.com/content/dam/te-com/documents/sensors/global/Channel/fx29-ecard.pdf)).

Several of these pages could not be opened, and their values come from what a search engine showed of them. Compare
them with the data sheet of the part that you buy.
