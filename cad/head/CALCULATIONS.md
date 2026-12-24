# Calculations for the head's skeleton

**Status, December 2026: calculated, nothing is measured.** The tables on this page are written by
`python -m cad.head.build` from the drawing, with [calc.py](calc.py). `python -m cad.head.calc` prints them without
building anything else, and says if something does not add up.

What the joints have to give comes from [robot/expression.yaml](../../robot/expression.yaml) and from the simulations
that [docs/expression.md](../../docs/expression.md) describes. The friction of nylon on nylon is taken as 0.25, dry and
clean.

What the checks of the drawing cover:

| Check | What it looks at | Command |
| --- | --- | --- |
| Screws | every screw finds its nut or thread, long enough and not too long | `python -m cad.head.check unit` |
| Overlaps | no two parts share room at rest | `python -m cad.head.check unit` |
| Movement | the smallest gap between all parts that pass each other, up to the hard stops: 7 to 13 angles of every joint in all mixtures, and a search between them | `python -m cad.head.check moving` |
| Springs | both springs stay clear of everything while they swing | `python -m cad.head.check springs` |
| Order of assembly | every piece comes out, the last one first; a key reaches every screw and has room to turn; no nut can turn; what is set later can be reached | `python -m cad.head.order` |
| Strength of the printed parts | finite elements, 30 N at the snout, the beak and the frill. Needs gmsh and CalculiX | `python -m cad.head.stress` |
| Cables | the bundle from the neck's foot into the tube has room at every angle and never bends too tightly | `python -m cad.head.cables` |
| On the robot | the bare head keeps 5 mm from the front legs, wherever they stand and whatever the program asks of the head, and the neck stays in the boxes of [robot/expression.yaml](../../robot/expression.yaml) | `python -m cad.head.check robot` |
| Room for a face | what neck, stand and front legs sweep, seen from the skull and from the jaw | `python -m cad.head.sweep` |
| Room for the head over the body | what a head as large as that of the living animal sweeps, seen from the body. It needs the animal's shape from the project's main repository: PATH is the folder with it | `python -m cad.head.sweep --skin PATH` |

<!-- made by cad/head/build.py: calculations -->

## Weight

| What moves with the head on the robot | Grams |
| --- | --- |
| skeleton: neck above the foot, skull, eyes, jaw, brows, board | 738 |
| cables, lights, touch pads (estimated) | 58 |
| skin with horns and beak: the room that is left for it | 365 |
| together | 1,162 |
| most that is allowed | 1,204 |

## Balance

The nose is heavy, and a spring lifts it. Its screw is drawn for a head with the skin that is assumed above. Without a
skin turn it out by about 14 turns.

| Nod | Weight pulls down, N·m | Spring lifts, N·m | Left for friction and servo, N·m | Length of the spring, mm | Its pull, N |
| --- | --- | --- | --- | --- | --- |
| -25° | 0.35 | 0.36 | −0.01 | 65 | 19 |
| -15° | 0.42 | 0.43 | −0.01 | 68 | 21 |
| 0° | 0.49 | 0.50 | −0.01 | 74 | 26 |
| 15° | 0.53 | 0.53 | −0.01 | 79 | 30 |
| 28° | 0.53 | 0.52 | +0.01 | 82 | 33 |

With the nose down the wire carries 639 MPa in the coils and 1,214 MPa in the hooks. It tears at about 1,860 MPa
(typical for this wire). So a hook is what breaks first. How many nods it lasts is not known. Then the servo alone holds
the head, and the pack has two more springs.

## Slip clutches

| Clutch | Slips at, N·m | Joint needs, planned / hardest, N·m | Pull to test it | Turns of its screw after the springs touch | Torque after these turns if the friction is 0.2 or 0.35 | Disc springs |
| --- | --- | --- | --- | --- | --- | --- |
| nod | 1.5 | 0.75 / 1.2 | 100 mm: 15.0 N, scale shows 1.53 kg | 1.32 | 1.16 to 2.31 | 6 × 0.3 |
| turn | 1 | 0.7 | 100 mm: 10.0 N, scale shows 1.02 kg | 0.79 | 0.77 to 1.54 | 6 × 0.3 |
| tilt | 0.7 | 0.28 / 0.35 | 100 mm: 7.0 N, scale shows 0.71 kg | 0.85 | 0.54 to 1.08 | 2 × 0.2 and 2 × 0.3 |
| jaw | 0.25 | 0.15 | 33.5 mm: 7.5 N, scale shows 0.76 kg | 0.43 | 0.19 to 0.38 | 6 × 0.2 |
| brow | 0.25 | 0.05 | by turns only | 1.05 | 0.19 to 0.38 | 2 × 0.2 and 2 × 0.3 |

## Brakes

Two screws on the pins of the nod and two on those of the turn press a washer on the links. At 80 N each they add 0.16
N·m of friction to the joint, and 0.24 N·m where their springs lie flat. The pad of the tilt adds 0.06 N·m at 20 N and
0.11 N·m at 40 N.

## Foot

The foot lets go at 7.2 N·m over a flat edge and 8.4 N·m over a cut corner. That is a pull of 29 N at the top of the
frill. Straight up it takes 180 N.

## Tipping of the desk unit

| Way to pull or push | Force that lifts the first foot, N | Height or reach, mm |
| --- | --- | --- |
| sideways at the frill | 33 | 403 |
| forward at the frill | 31 | 431 |
| backward at the frill | 37 | 403 |
| down at the snout | 120 | 113 |

Its own gestures cannot tip it. The hardest jerk that the clutch of the nod lets through turns the stand with 3.5 N·m,
and it takes 13 N·m to lift a foot.

## Strength

Hand calculations for a push of 30 N at the tip of the snout or a pull of 30 N at the top of the frill, each in its
worst direction. Nylon breaks at 48 MPa (maker's value for upright walls). The factor says how many times stronger a
part is.

| Part | Load | In it | Bears | Factor |
| --- | --- | --- | --- | --- |
| Slot of the nod's stop in the cradle | 262 N on 5 × 5.5 mm | 9.7 MPa | 48 MPa | 4.9 |
| Stop pin, a screw M5 | 262 N, 8.1 mm in front of the seat of its nut | 332 MPa | 1080 MPa | 3.3 |
| Pivot bearing F686 | 113 N | 113 N | 440 N | 3.9 |
| Yaw bearing 688 | 375 N, two of them 19 mm apart | 375 N | 590 N | 1.6 |
| Yaw axle, shoulder of 8 | 6.6 N·m | 131 MPa | 1080 MPa | 8.3 |
| Stop of the turn on the cradle | 420 N on 23 mm² | 18.4 MPa | 48 MPa | 2.6 |
| Yaw plate beside the axle | 5.9 N·m | 63 MPa | 240 MPa | 3.8 |
| Bearing of the tilt 6704 | 335 N, two of them 16 mm apart | 335 N | 730 N | 2.2 |
| Roll tube, as if only its rear end were held | 4.8 N·m | 10.4 MPa | 240 MPa | 23.1 |
| Stop of the tilt on the hub cap | 183 N on 6 × 9 mm | 3.4 MPa | 48 MPa | 14.2 |
| Screws of the frill in one ear | 82 N each on 4 × 6 mm | 3.4 MPa | 48 MPa | 14.0 |
| Stop pins of the jaw | 193 N each on 4 × 4.5 mm | 11.0 MPa | 48 MPa | 4.4 |

**The printed parts that carry the head** are calculated with finite elements ([stress.py](stress.py), with gmsh and
CalculiX). Each stands alone, held by stiff screws, bearings or tube, and the joint is at its hard stop. When somebody
pushes up at the snout, the foot lets go at 23 N, so base and cradle never get more.

| Printed part | 30 N | Highest tension, MPa | Middle of what is around it, MPa | 99.8 % of the part is under, MPa | The tip gives way by, mm |
| --- | --- | --- | --- | --- | --- |
| TR-H-102 base of the neck | down at the snout | 37 | 26 | 17 | 7.6 |
| TR-H-102 base of the neck | up at the snout | 48 | 14 | 17 | 10.5 |
| TR-H-102 base of the neck | sideways at the snout | 38 | 17 | 10 | 5.6 |
| TR-H-103 cradle | down at the snout | 31 | 16 | 15 | 6.2 |
| TR-H-103 cradle | up at the snout | 42 | 31 | 17 | 7.4 |
| TR-H-103 cradle | sideways at the snout | 37 | 20 | 16 | 2.3 |
| TR-H-105 and TR-H-107 tube block and cage with clutch ring | up at the snout | 26 | 7 | 9 | 0.5 |
| TR-H-105 and TR-H-107 tube block and cage with clutch ring | down at the snout | 4 | 2 | 2 | 0.1 |
| TR-H-105 and TR-H-107 tube block and cage with clutch ring | sideways at the snout | 38 | 30 | 12 | 1.0 |
| TR-H-201 core of the skull | down at the snout | 38 | 16 | 12 | 8.4 |
| TR-H-201 core of the skull | up at the snout | 35 | 29 | 11 | 8.4 |
| TR-H-201 core of the skull | sideways at the snout | 47 | 21 | 18 | 14.1 |
| TR-H-201 core of the skull | back at the top of the frill | 35 | 32 | 21 | 22.0 |
| TR-H-201 core of the skull | sideways at the top of the frill | 21 | 6 | 8 | 2.3 |
| TR-H-301 jaw frame | down at the lower beak, mouth open | 46 | 28 | 28 | 21.6 |
| TR-H-301 jaw frame | sideways at the lower beak | 12 | 8 | 6 | 0.8 |

The highest tension sits in a corner, less than a millimeter wide. There nylon gives way a little before it breaks, and
the next grains take over. The calculation does not know that: it shows more than there will be. What counts is the
column beside it. Drops, wear, cold and years in the sun are in neither.

Nylon is soft. With 30 N the tip of the snout gives way by about 27 mm upward, 22 mm downward and 23 mm sideways, all
these parts together, and springs back. After a tap the head swings at about 13 Hz, well above the speed of its
gestures.

## What a finger feels

| Where | Force on a finger | What limits it |
| --- | --- | --- |
| Mouth, finger 30 mm in front of the hinge | 11 N | clutch of the jaw |
| Mouth, finger 40 mm in front of the hinge | 8 N | clutch of the jaw |
| Mouth, finger 60 mm in front of the hinge | 5 N | clutch of the jaw |
| Mouth, finger 100 mm in front of the hinge | 3 N | clutch of the jaw |
| Mouth, finger 170 mm in front of the hinge | 2 N | clutch of the jaw |
| Edge of a lid | 5 N for 0.1 s, then 2 N | current limit of its servo |
| Front end of a brow | 3 N, then 1 N | current limit of its servo, soft ridge |

## Play by hand

The maker gives no play for these gears. 0.5° is assumed.

| Cause | Snout tip moves, mm |
| --- | --- |
| gears of one servo | 1.9 |
| bearings of its links | 0.4 |
| bearings of the yaw axle | 0.2 |
| foot on its four heads | 0.9 |
| together | 3.3 |

<!-- end: calculations -->
