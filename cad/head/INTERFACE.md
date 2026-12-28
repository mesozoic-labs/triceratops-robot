# Interface of the head's skeleton

What the people who design a skin, the electronics or a program need to know: where a face is screwed on, what moves
how, which room stays free. Version 7, 24 Dec 2026. Nothing here is built, bought or measured. Lengths are in
millimeters. "x, y, z" are the robot's axes: x to the front, y to its left, z up, every joint at zero, measured as in
[robot/expression.yaml](../../robot/expression.yaml). Numbers are for the left side; the right side is its mirror
image.

The skeleton works without a face. Everything here stays when parts inside it change. The tables are written by
[build.py](build.py) and [sweep.py](sweep.py). A test compares those of the first one with the drawing.

New in version 7: section 5, for whoever designs the body, with the weight that stands in for the head. And the rooms
for a skin now hold more: lever and link of the jaw, and for the skull the frame of the jaw and the loop of the cables
too.

New in version 6: **the whole shape of the animal fits, deep chin and wide frill too.** Beside front legs the turn now
counts in the rules for the angles (`guard`), so no skin has to give way to the hips. The room files hold these rules.

New in version 5: the arms of the jaw's frame are 1.8 thicker outside, up to 72.4 from the middle, where they meet the
hinge. The opening in the roof behind the pads reaches further back. The tube of the tilt is held in front, too, so
nothing may be put on the front end of the yaw plate. No pad has moved.

New in version 4: the second chin pad moved 12 forward; the files in `room/` hold the front legs too; the nose-down stop
is at 30° instead of 31°; 365 g are left for the skin; joints, masses and forces now stand in `robot/expression.yaml`.

**Keep hands out while it moves.** Where the open head moves, skull and neck can pinch with up to 160 N
([docs/expression.md](../../docs/expression.md), "Where it pinches"). Press STOP before you reach in.

## 1. What moves

<!-- made by cad/head/build.py: axes -->

| Joint, and name of the group that it moves | Turns against | Point on its axis, x, y, z | Axis | Range | Hard stops | Positive |
| --- | --- | --- | --- | --- | --- | --- |
| `neck_pitch` | `trunk` | 324, 0, 80 | 0, 1, 0 | -25° to 28° | -28°, 30° | nose down |
| `neck_yaw` | `neck_pitch` | 324, 0, 80 | 0, 0, 1 | -35° to 35° | -38°, 38° | to its left |
| `neck_roll` | `neck_yaw` | 324, 0, 100 | 1, 0, 0 | -25° to 25° | -28°, 28° | tips to its right |
| `jaw` | `neck_roll` | 352, 0, 63 | 0, 1, 0 | 0° to 25° | -2°, 28° | opens |
| `left_lid` | `neck_roll` | 383.2, 59, 97.5 | -0.775, 0.594, 0.217 | 0° to 122° | -3°, 125° | closes |
| `right_lid` | `neck_roll` | 383.2, -59, 97.5 | 0.775, 0.594, -0.217 | 0° to 122° | -3°, 125° | closes |
| `left_brow` | `neck_roll` | 361.9, 71.1, 114.9 | -0.632, -0.728, -0.266 | -22° to 22° | -25°, 25° | front end up |
| `right_brow` | `neck_roll` | 361.9, -71.1, 114.9 | 0.632, -0.728, 0.266 | -22° to 22° | -25°, 25° | front end up |

<!-- end: axes -->

- "Turns by the right-hand rule": thumb along the axis, the fingers show the positive way.
- Some corners are forbidden (`guard` in `robot/expression.yaml`): nose down plus jaw at most 28°, twice nose up plus
  tilt at most 65°. Where front legs stand, two more: nose down plus jaw plus half the turn at most 28°, nose up plus
  tilt plus half the turn at most 47°. No planned pose or mood needs more. A desk stand has no legs.
- The parts of the drawing carry the same names as groups. `trunk` stands still, `neck_roll` is the skull.
  `cad.head.layout.where(group, pose)` gives the place of a group in a pose as a 4 × 4 matrix.
- Lids: 0° is wide open, 122° shut. Their edge then stands 64° above and 58° below the middle of the eye.

## 2. For whoever makes a skin or another face

### Where it is screwed on

<!-- made by cad/head/build.py: pads -->

| Pad (left; the right one is its mirror image) | Moves with | Middle of its face, x, y, z | Looks to | Holds | Screw reaches in |
| --- | --- | --- | --- | --- | --- |
| snout lower | `neck_roll` | 458.7, 14, 56 | 1, 0, 0 | M3 | 6.2 to 7.5 |
| snout upper | `neck_roll` | 458.7, 14, 86 | 1, 0, 0 | M3 | 6.2 to 7.5 |
| roof | `neck_roll` | 388, 29, 125.5 | 0, 0, 1 | M3 | 6.4 to 9 |
| side | `neck_roll` | 336.5, 66, 122 | 0, 1, 0 | M3 | 5 to 6.4 |
| cheek | `neck_roll` | 378.5, 58.17, 61.2 | 0.506, 0.862, 0 | M3 | 6 to 8 |
| frill 1 | `neck_roll` | 303.5, 55.5, 141 | 0, 1, 0 | M4 | 5.8 to 8 |
| frill 2 | `neck_roll` | 311, 55.5, 149 | 0, 1, 0 | M4 | 5.8 to 8 |
| frill boss | `neck_roll` | 317, 55.5, 134 | 0, 1, 0 | bore 17.6 | up to 6 |
| chin 1 | `jaw` | 395, 42.6, 28 | 0, 0, -1 | M3 | 5.4 to 9 |
| chin 2 | `jaw` | 471, 19.5, 28 | 0, 0, -1 | M3 | 5.4 to 9 |

<!-- end: pads -->

- Every pad has a metal nut that cannot turn. All screws are M3 or M4 with socket heads, 0.5 or 1.5 N·m. "Screw reaches
  in" counts from the face of the pad: shorter does not fill the nut, longer hits something.
- **Snout** on the four pads in front. Its load, a push of 30 N at the beak, goes into this plate.
- **Lower jaw** on the four chin pads, screws from below.
- **Cheeks and top of the head** on roof, side and cheek pads.
- **Frill, a part of its own (D79):** two M4 on each side, and a boss of 17.4 in each bore. The bosses carry it, the
  screws only stop it from turning. Leave the screws out, and it turns about the bosses: that is how it can move one
  day. For that day keep a box free in its root on each side, 34 × 26 × 20: middle at (285.8, ±70, 163.3), long side at
  126° from x toward z, 26 along y. A servo XL330 with its lever fits there, 3 mm from the surface of the anatomical
  frill.
- **Mass: at most 305 g on the skull** (skin, horns, beak, frill) **and 60 g on the jaw,** with paint and screws. The
  grams of everything else stand in [CALCULATIONS.md](CALCULATIONS.md#weight). Then the moving frill of D79 still fits
  later. If it is given up, 40 g more are free.

  **Two shells of 1.5 mm are too heavy.** The anatomical shape has this much surface (from the project's meshes). One
  square centimeter of nylon, 1 mm thick, weighs 0.10 g:

  | Part | Surface, cm² | For example | Grams |
  | --- | --- | --- | --- |
  | face with cheeks | 1,108 | 1.2 mm, open at the rear | 120 |
  | frill, as one sheet instead of front and back | 757 | 1.2 mm, with a rim | 95 |
  | two brow horns | 457 | shorter and rounder (D78), 1 mm in TPU | 35 |
  | upper beak and nose horn | 115 | 1.2 mm | 14 |
  | lower jaw with its beak and the floor of the mouth, from x = 372 on | 373 | 1.4 mm | 52 |
  | screws, bosses, ribs, paint | | | 45 |

  That makes 361 g (estimated). It is tight: save where nobody presses, not at the edges that people touch.
- **Balance:** the spring is set for a skin with its middle at (358, 0, 134). A lighter one is no problem: its screw has
  14 turns of reserve.

### Room that stays free

- [`room/skull.stl`](room/skull.stl) and [`room/jaw.stl`](room/jaw.stl) are the room that everything else sweeps, seen
  from the skull and from the lower jaw: neck, port, stand, front legs, lever and link of the jaw, and for the skull
  also the frame of the jaw and the loop of the cables behind the tube. Neck, jaw and stand: up to the hard stops,
  because a hand can push the head there. Body and front legs of the robot: at all angles that the program may use
  beside them. A skin that stays outside of both files touches nothing but itself. They are good to about 1 mm and
  already hold 1.5 mm of air. They are made for a face of up to 165 to each side, x 190 to 545, z up to 290. For a
  larger one change `LIMITS` in [sweep.py](sweep.py) and run it again.
- `python -c "from cad.head import sweep; print(sweep.nearest([[430, 40, 30]], 'jaw'))"` says how near a point of a face
  comes to all of that. A minute to start, then thousands of points at once.
- The check of the skeleton also takes parts of a skin and prints every gap under 1 mm: `check.moving(extra=items)` from
  [check.py](check.py). Each item names the group that it moves with, `neck_roll` or `jaw`.
- Between skin and skeleton leave 1 mm where nothing moves, 1.5 mm where something does.
- **Widest places of the skeleton,** besides eyes and brows: the arms of the jaw's frame, 72.4 from the middle at x 355
  to 371, z 51 to 58. They swing with the jaw.
- **No gap between 4 and 25 that opens and closes**, except at the mouth and the lids. The skeleton has such gaps; the
  skin covers them:
  - **Around the neck** goes a soft collar. Its lower end is tied into the groove around the base of the neck (z 33 to
    35.8, 1.8 deep, an octagon of 80 × 80) with a cord or a cable tie. Then it comes off with the head when the foot
    lets go. Its upper end belongs to the skin.
  - **The corner of the mouth** is closed up to x = 382, 30 from the hinge. A finger there feels 11 N, 60 from the hinge
    5 N. Further back it would be more than a child should feel.
  - **Inside the mouth** a throat sheet behind x = 402 hides link and spring of the jaw: they sit at x 385 to 402, y −20
    to 24, z 24 to 78. The palate stays above z = 49 in front of it.
- At full nod the lower jaw comes close to the front edge of the port. Begin its skin at x = 372, or a finger fits in
  between.
- **The palate** stays above z = 49 for x > 400, and above 52.5 over the rails of the jaw (24 to 30 on both sides of the
  middle, x 386 to 466).

**The front legs of the robot.** With the nose down and the head turned, the chin passes over the hip drives. With the
nose up, turned and tilted, the edge of the frill passes the shoulders. The rules of `guard` keep them apart. With them
the head of the living animal goes past: its chin keeps 2.8 from the legs, its cheeks 3.1, its frill 5.4 (calculated
with the project's meshes, and without play in the neck). So follow the animal there, and do not make it bigger. Beyond
the rules, by hand or at the hard stops, chin and frill touch the legs. Then a clutch slips, at 10 to 20 N at the chin
and at 5 N at the frill. This is how low the lower jaw may reach, seen from the jaw with the mouth shut, with 0.5 of
air:

<!-- made by cad/head/sweep.py: lower jaw -->

| x | y 0 | y 10 | y 20 | y 30 | y 40 | y 50 | y 60 | y 70 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 375 | 2 to 34 | 2 to 34 | 4 to 38 | 6 to 42 | 10 to 52 | 14 to 52 | 12 to 52 | 8 to 66 |
| 385 | up to 48 | up to 48 | up to 48 | up to 48 | -4 to 52 | 0 to 52 | 4 to 66 | 12 to 66 |
| 395 | up to 86 | up to 62 | up to 48 | -4 to 64 | 0 to 64 | 4 to 66 | 10 to 66 | 18 to 66 |
| 405 | -4 to 72 | -2 to 56 | -2 to 46 | 2 to 60 | 4 to 60 | 10 to 62 | from 16 | from 24 |
| 415 | 2 to 46 | 2 to 44 | 4 to 46 | 6 to 58 | 10 to 58 | 14 to 80 | from 22 | from 30 |
| 425 | -2 to 46 | -2 to 40 | -2 to 46 | 2 to 66 | 6 to 76 | from 10 | from 16 | from 24 |
| 435 | up to 46 | up to 44 | up to 50 | free | free | from -2 | from 0 | from 10 |
| 445 | up to 46 | up to 46 | up to 46 | free | free | free | free | free |
| 455 | up to 44 | up to 44 | up to 46 | free | free | free | free | free |
| 465 | free | free | free | free | free | free | free | free |
| 475 | free | free | free | free | free | free | free | free |
| 485 | free | free | free | free | free | free | free | free |

<!-- end: lower jaw -->

- The rows are x, the columns y to both sides. "free" means that nothing passes there above z = −6.
- **Behind x = 372** the cables to the robot's chest pass under the head. The skin of the lower jaw begins there, see
  above. The lower edge of the cheeks stays above z = 37 for x 350 to 370 and |y| under 55. The animal's is at 29 to 35.

### Eyes, lids and brows

They belong to the skeleton and are seen from outside. The skin leaves a round opening for each.

| | Left eye |
| --- | --- |
| Middle of the lens ball, C | (383.15, 59.01, 97.50) |
| The eye looks along n | (0.632, 0.728, 0.266) |
| u, to the front corner of the eye | see `cad.head.layout.EYE_U`; v is up, `EYE_V` |
| Lens | half ball of 38.1, clear acrylic. Its top is 19.05 above C |
| Lid | piece of a sphere shell, outside radius 22.2 around C |
| Anatomical skin | its plane lies 8 above C |

- **Opening:** at the height h above C the lid is √(22.2² − h²) wide. Leave 1 to 2 between that and the edge of the
  opening, all the way round. At h = 8 that is an opening of 43 to 45. A soft ring in the light green of the picture
  that the owner chose may sit on that edge.
- **Brow:** it turns ±25° about an axis through (361.9, 71.1, 114.9) along n. Its lower face runs at the height below,
  and the skin stays 0.8 under it all round, within 60 of the axis:

  | Distance from the axis | 0 to 20 | 28 | 36 | 42 | 48 | 60 |
  | --- | --- | --- | --- | --- | --- | --- |
  | Height over C, along n | 22.2 | 21.9 | 21.3 | 20.6 | 19.9 | 19.7 |

  Round its shaft the skin needs a hole of 18 up to the height 21.4. So the gap under the brow stays below 4 at every
  angle.
- Brows and lids are printed parts that can be painted: brows in soft TPU, lids in nylon. Paint them with the skin.
- To take the skin off, brows come off first: one M3 screw each, from outside.

## 3. For the electronics

What [electrical/head/INTERFACE.md](../../electrical/head/INTERFACE.md), version 7, asks for is built in. Also:

| Topic | How it is |
| --- | --- |
| Head board TR-H-703 | 1.2 thick, on four stands at x 302 and 374, y ±21, lower face at z 130. M3 × 10 from above, nuts below. Over its upper face 11 stay free, 15 for y −12 to 12, 18 for the USB plug (y −8 to 8 from x 330 to the front). The skin has to keep that too: z 142.2, 146.2 and 149.2 |
| Beside the board | left and right of it stand the brow servos: x 332 to 370, y ±37 to ±61. Behind x = 330 its sides are open |
| Turns of the servos | [drive.yaml](drive.yaml): jaw and brows with a table, everything else even. Checked with the firmware's own reader |
| Clutch of the jaw | sits on the servo's horn and slips at 0.25 N·m there. At the joint that is 0.33 N·m with the mouth shut and 0.56 N·m where the lever is steepest. `drive.yaml` names the second number, because the generator compares it with the servo's force at the steepest place |
| Lids | 0° to 122°, stops at −3° and 125°. The edge of the lid is 21 from its axis |
| Brows | XL330-M288: 0.72 servo degrees per degree, so 0.2 N·m at the horn is 0.14 N·m at the brow, less than 3 N at its front end |
| Horns | with its joint at zero each servo stands in the middle of its turn, give or take 30°. From there the lids turn 125° to one side only |
| **The picture on the display** | a solid half ball is glued on it with clear glue. It makes the picture look 1.5 times as large, and only the middle of the display is seen: a circle of 26. So draw the whole eye inside 26, a pupil of 6 looks 9 wide |
| Nose-down stop | at 30°, not 31°. The bare head touches nothing there, whatever turn and tilt |
| Finding the stops beside front legs | A skin meets hips or shoulders before a stop, if the head is turned or tilted. With the mouth shut and no tilt the turn has its whole way while the nose stands between 28° up and 10° down. With any tilt it has it between level and 10° down (calculated for the shape of the animal). So the turn finds its stops first, with the nose in the middle of that. Then nod and tilt follow, in either order: with the head tilted all the way the chin brushes the cables to the chest at the nose-down stop, by 1 to 2. On the desk stand any order will do |
| Cables through the tilt | tube of 16, 45 long, both edges rounded. **Three cables go through: first the one of the nod's servo, then USB, last the neck cable.** A tie holds them together at the front end of the tube. **The cable of the turn's servo goes another way:** from its right socket, up through the window of the yaw plate, flat over the plate, past the right claw of the cage and up to the cage's right arm (x 396, y −18, z 98). A cable tie holds it there from outside. Skull and jaw pass it at 1.6 or more ([cables.py](cables.py)). This servo is the last one of its chain, its left socket stays empty |
| Loop behind the tube | 106 between the tie at the tube and the tie at the post, 101 to 109 allowed. Mark the cables with tape. It bends to a radius of 23 at the tightest ([cables.py](cables.py), 39 positions) |
| Post for the cables | at the rear of the neck's base, x 279, y −7 to 7, z 36 to 51, two slots for cable ties of 3.6. Clamp both cables there. A fin on the block with the tube keeps the loop on its side |
| Stand board TR-H-713 | stands on its long edge on the inside of the left cheek, parts to the right, terminals up, round plug to the rear. Its plug looks out of the rear panel, hole of 16 at y 25, z −70. **The red lamp SERVO POWER is seen through a hole of 6 in the right cheek**, at x 179.5, z −30 |
| Later: two servos for the frill | inside the root of the frill, see above. Their cables go to SPARE. They then share the 4.5 A of the 5 V converter |

## 4. Port, stand and plugs

- Port: four M5 at 60 × 50, opening 36 × 26, as in `ports` of `robot/expression.yaml`. The stand has the same.
- The foot plate stays on the port with four M5 × 10. The head holds on to it with magnets and lets go at about 7 N·m. A
  lanyard of 120 catches it. Two plugs under the port, then the head is on or off.
- The face of the port is 152 above the desk. Head and stand need 470 × 350 of it.

## 5. For the body that carries the head

The body is built before the head (decision D82). These numbers are what it has to be ready for. They stand in
[robot/expression.yaml](../../robot/expression.yaml) too, under `mass`, `ports`, `power`, `cables` and `room`.
[`envelope.step`](envelope.step) shows port, reserved boxes, joints and both centers of mass in the robot's axes.

<!-- made by cad/head/build.py: module -->

| What hangs on the neck port | With the skin that is planned | Without skin |
| --- | --- | --- |
| everything, with foot and cables | 1.45 kg | 1.08 kg |
| what moves with the head | 1.16 kg | 0.80 kg |
| center of mass of everything, joints at zero: x, y, z | 345, 0, 88 | 338, 1, 78 |
| the same from the middle of the port's face | 83 in front, 62 above | 76 in front, 52 above |
| the same while the head moves | 68 to 86 in front, up to 21 to each side, 44 to 75 above |  |

<!-- end: module -->

**Until the head is built, a weight stands in for it.** Two lines say what it has to be:

- **1.45 kg, center of mass 83 in front of the middle of the port's face and 62 above it.** Four screws M5 hold it.
- **No larger than a box from x = 222 to 470, 60 to each side, z = 36 to 146.** Only a foot of 80 × 80 reaches down to
  the port. A block of that size stays 16 away from the front legs at every angle, and its middle is in the right place.
  In pine it weighs about 1.5 kg.

**Port.** Four screws, one plug, one USB cable, as in section 4. Design the plate for 20 N·m and 300 N in any direction.
The head never asks for that much: its foot lets go at 7 N·m, give or take 1.5, and the hardest instant in the
simulation is 5.3 N·m.

**Current,** from the body into the plug:

| Rail | At most | Fuse | The parts drawn here, in normal use | All of them at once | After a stop |
| --- | --- | --- | --- | --- | --- |
| `SERVO_12V` | 5.5 A | 7.5 A | 0.5 A | 3.7 A | off |
| `ON_5V` | 2 A | 4 A | 0.6 A | 1.1 A | stays on |

**Cables.** Neck cable and USB cable come up through the opening of the port, a bundle 10 thick. Their plugs lie in the
box `plugs_front`. In the box `slack_front` lie 160 of slack: the cables follow when the foot lets go. The loop inside
the neck belongs to the head.

**The room that the head sweeps** is [`room/body.stl`](room/body.stl), in the robot's axes. Nothing of the body or its
skin may reach into it. It is the head of the living animal, cut back where section 2 asks a skin to leave room, at all
angles that the program may use beside front legs, with 1.5 of air. So a skin that follows the animal stays inside. The
neck itself keeps to its own boxes, `neck_base`, `neck_column` and `neck_pivot`. By hand the head goes up to 3° further
in every joint, and the rules for the turn do not hold a hand back. If it touches the body there, a clutch slips. This
is how low the head comes, z at each x and y:

<!-- made by cad/head/sweep.py: body -->

| x | y 0 | y 25 | y 50 | y 75 | y 100 | y 125 | y 150 | y 175 | y 200 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 140 | 161 | 146 | 130 | 115 | 116 | 143 | free | free | free |
| 160 | 149 | 135 | 121 | 106 | 104 | 108 | 143 | free | free |
| 180 | 138 | 124 | 111 | 97 | 87 | 99 | 107 | free | free |
| 200 | 125 | 115 | 102 | 87 | 77 | 77 | 94 | 139 | free |
| 220 | 115 | 105 | 92 | 79 | 68 | 70 | 83 | 98 | free |
| 240 | 108 | 100 | 84 | 64 | 57 | 64 | 69 | 94 | free |
| 260 | 86 | 88 | 70 | 46 | 45 | 59 | 67 | 94 | free |
| 280 | 102 | 85 | 32 | 41 | 41 | 54 | 67 | 91 | 131 |
| 300 | 122 | 90 | 21 | 29 | 41 | 52 | 70 | 85 | 132 |
| 320 | 13 | 13 | 10 | 22 | 40 | 53 | 76 | 91 | 134 |
| 340 | −16 | −13 | −1 | 8 | 20 | 50 | 73 | 87 | 132 |
| 360 | −30 | −26 | −14 | −3 | 7 | 24 | 70 | 91 | 131 |
| 380 | −40 | −37 | −26 | −13 | −3 | 7 | 73 | 103 | free |

<!-- end: body -->

It reaches from x = 102 to 592, 227 to each side, and from z = −90 to 320. Of the boxes in `room` of
[robot/expression.yaml](../../robot/expression.yaml) it touches only two, besides those of the neck itself:
`cable_front` and `cable_chest`, by up to 3, at the upper edge where they meet (x 313 to 332). So the cables in there
have to keep that corner free.
