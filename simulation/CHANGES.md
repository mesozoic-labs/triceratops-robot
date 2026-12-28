# What is different from the training model

Written by `python -m simulation.changes`. Do not edit. The other side is the model on which the walks of December 2026
were trained, `triceratops_horridus` / `robot` in
[mesozoic-labs](https://github.com/mesozoic-labs/mesozoic-labs/tree/main/environments/triceratops_horridus).
Nothing here has been built, weighed or measured.

## Weight

| | kg | Center of mass, x and z in mm | Against December |
| --- | --- | --- | --- |
| Training model of December | **15.50** | 18.2, -29.2 |  |
| Today, empty | **17.38** | 25, -37.2 | +1.88 kg, +12 %, 6.8 mm further forward |
| With the planned parts for expression | **18.16** | 32.6, -34.5 | +2.66 kg, +17 %, 14.4 mm further forward |
| With the whole reserve, planned parts included | **18.58** | 28, -32.6 | +3.08 kg, +20 %, 9.8 mm further forward |

The center of mass should lie 0 to 10 mm further back than December's (`mass.center_behind` in
[expression.yaml](../robot/expression.yaml)). **It does not:** empty it lies 6.8 mm further forward, with the
planned parts it lies 14.4 mm further forward, with the whole reserve it lies 9.8 mm further forward.

What "empty" is made of:

| | kg | |
| --- | --- | --- |
| Known | 9.18 | drawn parts (volume times density) and data of makers and shops. Not weighed |
| Estimated | 2.37 | front legs 1.25, hind legs 0.15, head 0.76, tail 0.20. The front legs follow from the hind legs, the rest is December's, most of it with 21 % added for growth |
| Aim | 5.82 | what the trunk's parts may weigh. Nobody has designed them, or shown yet that they can weigh so little |

**Not in it yet: the electric parts that were chosen since December.** The trunk still counts December's
estimate for them. Two contactors, the safety relay, converters, fuses, terminals and wires weigh about
1.9 kg more. With them the robot comes to about 20.4 kg with the planned parts for expression. Lighter parts
can take up to 1.0 kg of it away again. They are chosen when the body is drawn.

How sure are the front legs? Hip, yoke, lower link and foot are meant to be the same parts as behind. Only
the upper link with its pushrod will be different: shorter, and for a larger drive. Without that drive it
weighs 0.50 kg here. If it comes out a quarter heavier or lighter, the robot weighs 0.25 kg more or less.

On top of "empty", not in the model until you ask for it:

| | kg | |
| --- | --- | --- |
| Planned for the expression | 0.78 | `planned` in [bodies.yaml](../robot/bodies.yaml) |
| Whole reserve | 1.20 | head 0.35, front 0.37, back 0.23, tail 0.25 |

## Standing

Simulated, a second after the robot has come to rest. 1 is the torque that a drive can hold for as long as
you like (`torque_rms` in robot.yaml, provisional). Heat grows with the square. If you wait longer, the
numbers creep up, because the simulated feet slide apart by a few millimeters in ten seconds.

|  | December | Today, empty | With the planned parts | With the whole reserve |
| --- | --- | --- | --- | --- |
| Load on a front and on a hind foot, N | 41 and 36 | 47 and 39 | 50 and 39 | 50 and 41 |
| Hottest drive, standing | 0.44, hind knee | 0.48, hind knee | 0.48, hind knee | 0.51, hind knee |
| Hottest drive, pose `paw`, the hardest of them | 0.58, hind knee | 0.65, hind knee | 0.69, front knee | 0.70, hind knee |

## Bodies

Centers in millimeters from the start of the body: x, y, z. For the right side y is mirrored.

| Body | December, kg | center | Today, kg | center | Why |
| --- | --- | --- | --- | --- | --- |
| `torso` | 8.698 | -3.3, 0, -12.1 | 8.328 | 14.2, 0, -24.5 | The four hip modules of [cad/leg](../cad/leg/README.md) instead of the December roll drives with their booms and plates, the camera in the chest, and another allowance or aim for what is not drawn (see above) |
| `head` | 0.318 | 16.9, 0, 5.5 | 0.256 | 16.1, 0, 5.3 | Half of the neck's hub moved on to `head_yaw` |
| `head_yaw` | 0.504 | 47.5, 0, 33.9 | 0.063 | 20, 0, 6.4 | Only the middle stage of the neck. The skull hangs on the new `head_roll` |
| `head_roll` |  |  | 0.504 | 47.5, 0, 13.9 | New: the skull with horns and frill, which hung on `head_yaw` before |
| `left_brow`, `right_brow` |  |  | 0.005 | 28.9, -10.9, 5.6 | New: moving brows (D78). The ridge only |
| `reserve_head`, `reserve_tail`, `reserve_front`, `reserve_back` |  |  | 0.000 | 0, 0, 0 | New: 0 until somebody sets it. The most it may carry stands above |
| `fl_roll_yoke`, `fr_roll_yoke` | 0.384 | 1, 15.4, 0 | 0.646 | 2.1, 23.6, 2.9 | The drawn leg in the place of December's tubes: plates, walls, screws, bearings, stops, guards |
| `fl_upper_link`, `fr_upper_link` | 1.020 | -87.9, 5.9, -10.2 | 1.324 | -83.9, 33.5, -15.3 | Derived from the drawn hind leg: its parts with the front's lengths and the X6. The front leg itself is not drawn |
| `fl_lower_link`, `fr_lower_link` | 0.145 | 35, 11, -58.3 | 0.169 | 38.4, -0.2, -64 | Derived from the drawn hind leg: its parts with the front's lengths and the X6. The front leg itself is not drawn |
| `fl_foot`, `fr_foot`, `rl_foot`, `rr_foot` | 0.090 | 0, 0, -11.6 | 0.066 | -0.1, 0, -18 | The drawn leg in the place of December's tubes: plates, walls, screws, bearings, stops, guards |
| `rl_roll_yoke`, `rr_roll_yoke` | 0.384 | -1, 15.4, 0 | 0.646 | -2.1, 23.6, 2.9 | The drawn leg in the place of December's tubes: plates, walls, screws, bearings, stops, guards |
| `rl_upper_link`, `rr_upper_link` | 0.588 | 58.3, 2.5, -68 | 0.878 | 60, 22.1, -70.9 | The drawn leg in the place of December's tubes: plates, walls, screws, bearings, stops, guards |
| `rl_lower_link`, `rr_lower_link` | 0.144 | -44.7, -8.7, -51.8 | 0.169 | -47.5, -0.2, -56.2 | The drawn leg in the place of December's tubes: plates, walls, screws, bearings, stops, guards |

## Joints

Angles in degrees.

| Joint | What | December | Today | Why |
| --- | --- | --- | --- | --- |
| `neck_pitch` | stops | -20, 20 | -28, 30 | Planned range of head and tail ([expression.yaml](../robot/expression.yaml)) |
| `neck_pitch` | friction | 0 N·m | 0.25 N·m | What keeps head and tail in place without power (`balance` in expression.yaml) |
| `neck_pitch` | spring | -0.216 N·m at zero, -0.4 N·m per rad | -0.31 N·m at zero, -0.24 N·m per rad | What keeps head and tail in place without power (`balance` in expression.yaml) |
| `neck_pitch` | commands | -20, 20 | -25, 28 | The most that a program may ask for (`range_deg` in expression.yaml) |
| `neck_pitch` | torque | 1.19 N·m | 1.5 N·m | What the slip clutch lets through (`ports.clutch` in expression.yaml) |
| `neck_yaw` | stops | -35, 35 | -38, 38 | Planned range of head and tail ([expression.yaml](../robot/expression.yaml)) |
| `neck_yaw` | friction | 0 N·m | 0.3 N·m | What keeps head and tail in place without power (`balance` in expression.yaml) |
| `neck_yaw` | torque | 1.19 N·m | 1 N·m | What the slip clutch lets through (`ports.clutch` in expression.yaml) |
| `neck_roll` | stops | none | -28, 28 | New: the head tilts (D77) |
| `neck_roll` | commands | none | -25, 25 | The most that a program may ask for (`range_deg` in expression.yaml) |
| `neck_roll` | torque | none | 0.7 N·m | New: the head tilts (D77) |
| `jaw` | stops | -2, 16 | -2, 28 | Planned range of head and tail ([expression.yaml](../robot/expression.yaml)) |
| `jaw` | friction | 0 N·m | 0.03 N·m | What keeps head and tail in place without power (`balance` in expression.yaml) |
| `jaw` | spring | none | -0.03 N·m at zero, -0.11 N·m per rad | What keeps head and tail in place without power (`balance` in expression.yaml) |
| `jaw` | commands | -1, 14 | 0, 25 | The most that a program may ask for (`range_deg` in expression.yaml) |
| `jaw` | torque | 1.19 N·m | 0.33 N·m | What the slip clutch lets through (`ports.clutch` in expression.yaml) |
| `left_lid`, `right_lid` | stops | -3, 50 | -3, 125 | Planned range of head and tail ([expression.yaml](../robot/expression.yaml)) |
| `left_lid`, `right_lid` | commands | 0, 46 | 0, 122 | The most that a program may ask for (`range_deg` in expression.yaml) |
| `left_lid`, `right_lid` | torque | 0.364 N·m | 0.0878 N·m | Another servo, limited to 0.6 A |
| `left_brow`, `right_brow` | stops | none | -25, 25 | New: moving brows (D78) |
| `left_brow`, `right_brow` | commands | none | -22, 22 | The most that a program may ask for (`range_deg` in expression.yaml) |
| `left_brow`, `right_brow` | torque | none | 0.25 N·m | New: moving brows (D78) |
| `tail_yaw` | stops | -24, 24 | -27, 27 | Planned range of head and tail ([expression.yaml](../robot/expression.yaml)) |
| `tail_yaw` | friction | 0 N·m | 0.1 N·m | What keeps head and tail in place without power (`balance` in expression.yaml) |
| `tail_yaw`, `tail_pitch` | torque | 0.98 N·m | 0.7 N·m | What the slip clutch lets through (`ports.clutch` in expression.yaml) |
| `tail_pitch` | stops | -15, 15 | -18, 33 | Planned range of head and tail ([expression.yaml](../robot/expression.yaml)) |
| `tail_pitch` | friction | 0 N·m | 0.05 N·m | What keeps head and tail in place without power (`balance` in expression.yaml) |
| `tail_pitch` | spring | none | +0.14 N·m at zero, -0.001 N·m per rad | What keeps head and tail in place without power (`balance` in expression.yaml) |
| `tail_pitch` | commands | -15, 15 | -15, 30 | The most that a program may ask for (`range_deg` in expression.yaml) |
| `fl_roll`, `fr_roll` | stops | -18, 24 | -16, 24 | At -18° left and right feet could meet (A9 in the decision log) |
| `fl_roll`, `fr_roll`, `rl_roll`, `rr_roll` | torque at 3.5 to 4° beyond the stop | none | 34 N·m | The rubber of the stops, as calculated in cad/leg/strength.py |
| `fl_roll`, `fr_roll` | commands | -18, 24 | -14, 22 | The software limit: the firmware refuses more |
| `fl_pitch`, `fr_pitch`, `rl_pitch`, `rr_pitch` | torque at 3.5 to 4° beyond the stop | none | 48 N·m | The rubber of the stops, as calculated in cad/leg/strength.py |
| `fl_pitch`, `fr_pitch`, `rl_pitch`, `rr_pitch` | commands | -38, 38 | -36, 36 | The software limit: the firmware refuses more |
| `fl_flexion`, `fr_flexion`, `rl_flexion`, `rr_flexion` | torque at 3.5 to 4° beyond the stop | none | 32 N·m | The rubber of the stops, as calculated in cad/leg/strength.py |
| `fl_flexion`, `fr_flexion`, `rl_flexion`, `rr_flexion` | commands | -47, 36 | -45, 34 | The software limit: the firmware refuses more |
| `fl_ankle`, `fr_ankle`, `rl_ankle`, `rr_ankle` | damping | 0.0909 N·m·s/rad | 0.02 N·m·s/rad | The December review's advice. Nobody has measured it |
| `rl_roll`, `rr_roll` | stops | -18, 24 | -13.5, 24 | At -18° left and right feet could meet (A9 in the decision log) |
| `rl_roll`, `rr_roll` | commands | -18, 24 | -11.5, 22 | The software limit: the firmware refuses more |

## What can touch something

Sizes and places in millimeters. For the right side y is mirrored.

| Shape | December | Today | Why |
| --- | --- | --- | --- |
| `fl_x4_roll_stator_collision`, `fr_x4_roll_stator_collision` | cylinder 55 thick, 61 long, at 332, 76, -40 | cylinder 55 thick, 61 long, at 333, 76, -40 | As drawn: the drive sits further out on the hip module |
| `fl_hip_carrier_collision`, `fr_hip_carrier_collision` | none | 92 × 65 × 70, at 259, 53, -39 | New: spine, bulkhead and plate of the hip module |
| `rl_x4_roll_stator_collision`, `rr_x4_roll_stator_collision` | cylinder 55 thick, 61 long, at -332, 76, 0 | cylinder 55 thick, 61 long, at -333, 76, 0 | As drawn: the drive sits further out on the hip module |
| `rl_hip_carrier_collision`, `rr_hip_carrier_collision` | none | 92 × 65 × 70, at -259, 53, 1 | New: spine, bulkhead and plate of the hip module |
| `fl_x4_pitch_stator_collision`, `fr_x4_pitch_stator_collision`, `rl_x4_pitch_stator_collision`, `rr_x4_pitch_stator_collision` | cylinder 55 thick, 61 long, at 0, 18, 0 | cylinder 55 thick, 61 long, at 0, 11, 0 | As drawn: closer to the roll axis |
| `fl_shoulder_yoke_collision`, `fr_shoulder_yoke_collision` | none | 83 × 56 × 83, at -4, 66, -2 | New: the yoke can be touched |
| `fl_upper_strut`, `fr_upper_strut` | round 22 thick, 128 long, at -47, 0, -43 | 171 × 36 × 43, at -47, 0, -43 | The real width of the drawn link instead of a thin tube |
| `fl_x6_flexion_stator_collision`, `fr_x6_flexion_stator_collision` | cylinder 80 thick, 68 long, at -94, 5, -5 | cylinder 109 thick, 118 long, at -94, 41, -5 | Outside the thigh (D76), with its bumper |
| `fl_lower_strut`, `fr_lower_strut` | round 19 thick, 184 long, at 47, 0, -79 | 208 × 18 × 24, at 47, 0, -79 | The real width of the drawn link instead of a thin tube |
| `fl_sole`, `fr_sole`, `rl_sole`, `rr_sole` | round 48 thick, 40 long, at 0, 0, -12, contact 0.006, 1; 0.93, 0.99, 0.002 | round 48 thick, 40 long, at 0, 0, -12, contact 0.012, 1; 0.85, 0.93, 0.006 | Another sole (`rubber` in [bodies.yaml](../robot/bodies.yaml)) |
| `rl_shoulder_yoke_collision`, `rr_shoulder_yoke_collision` | none | 83 × 56 × 83, at 4, 66, -2 | New: the yoke can be touched |
| `rl_upper_strut`, `rr_upper_strut` | round 22 thick, 188 long, at 60, 46, -72 | 231 × 36 × 43, at 60, 0, -72 | The real width of the drawn link instead of a thin tube |
| `rl_x4_flexion_stator_collision`, `rr_x4_flexion_stator_collision` | cylinder 55 thick, 61 long, at 58, 0, -69 | cylinder 84 thick, 111 long, at 58, 38, -69 | Outside the thigh (D76), with its bumper |
| `rl_lower_strut`, `rr_lower_strut` | round 19 thick, 184 long, at -60, 0, -70 | 208 × 18 × 24, at -60, 0, -70 | The real width of the drawn link instead of a thin tube |

## Sensors and marks that moved

Millimeters from the origin of the chassis: x, y, z.

| Name | December | Today | Why |
| --- | --- | --- | --- |
| `oak_d_lite_rgb` | 216, 0, 57 | 397, 0, -95 | On the trunk the neck was in its way. Now it has its place in the chest |

## New names

- Bodies: `head_roll`, `left_brow`, `right_brow`, `reserve_head`, `reserve_tail`, `reserve_front`, `reserve_back`
- Joints: `neck_roll`, `left_brow`, `right_brow`
- Sensors: `neck_roll_angle`, `neck_roll_effort`

## Left as it was

The motor rig has to measure these first. They change in a second step, together with what is not in this
file: the torque per ampere, the delay, and the torque that a drive can hold for long.

| What | Value | Joints |
| --- | --- | --- |
| damping | 0.04 N·m·s/rad | neck_pitch; neck_yaw; tail_pitch; tail_yaw |
| armature | 0.0002 kg·m² | all legs: ankle; neck_pitch; neck_yaw; tail_pitch; tail_yaw |
| gains | 8 N·m/rad, 0.3 N·m·s/rad | neck_pitch |
| gains | 6 N·m/rad, 0.2 N·m·s/rad | neck_yaw |
| damping | 0.01 N·m·s/rad | jaw |
| armature | 0.0003 kg·m² | jaw |
| gains | 3 N·m/rad, 0.08 N·m·s/rad | jaw |
| friction | 0 N·m | all legs: ankle; left_lid; right_lid |
| damping | 0.001 N·m·s/rad | left_lid; right_lid |
| armature | 2e-05 kg·m² | left_lid; right_lid |
| gains | 0.2 N·m/rad, 0.004 N·m·s/rad | left_lid; right_lid |
| gains | 5 N·m/rad, 0.15 N·m·s/rad | tail_yaw |
| gains | 8 N·m/rad, 0.2 N·m·s/rad | tail_pitch |
| friction | 0.6 N·m | all legs: roll; all legs: pitch; all legs: flexion |
| damping | 0.14 N·m·s/rad | all legs: roll; all legs: pitch |
| armature | 0.03888 kg·m² | all legs: roll; all legs: pitch; hind legs: flexion |
| torque | 21 N·m | all legs: roll; all legs: pitch |
| gains | 150 N·m/rad, 5 N·m·s/rad | all legs: roll; all legs: pitch; all legs: flexion |
| damping | 0.2 N·m·s/rad | all legs: flexion |
| armature | 0.02539 kg·m² | front legs: flexion |
| torque | 37.8 N·m | front legs: flexion |
| torque | 18.9 N·m | hind legs: flexion |

Leg lengths, sensors, step size and solver are the same too: `simulation/tests` compares them.
