# Motor test bench

**Status, December 2026: designed and checked on the computer. Not approved for purchase, not bought, not built.**
Every number here is calculated, estimated or from a data sheet. Nothing is measured.

This is the full bench, for three X4 and one X6. The project starts with a smaller rig for one X4 and one X6, because
the full bench costs more than twice as much. This design stays for whoever needs its more exact numbers, or tests
with two drives face to face.

How to build it, step by step: [chapter 4 of the guide](../../docs/guide/04-build-the-bench.md).

## Which test uses which setup

The tests are in the order in which their answers decide the robot. One frame carries all four setups.

| Question | Setup | What the bench does |
| --- | --- | --- |
| 1. How heavy does the rotor feel at the output (reflected inertia), X4 and X6? | A, then B | The same torque steps in both directions, first with the bare flange, then with the steel disc. The drive's own encoder gives the acceleration. |
| 2. Which way is positive? Does the zero survive a power cycle? | A | The flange turns freely. A pencil line on flange and plate shows the zero. |
| 2. What do the gains mean, and how much torque does one ampere make? | C | The arm presses on the load cell, in both directions. |
| 3. What torque does a drive hold forever at 0 rpm? | C | Locked arm. First on the aluminium plate, then on the nylon plate. |
| 3. And at 10 to 30 rpm? | D | The drive under test turns, the second one brakes. |
| 4. How long from command to torque? | C, 180 mm hole | Torque steps, load cell read 1,000 times per second or faster. |
| 5. What happens above 83 rpm at 48 V, and where does the braking energy go? | B or D | The disc stores up to 15 J, which comes back when the drive brakes. |

### Setup A: free output

![Setup A: the drive on its plate, output free](../../docs/guide/images/bench/setup-a.png)

### Setup B: known inertia

![Setup B: the steel disc on the output](../../docs/guide/images/bench/setup-b.png)

### Setup C: locked arm

![Setup C: the lever arm tied to the frame through a load cell](../../docs/guide/images/bench/setup-c.png)

### Setup D: face to face

![Setup D: two drives with a coupling between them](../../docs/guide/images/bench/setup-d.png)

## How it is made, and why

- **Frame.** Two side members and two rails of 40 mm T-slot profile with slot 8, sold all over the world. Each drive
  sits on two posts. The forces of the locked arm and of the two drives stay inside the frame. Only a drive that
  speeds up the disc pushes against the table, so two clamps are enough.
- **Drive plate.** The mount must not flatter the drive: a thick plate would cool it better than the robot's leg can.
  So the plate is 6 mm of bare 6061 aluminium with 547 cm² of surface (X4) or 528 cm² (X6), about as much as the leg's
  yoke. Four plastic insulators hold it 25 mm away from the frame. They let 0.03 W/K through, the plate gives off
  about 0.45 W/K.
- **Nylon plate.** The same shape and the same holes in printed PA12. It gives off a tenth of the heat, and it is
  forty times softer against turning. Test it with no more than 15 N·m (X4) or 20 N·m (X6).
- **Output flange.** It stays on the drive and carries arm, disc or coupling on the same six M6 threads.
- **Lever arm.** Two holes, 110 mm for the X4 and 180 mm for the X6. At the drives' peak torque both press with about
  330 N, two thirds of what the 50 kg load cell is made for. A ground shoulder screw, rod ends without play and lock
  nuts keep the arm free of play, so it can press both ways.
- **Steel disc.** 300 mm across, 10 mm thick, 5.5 kg. Its inertia is 0.0622 kg·m², six times the smaller and 0.6 times
  the larger value that the X4's rotor may have. You check it with a scale and a tape measure.
- **Coupling.** Three pins on each side stand in a rubber disc, which forgives axes that are 0.2 mm apart. Three nylon
  screws hold one side. They break at 21 to 33 N·m, below the 36 N·m that an X4 takes for seconds, so an X6 with 60
  N·m cannot destroy the X4 that brakes it.
- **Hood.** 4 mm polycarbonate over everything that turns or presses. The guard switch on the left opens both channels
  of the stop circuit as soon as the hood is lifted. Air and cables pass through two notches in the back wall. They
  are 18 mm high, and the nearest moving part is 141 mm behind them.
- **Emergency stop.** On the right side member, where your hand comes first. The middle of the button is 84 mm in
  front of the hood.

## What the test programs need

[`constants.json`](constants.json) holds lever lengths, inertias, load cell data and the stiffness of the locked arm,
in SI units. The build program writes it from the model.

**Inertia of the rotor.** Let a₁ be the acceleration with the bare flange and a₂ the one with the disc, both with the
same torque. Take each as the mean of speeding up and braking with that torque: then friction drops out.

- Rotor plus flange: J = J_disc × a₂ / (a₁ − a₂). The torque is not needed.
- Torque: T = J_disc × a₁ × a₂ / (a₁ − a₂). Compare it with the torque per ampere from setup C. If both agree, both
  tests are right.
- J_disc is m × (D² + d²) / 8 from your own disc, plus 0.00025 kg·m² for its six screws and washers. Subtract the
  flange, 0.000236 kg·m² (X4) or 0.000239 (X6), from J.

**Torque from the load cell.** Force = reading in mV/V ÷ rated output × rated load. Torque = force × lever length,
corrected by the weight of the arm.

1. Read the zero before the cell is fitted, lying on its side with nothing on it.
2. Calibrate it once: hang it from a hook by one rod end and hang known weights of 5, 10 and 20 kg from the other one.
   The slope counts, not the nominal 2 mV/V.
3. The arm's own weight presses on the cell with about 4.5 N in the 110 mm hole and 3.6 N in the 180 mm hole. That is
   0.49 and 0.65 N·m.
4. Take every torque twice, once coming from below and once from above. The mean is free of most of the friction in
   the rod ends.

**Holding torque at 0 rpm.** A motor that stands still loads its three phases unevenly. Repeat the test at three or
more rotor angles and keep the hottest one. One turn of one rod end moves the arm by 0.65° in the 110 mm hole, which
is 23° at the X4's rotor. In the 180 mm hole it is 0.40°, or 8° at the X6's rotor.

**Delay.** Start from a small torque, about 2 N·m, so that all play is closed. The bench itself delays the reading:
subtract the time in the last table below.

**Temperatures.** Sensor 1 on the case of the drive under test, 2 on its plate, 3 on the plate of the load drive, 4 in
the air under the hood. The air under the hood gets about 14 K warmer than the room when two X4 hold 8.5 N·m each.
Compare the drives with that air, not with the room.

**Two drives face to face.** There is no torque sensor in setup D. The torque follows from the currents and the torque
per ampere from setup C. The difference between both drives is the friction of both gears.

## Parts to make

<!-- made by cad/bench/build.py: made parts -->

| Number | Part | Quantity | Material | Mass each |
| --- | --- | --- | --- | --- |
| [TR-B-101](../../machine/bench/TR-B-101_drive_plate_x4.pdf) | Drive plate X4 | 2 | 6061-T6 aluminium, milled | 388 g |
| [TR-B-102](../../machine/bench/TR-B-102_drive_plate_x6.pdf) | Drive plate X6 | 1 | 6061-T6 aluminium, milled | 365 g |
| [TR-B-103](../../print/bench/TR-B-103_drive_plate_x4_nylon.stl) | Drive plate X4, nylon | 1 | PA12 nylon (MJF), printed | 145 g |
| [TR-B-104](../../print/bench/TR-B-104_drive_plate_x6_nylon.stl) | Drive plate X6, nylon | 1 | PA12 nylon (MJF), printed | 137 g |
| [TR-B-111](../../machine/bench/TR-B-111_output_flange_x4.pdf) | Output flange X4 | 2 | 7075-T6 aluminium, turned | 300 g |
| [TR-B-112](../../machine/bench/TR-B-112_output_flange_x6.pdf) | Output flange X6 | 1 | 7075-T6 aluminium, turned | 295 g |
| [TR-B-121](../../machine/bench/TR-B-121_lever_arm.pdf) | Lever arm | 1 | 6061-T6 aluminium, milled | 400 g |
| [TR-B-122](../../machine/bench/TR-B-122_inertia_disc.pdf) | Inertia disc | 1 | S235 steel, laser cut | 5,514 g |
| [TR-B-131](../../machine/bench/TR-B-131_shear_ring.pdf) | Shear ring | 1 | 6061-T6 aluminium, turned | 127 g |
| [TR-B-132](../../print/bench/TR-B-132_coupling_disc.stl) | Coupling disc | 2 | TPU (MJF), printed | 46 g |
| [TR-B-141](../../machine/bench/TR-B-141_hood_front_wall.pdf) | Hood front wall | 1 | polycarbonate, routed | 835 g |
| [TR-B-142](../../machine/bench/TR-B-142_hood_back_wall.pdf) | Hood back wall | 1 | polycarbonate, routed | 790 g |
| [TR-B-143](../../machine/bench/TR-B-143_hood_side_wall.pdf) | Hood side wall | 2 | polycarbonate, routed | 489 g |
| [TR-B-144](../../machine/bench/TR-B-144_hood_top.pdf) | Hood top | 1 | polycarbonate, routed | 735 g |
| [TR-B-145](../../machine/bench/TR-B-145_stop_button_plate.pdf) | Stop button plate | 1 | polycarbonate, routed | 46 g |
| [TR-B-146](../../machine/bench/TR-B-146_guard_switch_plate.pdf) | Guard switch plate | 1 | polycarbonate, routed | 41 g |
| [TR-B-151](../../print/bench/TR-B-151_hood_corner_block.stl) | Hood corner block | 8 | PA12 nylon (MJF), printed | 17 g |
| [TR-B-152](../../print/bench/TR-B-152_hood_foot.stl) | Hood foot | 2 | PA12 nylon (MJF), printed | 29 g |
| [TR-B-153](../../print/bench/TR-B-153_guard_key_arm.stl) | Guard key arm | 1 | PA12 nylon (MJF), printed | 30 g |

<!-- end: made parts -->

Bought parts: [`bill.json`](bill.json). For one drive station only, leave out what `where` lists under "front
station", "X4 as load" and "coupling". Tests 1, 2, 4 and 5 and the hold at 0 rpm still work.

## Files

| File | What it does |
| --- | --- |
| [`model.py`](model.py) | Every made part and every setup. Dimensions stand at the top. |
| [`check.py`](check.py) | Do screws meet threads, does anything overlap or touch while it turns, does the hood cover it, is it strong enough? |
| [`calc.py`](calc.py) | The calculations below |
| [`stiffness.py`](stiffness.py) | Stiffness of the drive plates with finite elements. Results in [`stiffness.json`](stiffness.json). |
| [`pictures.py`](pictures.py) | The pictures for this page and for the guide |
| [`build.py`](build.py) | Writes the files for the workshop, the bill and the tables |

```bash
python -m cad.bench.check               # half a minute
python -m cad.bench.build               # checks, then writes what has changed
python -m cad.bench.build --check       # only says what is out of date
python -m cad.bench.calc                # prints the tables below
xvfb-run -a python -m cad.bench.pictures step-04        # one picture; without a name all of them
python -m cad.bench.stiffness           # needs gmsh and CalculiX; only after a change to a drive plate
```

[`cad/README.md`](../README.md) says how to install the programs and how to change a part.

## Calculations

<!-- made by cad/bench/build.py: calculations -->

**Forces and strength at the drives' peak torque**

| What | Load case | Value | Limit | Factor | Needed | Note |
| --- | --- | --- | --- | --- | --- | --- |
| Load cell, rated load | X4, 36 N·m | 327 N | 490 N | 1.5 | 1 | for a true reading |
| Load cell, safe overload | X4, 36 N·m | 327 N | 736 N | 2.2 | 2 | for survival |
| Drive's output bearing, locked arm | X4, 36 N·m | 836 N | 1,300 N | 1.6 | 1.2 | maker's radial load; side force and tilting together |
| Pins in the drive's output | X4, 72 N·m less friction | 138 MPa | 336 MPa | 2.4 | 1 | pressure in the hub, taken as 6061 aluminium |
| Housing on its plate, friction alone | X4, 36 N·m | 36 N·m | 43.2 N·m | 1.2 | 1 | two pins share the load above it |
| Pins between housing and plate | X4, 72 N·m less friction | 66.7 MPa | 336 MPa | 5.0 | 1 | pressure in the housing, taken as aluminium |
| Load cell, rated load | X6, 60 N·m | 333 N | 490 N | 1.5 | 1 | for a true reading |
| Load cell, safe overload | X6, 60 N·m | 333 N | 736 N | 2.2 | 2 | for survival |
| Drive's output bearing, locked arm | X6, 60 N·m | 668 N | 2,000 N | 3.0 | 1.2 | maker's radial load; side force and tilting together |
| Flange on the output, friction | X6, 60 N·m | 60 N·m | 139 N·m | 2.3 | 2 | 12 × M4 |
| Housing on its plate, friction alone | X6, 60 N·m | 60 N·m | 109 N·m | 1.8 | 1 | two pins share the load above it |
| Pins between housing and plate | X6, 120 N·m less friction | 15.5 MPa | 336 MPa | 21.7 | 1 | pressure in the plate |
| Drive's output bearing, coupling | X4, axes 0.2 mm apart | 568 N | 1,300 N | 2.3 | 2 | side force of the rubber disc |
| Arm, disc or ring on the flange, friction | X6, 60 N·m | 60 N·m | 216 N·m | 3.6 | 2 | 6 × M6 |
| Lever arm, bending beside the hub | X6, 60 N·m | 5.28 MPa | 240 MPa | 45.5 | 2 |  |
| Arm screw in the upper rod end, bending | X6, 60 N·m | 50.4 MPa | 900 MPa | 17.9 | 2 | ground shoulder, class 12.9 |
| Rod end | X6, 60 N·m | 333 N | 8,200 N | 24.6 | 2 | lowest static load found for this size |
| Insulator, bending | X6, 60 N·m | 2.87 N·m | 45 N·m | 15.7 | 2 | plate and post hold both ends; full height would be twice this |
| Lower rod end on the rail, friction | X6, 60 N·m | 333 N | 1,875 N | 5.6 | 2 | one M8 screw in the slot |
| Slot nut under a post | X6, 60 N·m | 298 N | 4,000 N | 13.4 | 2 | two brackets on each post |
| Housing on its nylon plate, screws and pins | X4, 15 N·m | 15 N·m | 26.3 N·m | 1.8 | 1.5 | warm and crept: screws and pins together |
| Housing on its nylon plate, screws and pins | X6, 20 N·m | 20 N·m | 37.2 N·m | 1.9 | 1.5 | warm and crept: screws and pins together |
| Back rail, bending | X6, 60 N·m | 4.62 MPa | 160 MPa | 34.6 | 2 | section 80 × 40 lying flat, soft profile alloy |

**Error of the torque reading** (N·m)

| Source | X4 at 8.5 N·m | X4 at 36 N·m | X6 at 12 N·m | X6 at 60 N·m |
| --- | --- | --- | --- | --- |
| load cell, 0.05 % of its range | 0.027 | 0.027 | 0.044 | 0.044 |
| its zero, 10 K warmer than when it was zeroed | 0.027 | 0.027 | 0.044 | 0.044 |
| calibration with known weights, 0.2 % | 0.017 | 0.072 | 0.024 | 0.120 |
| lever length, 0.07 mm | 0.005 | 0.023 | 0.005 | 0.023 |
| load line 2° out of square | 0.005 | 0.022 | 0.007 | 0.037 |
| weight of the arm, corrected to 5 % | 0.025 | 0.025 | 0.032 | 0.032 |
| friction in the upper rod end | 0.061 | 0.260 | 0.053 | 0.265 |
| all together, one reading | 0.079 | 0.275 | 0.092 | 0.302 |
| all together, mean of loading and unloading | 0.051 | 0.112 | 0.076 | 0.160 |

One reading is good to 0.9 % (X4, 8.5 N·m), 0.8 % (X4, 36 N·m), 0.8 % (X6, 12 N·m), 0.5 % (X6, 60 N·m). The mean of loading and unloading is good to 0.6 %, 0.3 %, 0.6 %, 0.3 %.

**Known inertia and what the test makes of it**

| Turning part | Inertia (kg·m²) |
| --- | --- |
| flange X4 | 0.000236 |
| disc with screws | 0.062466 |
| arm with screws | 0.003248 |
| flange X6 | 0.000239 |
| bare disc, 5.514 kg, by m (D² + d²) / 8 | 0.0622 ± 0.4 % |

| Rotor | Inertia at the output (kg·m²) | rad/s² without disc | with disc | ms to 60 rpm | Errors of the accelerations count | Error of the result |
| --- | --- | --- | --- | --- | --- | --- |
| X4, a tenth of the maker's figure | 0.0106 | 276 | 41 | 23 and 154 | × 1.2 | 1.7 % |
| X4, maker's figure | 0.1063 | 28 | 18 | 223 and 354 | × 2.7 | 3.8 % |
| X6, maker's figure | 0.0254 | 117 | 34 | 54 and 184 | × 1.4 | 2.0 % |

Both runs with 3 N·m, each acceleration known to 1 %. The maker's figure for the X4 can be read in two ways, as it stands or as a tenth of it. This test decides.

**Tipping**

The bench weighs about 13 kg with one X6 and the hood. Only a drive that speeds up the disc pushes against the table. The weight holds 36 N·m, so 18 N·m may be used without clamps at a factor of 2. For 60 N·m each side member needs a clamp that holds 155 N or more, factor 2 included.

**Energy in the disc**

| Drive and speed | Energy (J) |
| --- | --- |
| X4, a tenth of the maker's figure at 83 rpm | 2.8 |
| X4, a tenth of the maker's figure at 111 rpm | 5.0 |
| X4, maker's figure at 83 rpm | 6.4 |
| X4, maker's figure at 111 rpm | 11.4 |
| X6, maker's figure at 153 rpm | 11.3 |
| X6, maker's figure at 176 rpm | 15.0 |

**Heat**

| Path away from the drive | W/K |
| --- | --- |
| aluminium plate X4 | 0.46 |
| nylon plate X4 | 0.04 |
| aluminium plate X6 | 0.44 |
| nylon plate X6 | 0.06 |
| four insulators | 0.03 |

Assumed: every square metre of plate gives 9 W to the air for each degree that it is warmer. Copper loss when warm: X4 at 8.5 N·m 17 W, X6 at 12 N·m 26 W. Two X4 together warm the air under the hood by about 14 K, vents not counted.

**Coupling**

The three nylon screws break between 21 and 33 N·m. At 8.5 N·m they carry 40 % of the lower value. The rubber disc sees 3.5 MPa at the upper value. It pushes both drives sideways with about 83 N for every 0.1 mm between their axes.

**Stiffness of the drive plates** (kN·m/rad), solved with finite elements

| Plate | Turning about the drive axis | Tilting across it |
| --- | --- | --- |
| X4, aluminium | 775 | 20.6 |
| X4, nylon | 19 | 0.5 |
| X6, aluminium | 1,958 | 36.6 |
| X6, nylon | 47 | 0.9 |

**Stiffness of the locked arm, and how it delays the reading**

| Part of the load path (kN·m/rad) | X4, 110 mm lever | X4, 180 mm lever | X6, 180 mm lever |
| --- | --- | --- | --- |
| mount: insulators, posts, rail | 231 | 188 | 188 |
| load cell | 17 | 45 | 45 |
| lever arm | 541 | 200 | 200 |
| all together | 15 | 31 | 31 |

| Rotor on the locked arm | Lever | Swings at (Hz) | 10 % of a step reaches the cell after (ms) |
| --- | --- | --- | --- |
| X4, a tenth of the maker's figure | 110 mm | 166 | 0.43 |
| X4, a tenth of the maker's figure | 180 mm | 236 | 0.30 |
| X4, maker's figure | 110 mm | 60 | 1.21 |
| X4, maker's figure | 180 mm | 84 | 0.85 |
| X6, maker's figure | 180 mm | 165 | 0.44 |

<!-- end: calculations -->

## Limits

- **Turning tests of the X6 stop at the X4's limit.** The X4 that brakes takes 8.5 N·m for good and 10.5 N·m for 9 to
  12 minutes. What the X6 can hold at 10 to 30 rpm above that stays unknown with this kit.
- **The nylon plates** carry 15 N·m (X4) and 20 N·m (X6), not the peak torque.
- **The delay test** cannot resolve less than about half a millisecond, because the arm and the load cell give way.
- **Setup D** needs the two axes within 0.2 mm of each other. Every 0.1 mm more puts about 83 N on the bearings of
  both drives.
- **Without clamps** a drive may speed up the disc with 18 N·m at most.
- **Shocks** are not covered: no drop tests, no hammering, no running into a hard stop.
- **The bench is not a machine for sale.** Nobody has checked it against a machinery standard.

## Open points

Check these on the real parts, before or while you build.

1. **The delivered drives.** All plates and flanges follow the maker's 3D models of the X4-P36-36-E-L and the
   X6-P20-60-E. The maker's shop in the US may send the X6-P20-50-E-L in place of the second one. Read the label and
   measure the hole circles before you order `TR-B-102`, `TR-B-104` and `TR-B-112`.
2. **Bearings of the drives.** The maker gives a radial load, 1.3 kN for the X4 and 2 kN for the X6, but no limit for
   tilting. The factors of 1.6 and 3.0 at the peak torque rest on the size of the roller circle: 35.5 mm for the X4,
   read from the bearing's type name, and 55 mm for the X6, estimated.
3. **Load cell.** Size, output (2 mV/V) and safe overload (150 %) are those of two common types, read in search
   results. Makers let such a cell bend by 0.08 to 0.6 mm at its rated load. 0.35 mm is assumed, and it decides the
   delay of the locked arm. A cell of 63.5 mm height is too short for this load line.
4. **Shear screws.** Nylon varies with moisture and temperature. Break three screws on purpose with two X4 and slowly
   rising torque before you couple an X6.
5. **Rubber disc.** Its side force rests on the stiffness of one maker's material, 85 MPa.
6. **Guard switch and emergency stop.** Their outside sizes come from search results, the size of the key is
   estimated. Their plates have slots or are drilled by hand for that reason.
7. **Insulators.** Height (24 to 27 mm by brand) and strength (45 N·m bending) are values of single makers. Buy all
   from one batch.
8. **Ring lugs of the sensors.** The M3 thread in the plate needs a lug with a 3.2 mm hole.
9. **Openings of the hood.** They were set by judgment. The safety distances of ISO 13857 could not be looked up.
10. **Slot joints** are taken as rigid. The real frame is softer, so the locked arm swings more slowly than
    calculated.

## What fits other rigs

The drive plates have twelve holes for M6 along their edge. The four holes at ±20 mm fit two T-slots 40 mm apart, as
on the robot's hip interface. The bought parts in [`cad/common/frame.py`](../common/frame.py) (profiles, slot nuts,
brackets, insulators, load cell, rod ends) and the helpers for pictures and engraved numbers are free for every other
model.

## Sources

- Drives: the maker's 3D models, data sheets and motor tables, read with
  [`cad/common/fetch_maker_files.py`](../common/fetch_maker_files.py). X4: data sheet of 8 August 2026. X6: motor
  table of 3 September 2026. Both give the moment of inertia without saying on which side of the gear.
- Load cells: Zemic H3 and DYLY-103, two common S-beam types of 50 kg (sizes, output, overload).
- Rubber: BASF Ultrasint TPU01, data sheet V3.0 (Shore A 88 to 90, tensile modulus 85 MPa).
- Insulators of type SM-25: strengths from VIOX, Tobins and Glastic. Rod ends of size SA8: lowest static load found,
  8.2 kN.
- Guard switch Omron D4NS with key D4DS-K1: body about 96 × 31 × 30 mm. Emergency stop Schneider XALK178F: housing 53
  × 68 × 68 mm.

The last four were read in search results, not on the makers' own pages. Check them against the data sheet of what you
buy.
