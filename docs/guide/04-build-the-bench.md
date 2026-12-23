# 4. Build the bench

**Status, December 2026: designed and checked on the computer. Not approved for purchase, not bought, not built.**
This is the full bench, for three X4 and one X6. The project starts with a smaller rig for one X4 and one X6, because
the full bench costs more than twice as much. Build this one if you want its more exact numbers, or tests with two
drives face to face.

**What you will have at the end:** a frame on a table, one X4 on its plate, a clear hood over it, and the emergency
stop and the guard switch in their places. Nothing is wired yet, so nothing can move by itself. Later tests add a
steel disc, a lever arm with a load cell, or a second drive. Steps 9 to 12 show how.

![The finished bench with one drive under the clear hood](images/bench/setup-a.png)

**Cost:** about $7,500 with drives and electronics (estimated, no quotes yet).

**Why it looks like this**, what it can take and how exact it is: [`cad/bench/README.md`](../../cad/bench/README.md).

| Step | What you do | Time (estimated) |
| --- | --- | --- |
| [1](#step-1-the-base) | Base from two side members and two rails | 40 min |
| [2](#step-2-the-back-posts) | Back posts | 20 min |
| [3](#step-3-the-insulators) | Four insulators | 20 min |
| [4](#step-4-the-drive-on-its-plate) | The drive on its plate | 20 min |
| [5](#step-5-the-output-flange) | The output flange | 20 min |
| [6](#step-6-the-drive-on-the-posts) | The drive on the posts, temperature sensors | 20 min |
| [7](#step-7-the-hood) | The hood | 60 min |
| [8](#step-8-emergency-stop-guard-switch-earth-screw) | Emergency stop, guard switch, earth screw | 60 min |
| [Check](#check-before-you-go-on) | Ten checks | 20 min |
| [9](#step-9-the-steel-disc-setup-b) to [12](#step-12-the-load-drive-setup-d) | Only when a test asks for it | 15 to 60 min each |

## Safety

- **Do not connect a drive to power in this chapter.** From chapter 5 on, a drive gets power only with the hood
  closed.
- **The drives crush fingers.** At the lever arm an X4 or an X6 presses with up to 330 N, the weight of 33 kg.
- **The steel disc weighs 5.5 kg.** Wear sturdy shoes, and keep your fingers out from under it.
- **Cut profiles and plates have sharp edges.** File them blunt before you handle them. Wear safety glasses when you
  file or drill.
- **Work with the sizes given here.** If two holes do not line up, stop and compare the part with its drawing in
  [`machine/bench/`](../../machine/bench/). Do not pull it straight with the screws.

## Tools

| Tool | Size | Needed for |
| --- | --- | --- |
| Hex keys | 2.5, 3, 4, 5, 6 mm. The 2.5 and 3 mm keys need a leg of 40 mm or more. | all screws |
| Torque wrench or torque screwdriver | 0.5 to 6 N·m | screws in the drives, plastic, insulators |
| Torque wrench | 6 to 25 N·m | M6 and M8 |
| Open-ended spanners | 7, 10, 13 mm | locknuts M4 and M6, thin nut M8 |
| Steel ruler with a straight edge | 300 mm | lining up |
| Try square | 100 mm or more | posts |
| Tape measure | 1 m, thin steel | frame, edge of the disc |
| Calipers | 150 mm | insulators, disc |
| Scale | reads 10 g, for 6 kg or more | the disc |
| Multimeter | with a continuity beeper | switches, earth |
| Drill | 3.0 and 4.5 mm | box of the emergency stop, nylon plates |
| Flat file, paint pen, masking tape, soft cloth | | |

You need a sturdy table with 650 × 650 mm of free space at its edge. Its top may be up to 70 mm thick, so that the
clamps fit.

## How tight

<!-- made by cad/bench/build.py: tightening -->

| Screw | Where | Hex key | Tighten to |
| --- | --- | --- | --- |
| M3 | drive to its aluminium plate, flange to the X4 | 2.5 mm | 1.2 N·m |
| M3 | drive to a nylon plate | 2.5 mm | 0.5 N·m |
| M3, nylon | shear screws of the coupling | 2.5 mm | by hand, until the head just touches |
| M4 | flange to the X6 | 3 mm | 2.8 N·m |
| M4 | hood, stop button, guard switch: plastic | 3 mm | until the washer stops turning, then a quarter turn |
| M6 | arm, disc and coupling pins on a flange, earth screw | 5 mm | 9 N·m |
| M6 | aluminium drive plate to the insulators | 5 mm | 6 N·m |
| M6 | nylon drive plate to the insulators | 5 mm | 2.5 N·m |
| M6 | polycarbonate plate to a slot nut | 5 mm | 2 N·m |
| Shoulder screw, thread M6 | arm to the upper rod end | 4 mm | 9 N·m |
| M8 | corner brackets, lower rod end | 6 mm | 20 N·m |

<!-- end: tightening -->

Tighten screws that belong together crosswise, first to half the value, then to the full one.

**Drop-in slot nuts.** Lay the nut into the slot with its long side along the slot, press it in and tilt it until it
sits behind the lips. A spring or ball holds it there. Turn each screw in by hand for three turns before you use a
key. The nut is in right if it does not turn with the screw. Nuts that slide in from the end of the profile work too,
but they must go in before the frame is closed: count them first.

## Step 1. The base

![The base: two side members, two rails, six brackets](images/bench/step-01.png)

<!-- made by cad/bench/build.py: parts for step 1 -->

| Quantity | Part | What it is |
| --- | --- | --- |
| 2 | `PROFILE-S8-40x40x600` | T-slot aluminium profile 40 × 40 mm, slot 8, light type, cut square to 600 ±0.5 mm |
| 2 | `PROFILE-S8-80x40x480` | T-slot aluminium profile 80 × 40 mm, slot 8, light type, cut square to 480 ±0.5 mm |
| 6 | `BRACKET-S8-40` | Corner bracket 40 × 40 × 40 mm, die-cast, for 40 mm profile with slot 8 and M8 screws |
| 12 | `SLOTNUT-S8-M8` | Slot nut M8 for slot 8, steel, the kind that goes in from the front (drop-in) |
| 12 | `ISO4762-M8x16-8.8` | Socket head screw M8 × 16, class 8.8 |
| 2 | `CLAMP-F-120` | F-clamp or G-clamp that opens 120 mm or more and presses with 1 kN or more |
| 1 | `MAT-ANTISLIP-3` | Rubber anti-slip mat, 3 mm, two strips 40 × 600 mm |

<!-- end: parts for step 1 -->

1. Stand the two rails next to each other on the table and feel across their upper ends. They must be equally long to
   0.5 mm. If not, file the longer one. File all sharp edges blunt.
2. Lay the two side members parallel on the table and the rails between them. The rails lie flat, with the 80 mm side
   down.
3. Measure from the back ends of the side members to the back rail: 70 mm on both sides. Between the two rails: 58 mm
   on both sides.
4. Put the six brackets in the corners: two at each end of the back rail, one in front of it and one behind it, and
   one at each end of the front rail, in front of it. Each bracket takes two M8 × 16 and two slot nuts M8. Tighten
   them by hand only.
5. Measure both diagonals of the frame, from outer corner to outer corner. Each is 821 mm. Push the frame until both
   are equal to 1 mm.
6. Tighten the screws to 20 N·m. Measure the diagonals and the 58 mm again.
7. Lay the anti-slip mat in two strips on the table and put the side members on them. The front ends of the side
   members are level with the edge of the table, or up to 30 mm behind it. Set one clamp on each side member, close to
   its front end.

**Right when** the frame lies flat: press on one corner, and the opposite one stays down. **If it rocks,** loosen the
four brackets of the back rail, press all four ends down onto the table and tighten again.

## Step 2. The back posts

![Two posts on the rear half of the back rail](images/bench/step-02.png)

<!-- made by cad/bench/build.py: parts for step 2 -->

| Quantity | Part | What it is |
| --- | --- | --- |
| 2 | `PROFILE-S8-40x40x200` | T-slot aluminium profile 40 × 40 mm, slot 8, light type, cut square to 200 ±0.5 mm |
| 4 | `BRACKET-S8-40` | Corner bracket 40 × 40 × 40 mm, die-cast, for 40 mm profile with slot 8 and M8 screws |
| 8 | `SLOTNUT-S8-M8` | Slot nut M8 for slot 8, steel, the kind that goes in from the front (drop-in) |
| 8 | `ISO4762-M8x16-8.8` | Socket head screw M8 × 16, class 8.8 |

<!-- end: parts for step 2 -->

1. Stand both posts on the rear half of the back rail. Their front faces lie on the middle line of the rail.
2. Set 90 mm between the posts, and 155 mm from each post to the end of the rail.
3. Put a bracket on both sides of each post, with M8 × 16 and slot nuts M8. The brackets sit in the rear slot of the
   rail.
4. Press the post down onto the rail and tighten to 20 N·m.
5. Hold the try square against each post, from the front and from the side.
6. Hold the steel ruler across the front faces of both posts, once at the top and once at the bottom.

**Right when** each post is upright to 0.5 mm at its top, and no gap under the ruler is wider than 0.2 mm (two sheets
of paper). **If not,** loosen the brackets of the post that is off, set it again and tighten.

## Step 3. The insulators

The robot's leg cools its drives only through a thin plate. The insulators keep the bench frame from cooling them
better than the leg will. Without them the bench would make the drives look too strong.

![The insulators on the posts](images/bench/step-03.png)

![One insulator pulled apart: post, slot nut, set screw, insulator, plate, two washers, screw](images/bench/step-03b.png)

<!-- made by cad/bench/build.py: parts for step 3 -->

| Quantity | Part | What it is |
| --- | --- | --- |
| 4 | `INSULATOR-25-M6` | Busbar insulator 25 mm high, M6 inserts at both ends (sold as SM-25), glass-filled polyester |
| 4 | `SLOTNUT-S8-M6` | Slot nut M6 for slot 8, steel, the kind that goes in from the front (drop-in) |
| 4 | `ISO4026-M6x16-45H` | Set screw M6 × 16, flat point, 45H |

<!-- end: parts for step 3 -->

1. Put two slot nuts M6 into the front slot of each post.
2. Turn an M6 × 16 set screw into each nut until **7 mm** stick out of the post. Measure with the calipers.
3. Turn an insulator onto each set screw until it sits on the post.
4. Slide them into place. The middle of the upper ones is 15 mm below the top of the post. The middle of the lower
   ones is 55 mm above the rail.
5. Take the bare drive plate `TR-B-101` of step 4 as a gauge. Screw it to the insulators by hand, with the four M6 ×
   16 and eight washers of step 6, and slide it until its upper edge is level with the tops of the posts. Mark the
   place of each insulator on the post with a pencil.
6. Take the plate off and tighten each insulator on its mark, by hand, as far as you can. If your insulators have
   flats for a spanner, give them 6 N·m, not more.

**Right when** all four screws of the plate go in by hand again, and the plate touches all four insulators before you
tighten a screw. **If one gap is wider than 0.3 mm,** look for dirt under the insulator, then swap it with another
one. Insulators from different batches differ in height.

## Step 4. The drive on its plate

Write down the type and the serial number of the drive first. Later you cannot see the label. Never hammer on a drive
or on something that is screwed to it.

![The X4, two dowel pins, the drive plate, six washers and six screws](images/bench/step-04.png)

<!-- made by cad/bench/build.py: parts for step 4 -->

| Quantity | Part | What it is |
| --- | --- | --- |
| 1 | `TR-B-101` | Drive plate X4 |
| 1 | `RMD-X4-P36-36-E-L` | Drive MyActuator RMD-X4-P36-36-E-L |
| 6 | `ISO7089-M3-200HV` | Washer M3, 200 HV |
| 6 | `ISO4762-M3x10-12.9` | Socket head screw M3 × 10, class 12.9 |
| 2 | `ISO8734-3x10` | Dowel pin 3 m6 × 10, hardened |

<!-- end: parts for step 4 -->

1. Look at the plate. The six screw holes are sunk on one side only: that is the front. The flat side carries the
   drive.
2. Push the two dowel pins into the two small holes from the front. **Stop when 1 mm still stands out at the front**,
   so that 3 mm stick out on the flat side. If they are tight, tap them in on a piece of wood, without the drive. The
   holes in the drive are only 4 mm deep: a pin pushed in too far keeps the drive off the plate.
3. Put the drive onto the pins from the flat side. One of its two plugs points up and one down. The plug with two
   large and two small contacts carries power and CAN, the drives' data line. It is easier to reach when it points up,
   but both ways work.
4. Put a washer M3 under each of the six M3 × 10 screws. Tighten them crosswise to 0.6 N·m, then to **1.2 N·m**.
5. Draw a line with the paint pen across each screw and its washer. A broken line will show you a screw that came
   loose. Do not use threadlocker here: you will take these screws out again to change the plate.

**Right when** you see no light between drive and plate, and the output turns by hand with a small, even resistance
(about 0.2 N·m for an X4). **If you see light,** a pin stands out too far. **If a pin does not go into the drive,** do
not force it. Check that the two small holes of the plate lie over the two pin holes of the drive, then measure pin
and hole.

## Step 5. The output flange

![The flange, three dowel pins and six screws in front of the drive](images/bench/step-05.png)

<!-- made by cad/bench/build.py: parts for step 5 -->

| Quantity | Part | What it is |
| --- | --- | --- |
| 1 | `TR-B-111` | Output flange X4 |
| 6 | `ISO4762-M3x10-12.9` | Socket head screw M3 × 10, class 12.9 |
| 3 | `ISO8734-3x10` | Dowel pin 3 m6 × 10, hardened |
| 1 | `THREADLOCK-MEDIUM` | Threadlocker, medium strength (undone with hand tools), smallest bottle |

<!-- end: parts for step 5 -->

1. Wipe the drive's output and the narrow end of the flange clean.
2. Put the three dowel pins into the output. 7 mm stick out.
3. Put the flange onto the pins. Its six deep holes now lie over the six threads of the drive.
4. Put a small drop of threadlocker on the tip of each M3 × 10. Turn them in with the long leg of the hex key.
5. Hold the flange: turn two M6 × 25 screws a few turns into opposite threads of its front, and lay a bar between
   them. Tighten the six screws crosswise to 0.6 N·m, then to **1.2 N·m**.

**Right when** no gap is left between flange and output. Hold a pencil tip still, just beside the short pin in the
middle of the flange, and turn the flange once: the gap stays the same to about 0.1 mm. **If it wobbles,** take the
flange off and look for dirt or a burr.

## Step 6. The drive on the posts

![The plate on the four insulators](images/bench/step-06.png)

![Where the temperature sensors go, seen from behind](images/bench/step-06b.png)

<!-- made by cad/bench/build.py: parts for step 6 -->

| Quantity | Part | What it is |
| --- | --- | --- |
| 8 | `ISO7089-M6-200HV` | Washer M6, 200 HV |
| 4 | `ISO4762-M6x16-8.8` | Socket head screw M6 × 16, class 8.8 |
| 1 | `ISO4762-M3x6-12.9` | Socket head screw M3 × 6, class 12.9 |
| 1 | `TAPE-POLYIMIDE-12` | Polyimide tape, 12 mm wide or more, heat-proof |

<!-- end: parts for step 6 -->

1. Hold the plate against the insulators, drive to the back. Put two washers M6 on each M6 × 16 and turn all four in
   by hand. The second washer keeps the screw from reaching the bottom of the insulator.
2. Lay the steel ruler across the tops of both posts. The upper edge of the plate is level with them.
3. Tighten the four screws to **6 N·m**.
4. The temperature sensors `NTC-10K-LUG` and the cable ties in `SLEEVE-SET` come with the electrics. Fix two sensors
   now, while you can reach the drive from behind:
   - Sensor 1 goes on the round side of the drive, 10 mm behind the plate. Stick a piece of polyimide tape on the
     drive, lay the sensor flat on it, tape it down and pull a cable tie around drive and sensor.
   - Sensor 2 goes on the plate. Screw it into the small thread under the drive with the M3 × 6, from behind. If the
     screw does not fit through the lug, tape the sensor to the plate next to the thread.
5. Mark both cables at their free ends with 1 and 2. Tie them to the left post with some slack.

**Right when** the plate does not move when you push it, and the flange turns freely. **If the plate stands proud of a
post,** loosen the four screws, set the plate and tighten again.

## Step 7. The hood

The hood is polycarbonate. Acrylic would shatter. **Keep threadlocker, brake cleaner and solvents away from it:** they
crack it. Clean it with water and a drop of dish soap.

![The hood pulled apart](images/bench/step-07.png)

<!-- made by cad/bench/build.py: parts for step 7 -->

| Quantity | Part | What it is |
| --- | --- | --- |
| 1 | `TR-B-141` | Hood front wall |
| 1 | `TR-B-142` | Hood back wall |
| 2 | `TR-B-143` | Hood side wall |
| 1 | `TR-B-144` | Hood top |
| 8 | `TR-B-151` | Hood corner block |
| 2 | `TR-B-152` | Hood foot |
| 28 | `ISO7089-M4-200HV` | Washer M4, 200 HV |
| 24 | `ISO4762-M4x16-8.8` | Socket head screw M4 × 16, class 8.8 |
| 24 | `DIN985-M4-8` | Locknut M4, class 8 |
| 2 | `SLOTNUT-S8-M6` | Slot nut M6 for slot 8, steel, the kind that goes in from the front (drop-in) |
| 2 | `ISO4026-M6x30-45H` | Set screw M6 × 30, flat point, 45H |
| 2 | `DIN466-M6` | Knurled nut M6, high kind (DIN 466) |
| 2 | `HANDLE-128-M4` | Furniture pull handle, screw holes 128 mm apart, M4 |
| 4 | `ISO4762-M4x10-8.8` | Socket head screw M4 × 10, class 8.8 |

<!-- end: parts for step 7 -->

1. Peel the film off all five plates.
2. Press a locknut M4 into each six-sided pocket of the printed parts. Four corner blocks get three nuts: they go to
   the top. Four get two: they go to the bottom, and the pocket of the wall that lies down there stays empty. Each
   hood foot gets two. If a nut is tight, pull it in with a screw and a washer from the other side.
3. Lay a side wall `TR-B-143` on a soft cloth. Both side walls are alike: seen from outside, the two holes near the
   lower edge that are 48 mm apart must be on the left half. Screw a hood foot `TR-B-152` to its outside there, with
   M4 × 16 and washers from inside. Screw a handle to its outside near the upper edge, with M4 × 10 and washers from
   inside.
4. Screw four corner blocks to the inside of the wall, the ones with three nuts at the top: washer and M4 × 16 from
   outside. Let the corner of the wall stick out over the edge of the table, so that you reach the screw. **From here
   on leave all screws loose** until the hood stands. Do the same with the other side wall.
5. Stand both side walls up. Add the front wall `TR-B-141` (no notches) and the back wall `TR-B-142`, with the wide
   notch at the top. Then add the top `TR-B-144`.
6. Push all corners closed. Tighten the screws until the washers stop turning, then a quarter turn more.
7. Set the hood on the frame. The front and back wall go down between the side members. The side walls stand on the
   side members. The back wall is 22 mm in front of the back ends of the side members. Mark the hole of each hood foot
   on the side member below it, with a pencil.
8. Lift the hood off. Put a slot nut M6 into the upper slot of each side member, at the mark. Turn an M6 × 30 set
   screw through it until it stands on the floor of the slot and jams the nut. About 18 mm stick out.
9. Put the hood back on, over the two set screws, and turn a knurled nut onto each of them by hand.

**Right when** the hood does not rock, and without the knurled nuts it lifts straight up by its handles without
catching. **If it catches or does not go over a set screw,** loosen that screw from above with the 3 mm key while the
hood stands on it, let the foot pull it into place and tighten it again.

## Step 8. Emergency stop, guard switch, earth screw

These parts come with the electrics: the emergency stop `XALK178F`, the guard switch `D4NS-1BF` with its key
`D4DS-K1`, and one ring lug `LUG-M6`. You fix them now. [Chapter 5](05-wire-the-bench.md) connects them.

![Where emergency stop, guard switch and earth screw sit](images/bench/step-08.png)

<!-- made by cad/bench/build.py: parts for step 8 -->

| Quantity | Part | What it is |
| --- | --- | --- |
| 1 | `TR-B-145` | Stop button plate |
| 1 | `TR-B-146` | Guard switch plate |
| 1 | `TR-B-153` | Guard key arm |
| 5 | `ISO7089-M6-200HV` | Washer M6, 200 HV |
| 5 | `ISO4762-M6x16-8.8` | Socket head screw M6 × 16, class 8.8 |
| 5 | `SLOTNUT-S8-M6` | Slot nut M6 for slot 8, steel, the kind that goes in from the front (drop-in) |
| 2 | `DIN6797-A-M6` | Toothed lock washer M6, outside teeth (DIN 6797 A) |
| 22 | `ISO7089-M4-200HV` | Washer M4, 200 HV |
| 8 | `ISO4762-M4x16-8.8` | Socket head screw M4 × 16, class 8.8 |
| 10 | `DIN985-M4-8` | Locknut M4, class 8 |
| 2 | `ISO4762-M4x45-8.8` | Socket head screw M4 × 45, class 8.8 |

<!-- end: parts for step 8 -->

**Emergency stop**

1. Open the box of the emergency stop. Hold its base on the middle of the plate `TR-B-145`, mark its fixing holes and
   drill them with 4.5 mm.
2. Screw the base down with M4 × 16, a washer on both sides, and locknuts. Use as many screws as the base has holes.
3. Screw the plate onto the right side member, in front of the hood: M6 × 16, washer, slot nut M6, **2 N·m**. The
   middle of the plate is 180 mm from the front end of the side member.

**Right when** you can hit the button with your flat hand from where you stand, without reaching over the hood. If you
are left-handed or stand on the other side, mount it on the left side member instead.

**Guard switch**

![The guard switch, its key and the stud of the hood, close up](images/bench/step-08b.png)

4. Screw the plate `TR-B-146` upright to the outside of the left side member, slots up: two M6 × 16 with washers and
   slot nuts M6, **2 N·m**. The middle of the plate is 250 mm from the back end of the side member.
5. Screw the key arm `TR-B-153` to the outside of the hood's left wall: two M4 × 16 with washers from inside the hood,
   washers and locknuts inside the arm.
6. Screw the key to the arm: M4 × 16 through the key, two washers between key and arm, washer and locknut inside the
   arm. Leave it loose.
7. Put the guard switch on its plate with the slit up and the cable entry down: two M4 × 45 through the switch and the
   slots of the plate, washer and locknut on the back. Leave them loose.
8. Put the hood on and close the knurled nuts. Slide the switch up or down and the key sideways until the key stands
   in the middle of the slit and goes in as deep as the leaflet of the switch says. Tighten switch and key.
9. Lift the hood off and set it down three times. The key must find the slit each time without touching its edges.
10. Open the cover of the switch and hold the multimeter on both pairs of contacts, 11 and 12, then 21 and 22. Both
    are closed with the hood on. Both are open as soon as the hood is lifted by two fingers' width (30 mm).

**If a contact stays closed when the hood is lifted, or the key scrapes,** set the switch again. Do not go on until
both contacts open every time. This switch is what keeps the drives dead while your hands are inside.

**Earth screw**

11. Put a slot nut M6 into the outer slot of the left side member, 60 mm from its back end. Turn in an M6 × 16 with,
    from the head down: washer, toothed washer, ring lug, toothed washer. **9 N·m.** Without the lug the screw would
    reach the floor of the slot and hold nothing. The lug has no wire yet: chapter 5 takes it off once more and crimps
    the wire on.
12. Measure from this screw to the bare cut end of each profile: less than 1 Ω, after you take off what the meter
    shows with its tips together. **If it is more,** loosen the bracket at that joint, scratch the anodized skin of
    the profile with the tip of a file where the nut and the bracket press, and tighten again.

## Check before you go on

Everything is still without power.

| Check | Pass | If not |
| --- | --- | --- |
| Push the top of a post to all sides, as hard as you would push a stuck door | Nothing moves, nothing rocks | Clamps, brackets of the posts |
| Turn the flange by hand, one full turn | Same small resistance all the way, nothing touches | Step 6 |
| Paint lines on the six screws of the drive | Unbroken | Tighten to 1.2 N·m, draw new lines |
| Knurled nuts off, hood off, hood on | Straight up, straight down, no catching | Step 7 |
| Look around the closed hood | The side walls stand on the side members. Apart from the two notches in the back wall, no gap is wider than 6 mm. | Step 7 |
| Guard switch, contacts 11 and 12, 21 and 22 | Closed with the hood on, open with the hood lifted by 30 mm | Step 8 |
| Emergency stop, both pairs of contacts | Closed. Pressed: open, and they stay open until you turn the button back | Replace it |
| Earth screw to each side member, rail and post | Less than 1 Ω | Step 8, point 12 |
| From a screw of the drive to the bare end of a post | More than 1 MΩ | Something bridges an insulator: a screw, a cable tie, a tool |
| Under the hood | No tool, no loose screw, no cable near the flange | Clear it |

Next: [chapter 5, wire the bench](05-wire-the-bench.md).

## Change the setup for a test

[Chapter 9](09-test-the-motors.md) says which setup a test needs. This is setup A, the free output. Before you take
the hood off, always: press the emergency stop, switch the supply off, wait until the lamp BUS LIVE on the electronics
box is dark, and read less than 5 V on the bus as chapter 5 says.

After each change, turn the output by hand and look for anything that touches. Then close the hood.

### Step 9. The steel disc (setup B)

The disc is the known inertia. The test compares how fast the drive speeds up with it and without it. Its weight and
size are the reference, so measure them.

![The steel disc on the flange](images/bench/step-09.png)

<!-- made by cad/bench/build.py: parts for step 9 -->

| Quantity | Part | What it is |
| --- | --- | --- |
| 1 | `TR-B-122` | Inertia disc |
| 6 | `ISO7089-M6-200HV` | Washer M6, 200 HV |
| 6 | `ISO4762-M6x25-8.8` | Socket head screw M6 × 25, class 8.8 |

<!-- end: parts for step 9 -->

1. Weigh the disc to 10 g. Measure its diameter D to 0.2 mm in two directions. No calipers that large? Lay the steel
   tape around the edge and divide the length by 3.1416. Measure the hole d in the middle.
2. Write down mass m, D and d. The disc's moment of inertia is m × (D² + d²) / 8, in kg and m. The drawing gives 5.51
   kg, 0.300 m and 0.0163 m, which makes 0.0622 kg·m². Yours may differ by some percent, because rolled plate is not
   exactly 10 mm thick. That does no harm: your own numbers count.
3. Hold the disc with both hands and put it on the short pin of the flange. A second person turns in the first screw.
4. Tighten six M6 × 25 with washers crosswise to **9 N·m**.

**Right when** the disc turns freely between the two rails and its rim runs true to 1 mm. It ends about 10 mm above
the table: keep that gap clear. **If the rim wobbles,** look for dirt or a burr between disc and flange.

The disc can go on turning for a few seconds after the power is gone. Wait until it stands still before you lift the
hood.

### Step 10. The lever arm and the load cell (setup C)

**Never power a drive while the arm is fitted but not tied to the load cell.** The arm would swing and hit the table.

![The lever arm, tied to the rail through the load cell](images/bench/step-10.png)

![The load line pulled apart](images/bench/step-10b.png)

<!-- made by cad/bench/build.py: parts for step 10 -->

| Quantity | Part | What it is |
| --- | --- | --- |
| 1 | `TR-B-121` | Lever arm |
| 7 | `ISO7089-M6-200HV` | Washer M6, 200 HV |
| 6 | `ISO4762-M6x25-8.8` | Socket head screw M6 × 25, class 8.8 |
| 2 | `ROD-END-M8-MALE` | Rod end, male M8 right-hand thread, bore 8 mm, PTFE-lined and free of play (size SA8T/K) |
| 1 | `LOADCELL-S-50KG` | S-beam load cell, 50 kg, tension and compression, M8 × 1.25 threads, 72 to 83 mm high, 2 mV/V, error 0.05 % of full scale or better, safe overload 150 % |
| 2 | `ISO4035-M8-04` | Thin nut M8, used as a lock nut |
| 1 | `ISO7379-8x25-M6` | Shoulder screw, shoulder 8 × 25, thread M6 |
| 3 | `ISO7089-M8-200HV` | Washer M8, 200 HV |
| 1 | `DIN985-M6-8` | Locknut M6, class 8 |
| 1 | `ISO4762-M8x25-8.8` | Socket head screw M8 × 25, class 8.8 |
| 1 | `SLOTNUT-S8-M8` | Slot nut M8 for slot 8, steel, the kind that goes in from the front (drop-in) |

<!-- end: parts for step 10 -->

1. Lay the load cell on its side on the table, connect it and **read its zero now**, while nothing presses on it.
   Chapter 9 says how.
2. Turn a thin nut M8 onto each rod end, as far as it goes. Turn both rod ends equally deep into the load cell, until
   the middles of the two balls are 140 mm apart. At least 8 mm of thread must sit in the cell at each end. With a
   cell 76 mm high it is 10 mm. The end with the cable goes down.
3. Put the arm on the flange, pointing to the right. Tighten six M6 × 25 with washers crosswise to **9 N·m**.
4. Choose the hole in the arm: **110 mm** for an X4, **180 mm** for an X6. An X4 may also use the 180 mm hole for the
   delay test, because the bench is twice as stiff there.
5. Push the shoulder screw through from behind: ball of the upper rod end, washer M8, arm. Then washer M6 and locknut
   M6 in front. Tighten to **9 N·m**. Hold the arm while you work: without power an X4 lets it sink.
6. Put a slot nut M8 into the slot in the front side of the back rail, under the screw in the arm: 130 mm from the
   right end of the rail for the 110 mm hole, 60 mm for the 180 mm hole.
7. Screw the lower rod end to the rail: M8 × 25, washer M8, ball, washer M8, slot nut, **20 N·m**.
8. The screw in the arm must be 120 mm above the rail, to 1 mm, so that the arm lies level. If not, take the lower
   screw out and turn both rod ends by the same amount. One turn of one rod end moves the arm by 0.65° on the 110 mm
   hole.
9. Hold the load line against the try square. It is upright to 5 mm over its length.
10. Tighten both thin nuts against the load cell with the 13 mm spanner. Hold the cell at the block next to that nut.
    Do not twist one end of the cell against the other: that ruins it.

**Right when** you push and pull the end of the arm and feel no play and hear no click. **If it clicks,** a thin nut
is loose or a rod end has play. A rod end with play must be replaced, because it falsifies every reading near zero.

### Step 11. The front posts

You need the front posts and the load drive only for setup D, two drives face to face.

![The front posts](images/bench/step-11.png)

<!-- made by cad/bench/build.py: parts for step 11 -->

| Quantity | Part | What it is |
| --- | --- | --- |
| 2 | `PROFILE-S8-40x40x200` | T-slot aluminium profile 40 × 40 mm, slot 8, light type, cut square to 200 ±0.5 mm |
| 4 | `BRACKET-S8-40` | Corner bracket 40 × 40 × 40 mm, die-cast, for 40 mm profile with slot 8 and M8 screws |
| 8 | `SLOTNUT-S8-M8` | Slot nut M8 for slot 8, steel, the kind that goes in from the front (drop-in) |
| 8 | `ISO4762-M8x16-8.8` | Socket head screw M8 × 16, class 8.8 |
| 4 | `INSULATOR-25-M6` | Busbar insulator 25 mm high, M6 inserts at both ends (sold as SM-25), glass-filled polyester |
| 4 | `SLOTNUT-S8-M6` | Slot nut M6 for slot 8, steel, the kind that goes in from the front (drop-in) |
| 4 | `ISO4026-M6x16-45H` | Set screw M6 × 16, flat point, 45H |

<!-- end: parts for step 11 -->

1. Set up the two posts like the back ones in step 2, but on the **front half** of the front rail. 90 mm between them,
   155 mm to the ends of the rail.
2. Put the insulators on the side that faces the back posts, as in step 3. Use the plate as a gauge again.

**Right when** a ruler along the outer sides of a back and a front post shows no gap wider than 0.2 mm, left and
right.

### Step 12. The load drive (setup D)

The coupling between the drives is a rubber disc with six pins. Three nylon screws hold it. They break at 21 to 33 N·m
(calculated), so the stronger drive cannot wreck the weaker one.

![The coupling pulled apart](images/bench/step-12.png)

![Both drives coupled](images/bench/step-12b.png)

<!-- made by cad/bench/build.py: parts for step 12 -->

| Quantity | Part | What it is |
| --- | --- | --- |
| 1 | `TR-B-101` | Drive plate X4 |
| 1 | `TR-B-111` | Output flange X4 |
| 1 | `TR-B-131` | Shear ring |
| 1 | `TR-B-132` | Coupling disc |
| 1 | `RMD-X4-P36-36-E-L` | Drive MyActuator RMD-X4-P36-36-E-L |
| 6 | `ISO7089-M3-200HV` | Washer M3, 200 HV |
| 12 | `ISO4762-M3x10-12.9` | Socket head screw M3 × 10, class 12.9 |
| 5 | `ISO8734-3x10` | Dowel pin 3 m6 × 10, hardened |
| 8 | `ISO7089-M6-200HV` | Washer M6, 200 HV |
| 4 | `ISO4762-M6x16-8.8` | Socket head screw M6 × 16, class 8.8 |
| 6 | `SPACER-10x6.4x10` | Round spacer, 10 mm outside, 6.4 mm bore, 10 mm long, steel or aluminium |
| 6 | `ISO4762-M6x20-8.8` | Socket head screw M6 × 20, class 8.8 |
| 3 | `ISO4762-M3x12-PA66` | Socket head screw M3 × 12, nylon (PA66), not glass-filled |
| 1 | `ISO4762-M3x6-12.9` | Socket head screw M3 × 6, class 12.9 |

<!-- end: parts for step 12 -->

1. Take arm or disc off the first drive. Put the second X4 on its plate and give it its flange, as in steps 4 and 5.
2. Screw three M6 × 20 through a spacer each into the ring `TR-B-131`, from the side with the sunk holes, and three
   more into every second thread of the flange of the first drive: **9 N·m**. These are the six pins. Hold the ring in
   a vise between two pieces of wood.
3. Put the ring on the short pin of the second flange, sunk holes to the front. Turn in the three nylon screws M3 × 12
   by hand until their heads just touch.
4. Loosen the two brackets of the front rail and slide the rail 20 mm forward.
5. Screw the plate with the second drive to the front insulators: two washers M6 on each M6 × 16, **6 N·m**. Fix
   temperature sensor 3 in the small thread of this plate with the M3 × 6, from the side of the drive.
6. Put the rubber disc `TR-B-132` on the three pins of the first flange. Turn one of the flanges until its pins stand
   in front of the free holes, then slide the rail back until 58 mm are between the rails again, on both sides.
7. Line up the two drives. Lay the steel ruler across the rims of both flanges, where a flat side of the rubber disc
   leaves room for it: once on top, once on the side, after you turned the drives by hand until a flat is there. No
   gap is wider than 0.2 mm. To move a drive sideways, loosen the brackets of its posts. To lift it, lay paper or foil
   under the posts.
8. Tighten the brackets of the front rail to 20 N·m and check with the ruler once more.

**Right when** the rubber disc can be pushed to and fro by 7 to 8 mm in all, 1 to 2 mm of air are left at the ends of
the pins, and the pair turns by hand with an even resistance. **If it gets heavy once per turn,** the axes are not in
line: go back to point 7.

**After a break:** hood off, rail forward, ring off. Press a small hot screwdriver into each stub of a nylon screw,
let it cool and turn the stub out. Fit three new screws and find out why they broke.

### The X6, and the nylon plates

| Instead of | X4 on nylon | X6 | X6 on nylon |
| --- | --- | --- | --- |
| Drive plate | `TR-B-103` | `TR-B-102` | `TR-B-104` |
| Pins between drive and plate | Two dowels 3 × 10. Drill the two small holes with 3.0 mm first. | None. The drive has two pins of its own. | None |
| Screws of the drive | Six M3 × 10, washers, **0.5 N·m** | Ten M3 × 12, washers, 1.2 N·m | Ten M3 × 12, washers, **0.5 N·m** |
| Output flange | `TR-B-111`, as before | `TR-B-112`: twelve M4 × 10 with threadlocker, 2.8 N·m, no pins | `TR-B-112`, as before |
| Plate to the insulators | **2.5 N·m** | 6 N·m | **2.5 N·m** |
| Most torque for tests | 15 N·m | 60 N·m for seconds | 20 N·m |

Nylon creeps when it is warm. Check the screws of a nylon plate after each hot test and once more when it is cold.

The X6 is much harder to turn by hand than the X4: about 1.6 N·m (maker), or 40 N at the rim of the flange. That is
normal.
