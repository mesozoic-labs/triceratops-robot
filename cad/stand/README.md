# Leg stand

**Status, December 2026: designed and checked on the computer. Not approved for purchase, not bought, not built.**
Every number here is calculated, simulated, estimated or from a data sheet. Nothing is measured.

One hind leg on a frame, on a table, over a plate that feels how hard its foot presses. Here the leg is put together,
set to zero, moved and loaded. In its last test its foot runs against a bar. The stand is the [motor
rig](../rig/README.md) in another shape: when the rig's tests are over, its parts and one panel of plywood become the
stand.

![The stand with the leg in setup A](../../docs/guide/images/stand/overview.png)

- Build it: [BUILD.md](BUILD.md)
- The leg: [`cad/leg`](../leg/README.md), and [chapter 11 of the guide](../../docs/guide/11-build-the-leg.md), which
  puts it together on the stand
- Wire it: [chapter 12](../../docs/guide/12-wire-the-leg.md)
- Run the tests: [chapter 13](../../docs/guide/13-zero-and-test-the-leg.md)
- What it costs: [below](#prices)

A **drive** is a motor with its gear and its electronics in one housing. The four sides of the stand have names, because
"left" and "front" depend on where you stand:

| Name | What is there |
| --- | --- |
| **toe side** | The toes point there. The electronics box stands there. |
| **heel side** | The other end |
| **guard side** | The clear sheet, and behind it the people. From here the toes point to your left. |
| **post side** | The two high posts. Here you reach the screws of the carriage. |

## Which test needs which setup

| What you do | Setup | Program |
| --- | --- | --- |
| Put the leg together (chapter 11) | A, without the clear sheet | |
| Find out which way each joint turns, and set its zero | A | `python -m trike_bench direction`, `zero` |
| Calibrate the foot plate | A | `foot-plate` |
| Press the red button twenty times | A | `stops` |
| Move slowly: one joint, circles, gestures | A | `ros2 run trike_motion move sine pitch`, `circle`, `to 0 10 20` |
| Press on the plate, and compare with the torque of the drives | B | `press` |
| How warm do the drives get under a steady load? | B | `warm` |
| Stand, squat, sit | C | `ros2 run trike_motion move stand`, `squat`, `sit` |
| Press the red button while it stands, as in the robot: it sits down, then the power goes | C, without the extra weight | `stops --standing --sit-down` |
| Cut the power while it stands: it drops on the stop of its knee | C, without the extra weight | none: switch the power strip off |
| Run against a bar: may cost a drive | D, the last test | `stumble` |

**Calibrate the foot plate in setup A, not in B.** `foot-plate` reads the load cell without a load and with a known
weight on the cross. In setup B the limp leg would rest on the plate and spoil both readings, because it is longer than
the hip is high. In setup A it hangs free, about 29 mm over the plate. The rig's steel disc fits into this gap: weigh it
and slide it under the foot until its middle hole lies on the cross. With this disc the load cell errs by up to 3 %. A
heavier weight is better, if you have one that is so flat.

## Nobody in the yellow zone

![Where everything stands, from above](../../docs/guide/images/stand/step-07.png)

**The leg breaks hands.** Its foot swings with 3 m/s and more and presses with up to 630 N when the knee is nearly
straight (calculated). Close to a joint it is worse: 36 N·m are 1,200 N at 30 mm.

1. **While the 48 V supply is on, nobody is inside the tape.** It lies on the floor, 1 m outside everything that the leg
   can reach. START and both supplies are reached from outside the tape, at the toe side's end of the table.
2. One adult sits at the computer with the red button S0 in reach. A second one is in the room and knows S0 and S1.
3. The clear sheet is in its slots.
4. **Before you go in:** press a red button, switch OUTPUT off at the 48 V supply, and wait until the lamp BUS LIVE or
   the voltmeter on the box is dark. The leg drops when the power goes. A limp leg still pinches.
5. Nobody leaves the room while the drives have power, also not during `warm`, which takes up to two hours.

<!-- made by cad/stand/build.py: zone -->

| Side of the board | Tape, from the board's edge |
| --- | --- |
| toe side | 1080 mm |
| heel side | 940 mm |
| guard side | 940 mm |
| post side | 800 mm |

<!-- end: zone -->

**A few programs ask for a hand at the leg while the supply is on:**

- `direction`, `zero` and `watch`: the drives stay limp, and you move the leg by hand.
- `stumble`, while you measure the play: the board holds every joint to 3 N·m and 20 rpm. That still pinches: 3 N·m are
  100 N at 30 mm.

Then one person does what the program says, with fingers outside the joints, and the second one has a hand on a red
button. Everybody leaves the zone before the program goes on. Nobody takes the leg's paw while it has power.

| Danger | How bad | What protects |
| --- | --- | --- |
| The leg hits or crushes somebody | breaks bones | the tape, two red buttons, the clear sheet |
| The leg drops when the power goes | 4 kg with the carriage, 7 kg with the extra weight | the stop under the carriage |
| A part breaks in the stumble test and flies | small pieces of plastic or metal | the clear sheet: in setup D it covers the leg up to the hip. During a hit everybody stands behind it, on the guard side, and wears safety glasses |
| The stand tips over | 48 N at the top of the posts are enough without clamps | two clamps, at two corners across from each other |
| Hot drives | up to about 85 °C after `warm` | wait an hour, then look with `watch`: motors and plates below 45 °C |

This is not a guard in the sense of a machine standard, and nobody has checked it against one. Do not use the stand
with children, visitors or an audience in the room.

### Where everything stands

| What | Where |
| --- | --- |
| Electronics box | On the table, 150 mm beside the board on the toe side, its right wall toward the leg. In front of its door 400 mm are free. It stands on two feet as long as the board is deep, and one of them is clamped to the table. |
| Supplies for 48 V and 24 V | On the toe side of the box, less than 1 m away |
| START | On top of the box. You press it from outside the tape, from the end of the table. |
| Red button S0 | Beside the computer, on a table of its own behind the clear sheet |
| Red button S1 | On the heel side, on a stool or a chair |
| Power strip with a switch | At the computer. Both supplies hang on it: the second way to cut the power. |

## The setups

The frame stays the same. The leg hangs on a **carriage**: two short bars that slide between two posts. Four screws hold
it at any height. A wooden **stop** under it catches it when they are loose.

| Setup | Hip over the board | Hip over the foot plate | Changing to it takes (estimated) |
| --- | --- | --- | --- |
| A, free | 590 mm | 441 mm | 10 min |
| B, loaded | 469 mm, or 529 mm for forces above 150 N | 320 or 380 mm | 10 min |
| C, stand and sit | slides from 363 mm up to about 540 mm | 214 to about 390 mm | 10 min |
| D, stumble | 383 or 398 mm, for a bar of 45 or 30 mm | the plate is off | 30 min |

[BUILD.md](BUILD.md#changing-the-setup) has the heights to set, also for other load cells and for wood in inches.

### A. Free

![Setup A: the leg hangs free](../../docs/guide/images/stand/setup-a.png)

The leg goes through its whole range, from hard stop to hard stop in every joint, and touches nothing. When it hangs
straight down, at least 25 mm of air stay under it.

### B. Loaded

![Setup B: the foot presses on the plate](../../docs/guide/images/stand/setup-b.png)

The hip is locked. The foot stands on the cross and presses, and the load cell feels it. With all joints at zero the hip
is 320 mm over the plate. There the leg can press with 157 N at its limit of 18.9 N·m. For more, set the hip 60 mm
higher: the knee is straighter then, and 267 N are possible. [This table](#how-hard-the-leg-can-press) has more heights.
**The test `press` stays below that: 124 N, and 192 N with the higher hip.** It also presses 50 mm in front of the hip
and behind it, and keeps 1.5 N·m in reserve.

**The load cell feels 68 % of a force under the hip.** The strip on the guard posts takes the rest. So the cell of
50 kg reads up to about 720 N on the foot. The share changes with the place of the foot, which is why you calibrate the
plate with a weight on the cross.

### C. Stand and sit

![Setup C: the leg stands up and sits down](../../docs/guide/images/stand/setup-c.png)

The leg carries itself and the carriage, 3.5 kg together. That is a little less than the 41 N that a hind foot of the
finished robot of 18.5 kg carries while it stands (calculated). With the electric parts chosen so far the robot comes to
about 20 kg. With the rig's steel disc on the carriage the leg carries 7.4 kg. With wax in the slots the foot then
presses with 85 N while the leg stands up, nearly the 91 N of a hind foot in a trot.

- **Rub candle wax into the inner slots of the posts,** and only there: on the outside the brackets hold by friction.
  With dry slots and the disc the knee needs 16.6 of its 18.9 N·m to stand up, with wax 13.7 N·m (calculated).
- When the power goes, the leg folds until the rubber stop of its knee holds it. The hip then rests about 230 mm over
  the plate (calculated). The wooden stop is 16 mm lower and catches the carriage if the foot slips away.
- **Take the disc off before you cut the power on purpose.** Without it a little less energy goes into the stop of the
  knee than in the robot. With it, almost twice as much (calculated).
- **Do not let the hip pitch go back by more than 12° while the leg sits.** The knee would press on the plate. In the
  robot it would press on the floor.

### D. Stumble

![Setup D: the foot runs against a bar](../../docs/guide/images/stand/setup-d.png)

Foot plate, strip and load cell are off, so the blow goes into the frame and not into the cell. The bar is one block of
plywood, screwed to both rails. The foot swings as in the simulated walk, in which the hip is 316 mm over the floor. The
floor is missing here, so one block serves for a bar of 45 mm and for one of 30 mm: only the hip changes its height.

## What the stumble test shows, and what not

When a foot hits a bar, the rotor wants to go on turning and winds up its gear. This is the weakest place of the leg.
The gears of knee and hip pitch feel two to five times what their maker allows for a moment (simulated for the whole
robot). Nobody publishes what they survive. So one leg finds out, **before the other X4 of the robot are ordered**. The
test may cost one X4, [$269](../../parts/rig.md#motors) by the maker's list.

The leg alone hits less hard than the robot, because no body pushes behind it:

<!-- made by cad/stand/build.py: knee -->

| Knee's gear | N·m |
| --- | --- |
| What the maker allows for a moment | 30 |
| This leg on the stand, the foot hits with 0.5 m/s | 14 to 21 |
| This leg on the stand, the foot hits with 0.75 m/s | 21 to 32 |
| This leg on the stand, the foot hits with 1 m/s | 28 to 43 |
| This leg on the stand, the foot hits with 1.5 m/s | 43 to 64 |
| This leg on the stand, the foot hits with 2 m/s | 57 to 85 |
| The whole robot stumbles, with a sole as soft as the leg's | 58 on average, 69 at the most |
| The whole robot stumbles, with a hard sole of about 88 Shore A | 80 on average, 89 at the most |

<!-- end: knee -->

In the simulated walk the swinging foot reaches 0.9 m/s as a rule and about 1.2 m/s in its fastest steps. The lines of
the stand have two values because nobody knows yet how heavy the rotor of an X4 is. The rig finds out.

**So what does the result mean?**

- **A new noise, more play or an error of a drive at 1 m/s or less:** the robot will break gears when it stumbles.
  Change something before you order: a softer sole, a rod that gives, a larger drive.
- **All is well at 1 m/s:** the gear took up to one and a half times its allowed 30 N·m. A stumble of the robot brings
  twice the allowed torque and more. Go on to 1.5 m/s with `--speeds 1.25 1.5`, if you are ready to lose a drive. Only
  then does the knee feel about what it feels in the robot.
- **What this test never shows:** the foot that lands on the bar with the robot's weight, up to 960 N with 290 N from
  the side, and a front leg, whose hip pitch gets the hardest hits of all.

**A weight on a slide would not help.** The first blow is over before anything heavy at the hip can move. A body of 9 kg
that moves with the leg, a hip that hangs free, the steel disc, or a drive that keeps pushing change its peak by 10 % at
most (simulated). Hitting faster does much more. If somebody wants a slide for other tests, there is a place for it:
between the posts and the leg's spine 41 mm are free, enough for two linear rails of 20 mm on the posts (about 30 mm
high with their carriages, not verified) and a plate. The rails with four carriages cost about $60 to 180 (offers of
24 December 2026), two drilled plates and screws $40 to 80 more (estimated).

### Measuring the play

Do this before the first hit and after every hit. `stumble` holds the leg 50 mm behind the bar and asks for the numbers.
It moves the leg only after your `yes`, and it warns you before it lets go.

![Where the gauge stands](../../docs/guide/images/stand/step-08b.png)

1. Take the boot off the knee. Lay the rig's steel disc on the board, on the heel side against the base of the bar. Set
   the magnetic foot of the gauge on it. The clear sheet stays in: everything is done from the heel side.
2. **Place 1, for the hip pitch:** the gauge lies level, its tip on the rear edge of the outer thigh plate, 17 mm above
   the pin of the knee. There this edge stands nearly upright. 5 mm lower it slopes, and the gauge would show half as
   much again (calculated).
3. Push the thigh beside the pin of the knee with one finger toward the toe side, as hard as you lift a bag of 1 kg. The
   leg gives way a little and comes back. When it stands still, read the gauge, and press Enter while you still push.
   Push toward the heel side and read again.
4. **Place 2, for the knee:** the gauge comes from above, its tip on the straight edge of the lower leg, 40 mm from the
   pin of the ankle, its stem square to that edge. Not on the foot, which has a spring.
5. Now the finger goes to the front of the **foot**. Lift it straight up, then press it straight down, as hard as
   before, and read each time. Only the knee feels that. A push at the lower leg would turn the hip pitch as well, and
   with gears that rub with 0.3 N·m or more no finger could do it right (calculated).
6. Take the gauge away before the next hit. The disc may stay.

The test ends when a joint has 0.10° more play than before the first hit. One millimeter at place 1 is 0.40° of the hip
pitch, at place 2 it is 0.40° of the knee. So the dial gauge, which shows 0.02 mm, is fine. Calipers held between the
leg and a fixed edge show 0.1 mm, or 0.04°: rough, but they notice when the play has doubled. A pointer on millimeter
paper or an app on a phone is too coarse.

## Room for gestures

![The leg gives its paw in setup A](../../docs/guide/images/stand/paw.png)

The robot is meant to have a character, and one leg can already show some of it. In setup A nothing stands on the toe
side: no post, no plate, no sheet. The leg can give its paw, scrape with it, point and sway, all of it slowly. When the
drives are on, as in [chapter 13](../../docs/guide/13-zero-and-test-the-leg.md), the first command gives the paw, as in
the picture, and the second one takes it back:

```bash
ros2 run trike_motion move to 0 -34 -22
ros2 run trike_motion move stand
```

## How it is made, and why

- **From the rig, uncut.** Two long bars of the rig are the posts, its two bars of 250 mm the carriage. Its rails,
  guard, board, load cell and ten corner brackets are used again. All joints of the frame are the same: a corner bracket
  with two screws M8 × 16.
- **The force stays inside the frame.** It runs from the foot through plate, load cell, board, rails, posts and carriage
  back to the hip. The table feels nothing of it. Only pulls, knocks and the swing of the leg can tip the stand.
- **The hip moves, not the foot plate.** The specification asked for a foot plate that goes up and down. The posts are
  long anyway, so the carriage does the same with fewer parts, and the plate can lie firmly on its load cell.
- **The carriage hangs between the posts.** So its brackets sit in the gap, where they are out of the leg's way, and the
  leg's four screws find the slots 40 mm apart that they need.
- **The stop is wood on purpose.** It holds 1,560 N (calculated), twenty times what rests on it. If something falls
  harder, it slides down the posts by some millimeters and nothing breaks.
- **The plate lies loose on the load cell**, on a rod end with a round edge. It cannot bend the cell. A large washer
  under the plate spreads the force.
- **Bar and base are one piece.** It stands on both rails, so the frame takes the blow.
- **The clear sheet covers 150 to 555 mm over the board**, in setup D 0 to 405 mm. It is the rig's and too low for the
  whole leg. It stops a hand that slips and small pieces that fly. Distance does the rest.

What was thought through and dropped:

| Idea | Why not |
| --- | --- |
| A foot plate on two spindles or on slots | needs its own guides, and the load cell would move with it |
| A carriage with ball bearings, drawer slides, a swing arm | more parts or more play, and [no gain for the stumble test](#what-the-stumble-test-shows-and-what-not) |
| The carriage's brackets on the side of the leg | the leg needs this room, and its pitch drive goes in there from below |
| Side plates, a plywood back wall, a plate that ties the posts | 1 to 3 % stiffer (calculated), but in the way of the screws |
| The load cell right in the line of the leg | the leg's side forces would bend it |
| A rubber buffer as a stop | the leg has its own rubber stops. This one is only for falls |
| A rail of the frame as the bar | its slots cut into the sole |

## Earth

T-slot profile is anodized: its skin does not conduct, and a slot nut under it touches metal only by chance. So count on
these joints alone:

| Part | How it is joined to earth |
| --- | --- |
| Post on the toe side | wire 105 from the PE stud of the electronics box, screw M6 × 12 with a toothed washer on both sides, 300 mm over the board, on a spot filed down to bright metal |
| Carriage, bar on the toe side | a short wire from that screw, a second screw M6 × 12 of the same kind |
| The leg | its spine lies on the carriage, but its plates are anodized too. Measure |
| Everything else | not joined. Measure |

[Chapter 12](../../docs/guide/12-wire-the-leg.md) measures from the PE stud to the frame. Measure more places then: the
other post, both rails, both guard posts, the bar of the carriage on the heel side and the leg's spine, each on a spot
where the skin is scratched off. Less than 0.5 Ω is right. **If it is more,** put a toothed washer under the head of one
screw M8 of that part and scratch the skin under it, or lead a wire there.

The guard posts stand on wood. Nothing with 48 V comes near them: they may stay without earth.

## What the stand takes from the rig

Take the rig apart only when its last test is done. Its X4 goes into the leg. The stand uses:

<!-- made by cad/stand/build.py: from the rig -->

| Part | What it is | Quantity | Where on the stand |
| --- | --- | --- | --- |
| `TR-R-141`, `TR-R-142` | board with its two battens | 1 | gets seven more holes |
| `TR-R-122` | steel disc | 1 | only as extra weight |
| `BRACKET-S8-40` | Corner bracket 40 × 40 × 40 mm, die-cast, for 40 mm profile with slot 8 and M8 screws | 10 | posts 4, carriage 4, board and rails 2 |
| `CLAMP-F-150` | F-clamp that opens 150 mm (6 in) and reaches 60 mm (2-1/2 in) | 2 of 3 | stand 2, electronics box 1 |
| `DIN9021-M8` | Large washer M8, 24 × 8.4 × 2 mm (DIN 9021) | 14 | board and rails 8, stop 2, foot plate and load cell 3, bar 4 |
| `DIN985-M8-8` | Locknut M8, class 8 | 2 | board and rails 2 |
| `ISO4017-M8x70-8.8` | Hexagon head screw M8 × 70, threaded up to the head (ISO 4017 or DIN 933), class 8.8 | 1 | weight (extra) 1 |
| `ISO4035-M8-04` | Thin nut M8, used as a lock nut | 2 | board and rails 1, foot plate and load cell 1 |
| `ISO4762-M8x16-8.8` | Socket head screw M8 × 16, class 8.8 | 20 | posts 8, carriage 8, guard 4 |
| `ISO4762-M8x30-8.8` | Socket head screw M8 × 30, class 8.8 | 10 | board and rails 4, stop 2, foot plate and load cell 2, bar 4 |
| `ISO4762-M8x40-8.8` | Socket head screw M8 × 40, class 8.8 | 3 | board and rails 3 |
| `ISO7089-M8-200HV` | Washer M8, 200 HV | 10 | board and rails 2, guard 6, foot plate and load cell 2 |
| `LOADCELL-S-50KG` | S-beam load cell, 50 kg, tension and compression, M8 × 1.25 threads, 60 to 88 mm high, at most 53 mm wide and 18 mm thick, 2 mV/V, error 0.1 % of full scale or better, safe overload 150 % | 1 | foot plate and load cell 1 |
| `LUG-M6` | Ring lug M6 for wire of 14 AWG, blue | 2 | both ends of that wire |
| `LUMBER-19x64x1300` | Straight board, about 19 × 64 mm (1 × 3 lumber), 1.3 m or longer | 1 | feet of the electronics box: the other half of the rig's 8 ft board |
| `PROFILE-S8-40x40x1000` | T-slot aluminium profile 40 × 40 mm, slot 8, light type, cut square to 1000 ±0.5 mm | 2 | posts 2 |
| `PROFILE-S8-40x40x250` | T-slot aluminium profile 40 × 40 mm, slot 8, light type, cut square to 250 ±0.5 mm | 2 | carriage 2 |
| `PROFILE-S8-40x40x320` | T-slot aluminium profile 40 × 40 mm, slot 8, light type, cut square to 320 ±0.5 mm | 2 | board and rails 2 |
| `PROFILE-S8-40x40x345` | T-slot aluminium profile 40 × 40 mm, slot 8, light type, cut square to 345 ±0.5 mm | 2 | guard 2 |
| `ROD-END-M8-MALE` | Rod end, male M8 right-hand thread, bore 8 mm, PTFE-lined and free of play (size SA8T/K) | 1 | foot plate and load cell 1 |
| `SHEET-PC-405x405x4` | Clear polycarbonate sheet 405 × 405 × 4 mm or 16 × 16 × 3/16 in, not acrylic | 1 | guard 1 |
| `SLOTNUT-S8-M8` | Slot nut M8 for slot 8, steel, the kind that goes in from the front (drop-in) | 25 of 29 | board and rails 4, posts 8, carriage 8, stop 2, guard 4, foot plate and load cell 2, weight (extra) 1, bar 4 |
| `TAPE-WARNING-50` | Floor marking tape, yellow and black, 50 mm wide | 1 | zone around the leg |
| `WIRE-14AWG-GREEN-YELLOW` | Wire 14 AWG or 2.5 mm², stranded, green and yellow, a piece of 0.8 m | 1 | earth from the post to the carriage |

Some parts serve in one setup after the other, so the places add up to more than the quantity. The rig's price
list asks about $270 for the packs with these parts ($224 to $710), without the steel disc.

<!-- end: from the rig -->

The rig's electronics go on as well: 48 V supply, regen clamp, stop button, a contactor, the Teensy and the amplifier of
the load cell. [Chapter 12](../../docs/guide/12-wire-the-leg.md) says which of them the leg needs.

**You have no rig, or you want to keep it?** Then this table is a shopping list. [The rig's price
list](../rig/README.md#prices) has the offers. The profiles come from four bars of 1 m. Two stay whole, and [the rig's
guide](../../docs/guide/04-build-the-rig.md) shows how to saw the other two.

## Prices

What must be bought on top, in US dollars without tax and shipping:

<!-- made by cad/stand/build.py: prices -->

| Part | Order | Low | Likely | High | Price from | Note |
| --- | --- | --- | --- | --- | --- | --- |
| `PLYWOOD-18-610x610` | 1 panel 2 × 2 ft, 3/4 in | 15.89 | 16.21 | 26.83 | [read, 2026-12-24](https://homedepot.com/p/Columbia-Forest-Products-3-4-in-x-2-ft-x-2-ft-PureBond-Birch-Plywood-Project-Panel-4582/311925829) | The same panel as for the rig's board. Offcuts do as well: the largest piece is 360 × 344 mm |
| `SLOTNUT-S8-M6` | 1 pack of 30 | 10.00 | 15.99 | 25.14 | [read, 2026-12-24](https://www.walmart.com/c/kp/spring-nut) | Roll-in nuts with a ball for 8 mm slots, seen in a list of offers. Four of the six hold the leg. Low: a pack of 10, estimated. High: six single ones, 80/20 40-3914, $4.19 each at zoro.com |
| `SLOTNUT-S8-M8` | 1 pack of 25 | 7.49 | 11.99 | 37.45 | [read, 2026-12-24](https://www.walmart.com/ip/Uxcell-M8-Roll-in-Spring-T-Nut-with-Spring-Sheet-Carbon-Steel-for-3030-4040-Series-8mm-Slot-25-Pack/750063646) | The rig's pack of 25 is four short. Low: one pack of 4, zoro.com G7572014 |
| `CLAMP-F-150` | 1 | 9.04 | 10.98 | 24.05 | [read, 2026-12-24](https://www.homedepot.com/p/DEWALT-6-in-600-lbs-Bar-Clamp-with-2-1-2-in-Throat-Depth-DWHT83827/303120291) | The same as the rig's two, whose price was halved here. Two long wood screws into the table do as well |
| `ISO4762-M6x12-12.9` | 1 pack of 100 | 5.69 | 5.99 | 38.45 | [read, 2026-12-24](https://zoro.com/zoro-select-m6-100-socket-head-cap-screw-black-oxide-steel-12-mm-length-100-pk-m070000600012/i/G9009156) | The leg needs four of the same screw: one pack is enough for both. Low: while it is on sale |
| `DIN6797-A-M6` | 1 pack of 100 | 3.00 | 5.55 | 9.00 | [read, 2026-12-24](https://www.zoro.com/zoro-select-external-tooth-lock-washer-for-screw-size-m6-spring-steel-zinc-plated-finish-100-pk-m373020600001/i/G9901827) | The electronics box needs ten of the same kind. Low and high estimated |
| `DIAL-GAUGE-MAGNET` | 1 set | 17.99 | 17.99 | 35.98 | [read, 2026-12-24](https://www.walmart.com/ip/Dial-Indicator-with-Magnetic-Base-And-Point-Precision-Inspection-Set-Dial-Test-Indicator-Long-Arms-0-10mm-Professional-Gauge/14634856332) | Only for the last test. High: a set in inches at ebay.com. Your calipers do for a rough answer |
| `GLUE-WOOD` | 1 bottle, 8 oz | 3.29 | 3.92 | 7.49 | [read, 2026-12-24](https://homedepot.com/p/Titebond-8-oz-Original-Wood-Glue-5063/202180088) | Low: this offer. Likely: the same bottle at walmart.com. High: the waterproof kind |
| `WOODSCREW-4x30`, `WOODSCREW-4x16` | 2 small packs | 4.00 | 8.00 | 12.00 | estimated, 2026-12-24 | Look first what the rig's packs have left |
| together |  | 76.39 | 96.62 | 216.39 |  |  |

<!-- end: prices -->

The dial gauge is only for the last test. Without it the stand costs about $79.

## Parts to make

A saw, a drill and wood glue are enough. No part needs a machine shop or a 3D printer. Each number leads to a drawing:

<!-- made by cad/stand/build.py: made parts -->

| Number | Part | Quantity | Size (mm) | From |
| --- | --- | --- | --- | --- |
| [TR-S-101](../../machine/stand/TR-S-101_base_board.pdf) | Base board | 1 | 600 × 600 | the rig's board, more holes |
| [TR-S-102](../../machine/stand/TR-S-102_foot_plate.pdf) | Foot plate | 1 | 360 × 344 | plywood |
| [TR-S-103](../../machine/stand/TR-S-103_strip.pdf) | Strip | 1 | 464 × 60 | plywood |
| [TR-S-104](../../machine/stand/TR-S-104_base_of_the_bar.pdf) | Base of the bar | 1 | 200 × 188 | plywood |
| [TR-S-105](../../machine/stand/TR-S-105_layer_of_the_bar.pdf) | Layer of the bar | 3 | 116 × 60 | plywood |
| [TR-S-106](../../machine/stand/TR-S-106_stop_beam.pdf) | Stop, beam | 1 | 162 × 60 | plywood |
| [TR-S-107](../../machine/stand/TR-S-107_stop_block.pdf) | Stop, block | 2 | 76 × 60 | plywood |
| [TR-S-108](../../machine/stand/TR-S-108_spacer.pdf) | Spacer | 3 | 60 × 36 | plywood |
| [TR-S-109](../../machine/stand/TR-S-109_foot_of_a_stop_button.pdf) | Foot of a stop button | 2 | 190 × 130 | plywood |
| [TR-S-110](../../machine/stand/TR-S-110_foot_of_the_electronics_box.pdf) | Foot of the electronics box | 2 | 600 × 60 | softwood |

<!-- end: made parts -->

## Room around the leg

The programs moved the leg of [`cad/leg`](../leg/) through every setup, in steps of 6° from hard stop to hard stop, and
measured the smallest gap to every part of the stand. In setup D the roll stays within ±6°, as the test program keeps
it.

<!-- made by cad/stand/build.py: room -->

| Setup | Hip over the board (mm) | Smallest gaps between stand and leg |
| --- | --- | --- |
| A | 590 | 11 mm from the carriage on the heel side to the rear wall; 13 mm from a slot nut that holds the leg to the stop pad; 23 mm from the post on the toe side to the sole |
| B | 469 | 11 mm from the carriage on the heel side to the rear wall; 13 mm from a slot nut that holds the leg to the stop pad |
| C | 371 | 11 mm from the carriage on the heel side to the rear wall; 13 mm from a slot nut that holds the leg to the stop pad; 26 mm from the carriage on the toe side to the pitch drive |
| C | 469 | 11 mm from the carriage on the heel side to the rear wall; 13 mm from a slot nut that holds the leg to the stop pad |
| C | 536 | 11 mm from the carriage on the heel side to the rear wall; 13 mm from a slot nut that holds the leg to the stop pad; 28 mm from the carriage on the toe side to the stop pad |
| D | 398 | 11 mm from the carriage on the heel side to the rear wall; 12 mm from the bar to the link cover; 13 mm from a slot nut that holds the leg to the stop pad |
| D | 383 | 9 mm from the base of the bar to the sole; 11 mm from the carriage on the heel side to the rear wall; 12 mm from the bar to the link box |

<!-- end: room -->

The gaps between the carriage with its slot nuts and the yoke of the leg, 11 to 15 mm, are the same in every setup. They
belong to the design of the leg. The knee has room as well: around it the leg stays at least 66 mm away from the clear
sheet, in every pose.

**When the leg changes,** this one command repeats the whole check with the leg of today:

```bash
python -m cad.stand.reach
```

It takes about six minutes and says what is too close. Then `python -m cad.stand.build` brings all tables up to date. If
the first command says that `cad/leg/check.json` belongs to another leg, run `python -m cad.leg.check` before it.

## Files and commands

You need the [environment for the CAD programs](../README.md#install). Run everything from the root of the repository.

| Command | What it does | Takes about |
| --- | --- | --- |
| `python -m cad.stand.reach` | moves today's leg through every setup, writes `reach.json` | 6 minutes |
| `python -m cad.stand.check` | everything goes together, every key finds room, strong enough | 2 minutes |
| `python -m cad.stand.build` | the same check, then drawings, lists and the tables on this page | 3 minutes |
| `python -m cad.stand.calc` | the tables below | 10 seconds |
| `python -m cad.stand.prices` | what the rig gives, what must be bought | 10 seconds |
| `xvfb-run -a python -m cad.stand.pictures` | the pictures | 10 minutes |
| `python -m pytest cad/tests/test_stand.py` | a short test of everything | 1 minute |

| File | What is in it |
| --- | --- |
| [`model.py`](model.py) | every part, every setup, the plan for the saw |
| [`bought.py`](bought.py) | electronics box and stop buttons, as simple shapes |
| [`reach.py`](reach.py) | the leg on the stand: gaps, reach, ways in |
| [`frame.py`](frame.py) | the frame as beams and springs |
| [`hit.py`](hit.py) | simulation of the foot that hits the bar |
| [`calc.py`](calc.py) | heights, strength, tipping, cables, play |
| [`prices.py`](prices.py), [`prices.yaml`](prices.yaml) | what to buy |
| [`check.py`](check.py), [`build.py`](build.py), [`pictures.py`](pictures.py) | what their names say |
| [`bill.json`](bill.json) | what to make, what comes from the rig, what to buy |
| [`constants.json`](constants.json) | the numbers that the test programs need |

## Calculations

<!-- made by cad/stand/build.py: calculations -->

### How hard the leg can press

The foot is right under the hip.

| Hip over the plate (mm) | Knee beside the line from hip to foot (mm) | N at 3 N·m, first tests | N at 18.9 N·m, the limit in robot.yaml | N at 36 N·m, all that an X4 can do |
| --- | --- | --- | --- | --- |
| 222 | 161 | 19 | 117 | 224 |
| 280 | 140 | 21 | 135 | 256 |
| 320 | 120 | 25 | 157 | 300 |
| 350 | 100 | 30 | 190 | 361 |
| 380 | 71 | 42 | 267 | 509 |
| 390 | 57 | 52 | 331 | 630 |

### The frame under load

The forces act on the leg. The stumbles are those of the whole robot, simulated: a leg that hangs alone pushes much
less, see below. They last some milliseconds and are taken as if they lasted. A slot nut may be pulled with 2,500 N. The
last line is a front leg's and shows where the stand ends.

| Force on the foot | Hip moves (mm) | Foot gives way (mm) | N for each mm (brackets 3 × softer or stiffer) | Pull at a bracket's nut | Friction used at a bracket | Pull at one of the leg's four nuts |
| --- | --- | --- | --- | --- | --- | --- |
| normal test, 250 N up | 1.4 | 0.7 | 349 (199 to 482) | 481 N | 23 % | 357 N |
| 580 N up, three times the weight of the robot | 3.2 | 1.7 | 349 (199 to 482) | 1,115 N | 55 % | 828 N |
| 580 N up and 174 N sideways | 2.9 | 2.3 | 262 (155 to 343) | 1,325 N | 79 % | 1,668 N |
| stumble of the whole robot, 960 N up and 290 N sideways | 3.7 | 3.1 | 326 (179 to 454) | 1,931 N | 97 % | 2,478 N |
| stumble of the whole robot, 840 N up and 290 N backward | 5.8 | 3.6 | 250 (136 to 367) | 1,965 N | 99 % | 2,266 N |
| stumble with a front leg, 600 N backward and 400 N up | 10.1 | 9.4 | 77 (44 to 110) | 2,368 N | 101 % | 3,273 N |

### Strength of the other parts

For each part the load that leaves the least.

| Part | Hardest load | Value | Limit | Factor | Wanted | Note |
| --- | --- | --- | --- | --- | --- | --- |
| Slot nut M8 at a bracket, pull | stumble of the whole robot, 840 N up and 290 N backward | 1,965 N | 2,500 N | 1.3 | 1 | item, light profile |
| Slot nut M6 at the leg, pull | stumble of the whole robot, 960 N up and 290 N sideways | 2,478 N | 2,500 N | 1.0 | 1 | taken like M8: the lips of the slot give first |
| Bracket, bent | stumble of the whole robot, 840 N up and 290 N backward | 32.8 MPa | 140 MPa | 4.3 | 1 |  |
| Post, bent | stumble of the whole robot, 840 N up and 290 N backward | 33.3 MPa | 160 MPa | 4.8 | 1 |  |
| Screw between rail and board | 580 N up, three times the weight of the robot | 224 N | 3,125 N | 14.0 | 1.5 | against its preload at 5 N·m |
| Bracket, friction | 580 N up and 174 N sideways | 0.787 of what it holds | 1 of what it holds | 1.3 | 1.2 | M8 at 20 N·m |
| Screw between bar and rail | stumble of the whole robot, 840 N up and 290 N backward | 777 N | 3,125 N | 4.0 | 1 | against its preload at 5 N·m |
| Load cell, what it can read | 580 N up, three times the weight of the robot | 396 N | 490 N | 1.2 | 1 |  |
| Load cell, before it is spoiled | 580 N up, three times the weight of the robot | 396 N | 736 N | 1.9 | 1.5 | maker: 150 % |
| Foot plate, bent | 580 N up, three times the weight of the robot | 3.3 MPa | 20 MPa | 6.1 | 2 | a piece 200 mm wide carries it |
| Strip, bent | 580 N up, three times the weight of the robot | 1.81 MPa | 20 MPa | 11.0 | 2 |  |
| Strip, friction of a screw | 580 N up, three times the weight of the robot | 92.2 N | 781 N | 8.5 | 1.5 | wood on aluminium |
| Stop, resting load | leg, carriage and steel disc | 72.8 N | 1,562 N | 21.5 | 2 | two M8 at 5 N·m |

### The foot hits the bar

Simulated, with a sole that gives way by 1 mm for 140 N like the leg's own, the first number for a light rotor in the X4
and the second for a heavy one. 2.5 kg hang at the hip beside the swinging leg, and the stand gives way there by 1 mm
for 56 N fore-aft and 443 N upward.

| Foot (m/s) | Knee's gear (N·m) | Hip pitch's gear (N·m) | Bar on the foot, backward (N) | upward (N) | Hip on the stand, fore-aft (N) |
| --- | --- | --- | --- | --- | --- |
| 0.25 | 7 to 10 | 10 to 13 | 35 to 54 | 19 to 31 | 16 to 41 |
| 0.5 | 14 to 21 | 20 to 26 | 69 to 107 | 38 to 63 | 31 to 82 |
| 0.75 | 21 to 32 | 29 to 39 | 103 to 159 | 58 to 97 | 47 to 121 |
| 1 | 28 to 43 | 39 to 52 | 137 to 208 | 78 to 132 | 62 to 159 |
| 1.5 | 43 to 64 | 58 to 77 | 203 to 301 | 119 to 207 | 91 to 232 |
| 2 | 57 to 85 | 76 to 101 | 266 to 385 | 162 to 287 | 118 to 299 |

### Tipping

The stand weighs 18 kg with the leg. So hard must somebody push at the top of the posts, 1.08 m over the table. Each
clamp counts as 1,000 N (assumed). What the foot presses with, 250 N or 580 N, stays inside the frame and cannot tip it.
A drive that swings the leg through the air turns the stand with 36 N·m at most. Without clamps 52 N·m tip it, with both
clamps 646 N·m.

| Over the | without clamps | with both clamps |
| --- | --- | --- |
| toe side | 48 N | 600 N |
| heel side | 50 N | 613 N |
| guard side | 48 N | 606 N |
| post side | 49 N | 607 N |

### The electronics box

It stands on two feet 600 mm long and weighs about 10 kg with what is in it (estimated). So hard must a cable pull to
tip it, without the clamp.

| The cable pulls | Force |
| --- | --- |
| where the cable enters the box, 300 mm over the table | 46 N |
| tied to a foot, 20 mm over the table | 687 N |

### The sliding carriage

What the foot carries in setup C, and what the knee has to give at the lowest point. Its limit is 18.9 N·m. The friction
is assumed.

| What slides | Slots of the posts | Weight (N) | Foot, while it sits down (N) | Foot, while it stands up (N) | Knee, out of the sit (N·m) |
| --- | --- | --- | --- | --- | --- |
| leg and carriage, 3.5 kg | waxed (friction 0.1) | 35 | 33 | 37 | 6.0 |
| leg and carriage, 3.5 kg | dry (friction 0.2) | 35 | 31 | 41 | 6.7 |
| with the rig's steel disc, 7.4 kg | waxed (friction 0.1) | 73 | 64 | 85 | 13.7 |
| with the rig's steel disc, 7.4 kg | dry (friction 0.2) | 73 | 58 | 103 | 16.6 |

### The stop

It starts to slide at 1,562 N (friction 0.25, assumed). Nothing feels more than that.

| Fall | Leg and carriage | with the rig's steel disc |
| --- | --- | --- |
| let go 30 mm over the stop | 1.0 J, the stop slides 1 mm | 2.2 J, the stop slides 1 mm |
| 60 mm | 2.1 J, the stop slides 1 mm | 4.4 J, the stop slides 3 mm |
| from standing stretched, with the foot plate gone | 6.1 J, the stop slides 4 mm | 12.8 J, the stop slides 9 mm |

### Play of a joint

The smallest angle that somebody can tell apart with each tool.

| Joint | Read at the | Lever | 1 mm there is | dial gauge (0.02 mm) | caliper (0.1 mm) | pointer on millimeter paper (0.3 mm) |
| --- | --- | --- | --- | --- | --- | --- |
| hip pitch | thigh, 17 mm above the pin of the knee | 142 mm | 0.40° | 0.008° | 0.040° | 0.121° |
| knee | lower leg, 40 mm from the pin of the ankle | 144 mm | 0.40° | 0.008° | 0.040° | 0.119° |

### Cables

Each way in straight pieces, and 0.3 m on top.

| Cable | Way (m) | Length (m) |
| --- | --- | --- |
| Power lead of the leg | 0.9 | 1.5 |
| CAN lead of the leg | 0.9 | 1.85 |
| Thermistor on the knee drive | 1.1 | 2 |
| Load cell | 0.8 | 2 |
| USB to the computer | 1.8 | 2 |
| Stop button at the computer | 1.8 | 3 |
| Stop button on the heel side | 2.4 | 3 |
| Frame earth | 1.8 | 2.5 |
| Both supplies | 0.6 | 1.2 |
| Earth from post to carriage | 0.7 | 0.8 |

<!-- end: calculations -->

## Limits

- **The leg's own force:** 580 N straight up on the foot leave a factor of 1.8 or more in every part, and the load cell
  can still read them. All that an X4 can do is 630 N, with the knee nearly straight.
- **From the side:** 580 N up with 174 N sideways leave a factor of 1.3. The friction of the carriage's two lower
  brackets gives first: the carriage tilts or slides up by a hair. Measure its height again after such a load.
- **The stumble of a whole robot,** 840 to 960 N, uses up all that a slot nut may be pulled with. The hanging leg cannot
  make such a force. Do not put a slide with a heavy weight on this frame without calculating again.
- **A front leg's stumble,** 600 N backward, is [too much](#the-frame-under-load).
- **The load cell:** at most 720 N on the foot, and it is spoiled at about 1,080 N.
- **One leg:** the left hind leg was checked. A right leg or a front leg was not.

## Open points

1. **Nothing has been built or measured.** The stiffness of the brackets is estimated. Setup B shows it: when the foot
   presses with 250 N, the carriage should move 1.2 mm toward the post side at the height of the hip. A dial gauge
   beside the stand reads that. If it is much more, tighten the brackets and measure again.
2. **Friction in the slots of the posts** is assumed. Setup C shows it: compare the load cell while the leg goes up and
   while it goes down.
3. **How far the slot nuts and the four M6 screws of the leg give** in a hard test is not known. Tighten them again
   after the first hour, and look at them after every hit in setup D.
4. **The electronics box is estimated:** 10 kg.
5. **How much the gear of an X4 gives** (8,600 N·m/rad) is estimated. [The rig measures
   it](../rig/README.md#how-much-the-gear-gives). A gear that gives more feels a softer blow.
6. **The sole of the leg** gives way by 1 mm for 140 N in this simulation. Finite elements say that of the drawn sole
   under 200 N, and nobody has cast one yet. With a hard sole of 88 Shore A the knee feels 15 to 33 % more at 1 m/s
   (simulated).
