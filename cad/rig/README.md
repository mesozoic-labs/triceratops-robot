# Motor rig

**Status, December 2026: designed and checked on the computer. The owner has approved the order list (D83). Nothing is
bought or built yet.**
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

The questions stand in the order in which their answers decide the robot. **On the rig the order is another one: free,
A, free again, B.** Only setup A shows how much torque an ampere makes and what the gains mean. Until the controller
knows both, it allows an X4 3 N·m, an X6 6 N·m, and both 20 rpm, too little for the test with the disc.

| Question | Setup | What the rig does | How exact (calculated) | Enough to decide? |
| --- | --- | --- | --- | --- |
| 1. How heavy does the rotor feel at the output (reflected inertia)? | free, then B | The same torque steps in both directions, first with the bare face plate, then with the steel disc. The drive's own encoder gives the acceleration. | 1.8 to 4.5 % | Yes. The two ways to read the maker's figure for the X4 are a factor of ten apart. |
| 2. Which way is positive? Does the zero survive a power cycle? | free | The face plate turns freely. A pencil line across it and the drive plate shows the zero. | about 0.5° (estimated) | Yes |
| 2. What do the gains mean, and how much torque does one ampere make? | A | The arm presses on the load cell, in both directions, up to 21 N·m (X4) and 37.8 N·m (X6). | 0.4 to 1.1 %, and 1.5 % for your scale | Yes. The two scales in the manual differ by a factor of 2 for stiffness and of 10 for damping. |
| 3. What torque does a drive hold for good at 0 rpm? | A | Locked arm for 30 to 90 minutes, in three positions. Thermistors on the drive, on its plate and in the air. | 4 to 9 % (X4), 5 to 18 % (X6), [tried with virtual motors](#how-exact-the-programs-are). The leg [cools less](#what-is-less-exact-than-on-a-full-bench) | Yes, but it is close: 7.9 N·m and 7.2 N·m must be told apart, and they are 9 % apart. Where a limit lies inside the error the program says `TOO CLOSE TO CALL`. [What follows from each result](#what-the-answers-decide) |
| 3. And while it turns at 10 to 30 rpm? | C, an extra | The drive turns against a cork ring, and the load cell feels the torque. | each reading 1 %, but the torque wanders | Probably. How steadily cork rubs is not known. |
| 4. How long from command to torque? | A | Torque steps, with the load cell read 1,000 times per second or faster. | the rig adds 0.4 to 1.8 ms, which you can subtract | Yes. The limit is 10 ms ([D9](../../hardware/triceratops_build/DECISION_LOG.md)). |
| 5. How much does the gear give, and how much play has it? | A, with both holes of the arm | The angle of the drive is recorded while its torque goes up and down. | about 10 % (estimated) | Yes. It decides how hard the gear is hit when a foot stumbles. It could not be found in any paper of the maker's. |
| 6. Where does the braking energy go? | free, then B | The drive speeds the disc up and brakes it, and the board reads the voltage. | 2 to 5 %, like the inertia | Yes for one drive. Twelve that brake at once need a test of their own. |

## What the answers decide

When the robot walks, the two drives at its hind knees get hottest. So the main question is how much torque an X4 holds
there for good. The robot is planned to weigh 18.5 kg with everything on board. 54 walks of such a robot were simulated
in December 2026. From the worst of them, and from how well the leg cools a drive, follows what an X4 has to hold **on
this rig**, at 0 rpm and with a motor 71 K warmer than the room ([this is how](#holding-torque-at-0-rpm)):

<!-- made by cad/rig/build.py: decision -->

| The robot gets | if the X4's rotor is light (0.039 kg·m² at the output, or less) and the X4 holds | or if it is heavy (near 0.106 kg·m²) and the X4 holds |
| --- | --- | --- |
| X4 on all six joints, as planned | 7.9 N·m or more | 8.7 N·m or more |
| X4 on all six, but the robot rests in between, or it weighs less | 7.2 to 7.9 N·m | 7.9 to 8.7 N·m |
| X6 on the two hind knees | 5.8 to 7.2 N·m | 6.2 to 7.9 N·m |
| X6 on the two hind hips as well, or a robot that only crawls | less | less |

For other weights, in N·m, to stay cool / at the very least (light rotor):

| The robot weighs | Hind knee, X4 | Hind hip pitch, X4 | Front hip pitch, X4 | Front knee, X6 |
| --- | --- | --- | --- | --- |
| 16.5 kg | 6.9 / 6.2 | 5.7 / 5.2 | 4.7 / 4.3 | 6.9 / 6.2 |
| 17.5 kg | 7.4 / 6.7 | 6.0 / 5.5 | 4.9 / 4.4 | 7.3 / 6.6 |
| 18.5 kg | 7.9 / 7.2 | 6.4 / 5.8 | 5.0 / 4.5 | 7.8 / 7.0 |
| 20 kg | 8.7 / 7.9 | 6.9 / 6.2 | 5.3 / 4.8 | 8.5 / 7.6 |

<!-- end: decision -->

- **Cool** means: in a room of 30 °C the motor on the leg gets no warmer than 75 °C, where its controller warns. **At
  the very least** means 85 °C, where the controller stops it. The tables count with the leg's poorer cooling and with
  10 % of the torque lost in a knee's rod. So compare your result as it is, and take nothing off.
- **An X4 has no margin at the hind knee.** Its maker promises 8.5 N·m at rest and 8 N·m at 10 rpm, and one drive can be
  some percent weaker than the next.
- **Where the weight sits counts as much as the weight.** The tables hold for a center of mass 26 mm ahead of the middle
  between front and hind hips. At 20 mm, about where the first drawings put it, an X4 at the hind knee would have to
  hold 9.3 N·m, more than the maker promises.
- **18.5 kg are an aim.** With the electric parts chosen so far the robot comes to about 20 kg. So `hold` also says what
  follows for a robot of 20 kg. For that weight nobody has worked out an X4 with a heavy rotor, or an X6 at a hind knee.
- **An X6 at a hind knee** has to hold 9.1 N·m, 8.2 at the very least. Two of them in place of two X4 add 1.0 kg, about
  $320 and 13 mm of width. The simulations count on 12 N·m for an X6. That figure comes from another model of the
  maker's, so what the X6 itself holds matters as much.

Real results will lie between these cases. Then let the robot walk once more in simulation, with the numbers that you
measured. The [December 2026 review][review] put the same question, in its section 10.5, for a robot of 15.5 kg.

[review]: https://github.com/mesozoic-labs/mesozoic-labs/blob/main/docs/reviews/TRICERATOPS_60CM_BUILD_REVIEW_2026_12.md

**The same answers decide how the robot can show a mood.** In a bow or a lean the drives stand still under load, and
[the plan for expression](../../docs/expression.md#what-the-legs-can-say) counts on the maker's figures when it says how
long such a pose lasts. For slow movement there is [a test of its own](#slow-and-quiet-movement).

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
| A, torque | 0.4 to 0.9 % (mean of loading and unloading). Plain screws hold the arm, so the lever length is only known to 0.4 mm. | 0.3 to 0.6 %, with a ground shoulder screw |
| A, delay | The arm swings at 39 to 164 Hz and delays the reading by 0.4 to 1.8 ms. | 60 to 236 Hz, 0.3 to 1.2 ms |
| A, hold at 0 rpm | In the open air of the room: a draft changes the result. No test on a plastic mount. | Under a hood, in air that gets 14 K warmer. A second set of plates from nylon. |
| B, inertia | 1.8 to 4.5 %, with 0.048 kg·m² on the output | 1.7 to 3.8 %, with 0.062 kg·m² |
| C, torque while turning | Up to about 30 rpm. The cork may grab, fade and wear. The load cell measures the torque itself. | A second drive brakes at any speed, but without a torque sensor |
| all | One drive of each kind. Nobody learns how much the next ones differ. | Three X4 |

The larger bench was calculated more kindly: with a load cell twice as exact, and with rails that do not twist.

**The mount is the largest uncertainty in the hold test, not the reading.** On the rig a drive sits on one plate of
559 cm² (X4) or 525 cm² (X6). On the leg it sits on several thin plates with screwed joints between them. Calculated
from the hind leg as it is drawn now:

- **Hip pitch:** it cools about 17 % less than the rig, and a drive holds 4 % less torque there.
- **Hind knee:** the two plates of the thigh cool it about 25 % less than the rig, and a drive holds 6 % less torque
  there. An X6 at the knee holds 7 % less.
- **Roll:** it cools about 43 % less, and a drive holds 11 % less torque there. This drive works least of the three.

If the joints conduct only a quarter of what is likely, and the air between the two plates of the thigh hardly moves, it
is 4 % at the hip pitch and 7 % at the knee. All this counts on the resistance inside the drive that the maker's test
suggests. A drive that hands its heat to the plate without any resistance would lose 10 % and 17 %. Setup A shows which
it is, with the measured [temperatures](#heat). For comparison: the 7.9 and 7.2 N·m between which the rig has to
[decide](#what-the-answers-decide) are 9 % apart. If the leg's joints conduct badly, only the first leg can show it, on
its own stand.

Not counted: the lever arm takes heat from the output, a quarter of all at most. The thigh does the same below a hip
pitch, the small crank of a hind knee does less. A skin over the leg would keep the heat in.

## How it is made, and why

- **Flat parts.** Eight parts are cut from sheet by a laser or water jet. Two you saw from wood. Only the face plate
  needs threads, six of M6. This works because the output of both drives stands 3 mm out of the mounting face: two flat
  spacers fill the way through the drive plate. No turned flange is needed.
- **Frame.** Six pieces of 40 mm T-slot profile with slot 8, which is sold all over the world, cut from two bars of 1 m.
  The force of the locked arm runs in a loop: arm, load cell, bracket, rails, posts, insulators, plate, drive. It never
  reaches the table.
- **Drive plate.** 6 mm of aluminium, just large enough to cool a drive nearly like the leg's yoke will. More would
  flatter it. The plate is painted matte black, because the leg's plates are anodized and radiate heat. A bare plate
  would get about 35 % warmer. Where the drive and the screws press, the metal stays bare: heat has to cross there, and
  paint under a screw gives way. Four plastic insulators keep the plate 35 mm away from the frame: they let 0.03 W/K
  through, the plate gives off about 0.46.
- **One plate for each drive.** A plate with a place for both would have twice the surface and cool each drive twice as
  well as the leg can.
- **Spacers and face plate** stay on the drive in every test. Six M3 screws hold them on the X4 by friction up to
  23 N·m, and clean metal holds more than this low estimate. If they ever slip, by 0.4 mm at most, pins and screws stop
  them, and all together hold about 44 N·m. The screws are bent then and have to be replaced. On the X6 twelve M4 screws
  hold 99 N·m by friction.
- **Lever arm.** Two holes: 110 mm for the X4, 160 mm for the X6. At the robot's limits they press with 191 N and
  236 N. The load cell takes 490 N. An X6 hangs in the short hole only for the second half of `gear`. There no program
  asks it for more than an X4 gives, 21 N·m. All that it has, 60 N·m, would press with 545 N and spoil the reading of
  the load cell.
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
| Disc or face plate catches a finger, a sleeve or hair | At 124.5 rpm (X4) or 161.7 rpm (X6) the controller switches off. Then the rim moves at 2.7 m/s, and disc and rotor hold 13 J. If the controller failed too, an X4 could reach 222 rpm and 42 J (calculated). Nothing breaks and flies even then. But a drive can break a finger. | Clear sheet in front, tape on the other three sides, stop button |
| Arm and load line crush a finger | 191 to 236 N at the robot's limits, up to 545 N at the X6's peak in the short hole | the same |
| Disc falls on your foot | 3.8 kg | sturdy shoes, one hand on the disc |
| Drive, plate and brake disc are hot after a long test | up to about 85 °C | wait until motor and plate show less than 45 °C (the first two temperatures in the line of `watch.py`). That can take an hour. The brake disc has no sensor: give it that hour |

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
| Load cell | 60 to 88 mm high, at most 53 mm wide and 18 mm thick, M8 threads | | The insulators slide along the posts until the arm is level. A wider one touches the drive plate, a thicker one the arm. |
| Corner brackets | 4 to 8 mm thick at the screw | | M8 × 16 fits then. Lay a washer under the head if yours are thinner. |

[`check.py`](check.py) puts the rig together from each kind of sheet and looks at every screw: is it long enough, does
it hit the bottom of its hole, does anything touch?

## What the test programs need

[`constants.json`](constants.json) holds the most torque, the largest jump, lever lengths, inertias, the arm's weight,
load cell data, the stiffness of the locked arm, and how well rig and leg cool a drive (`mount_to_air`), in SI units.
The build program writes it from the model. `sheet` has one entry for metric and one for US sheet.

### How exact the programs are

Every result names its own error. The truth should lie inside it in 95 of 100 cases. **Nobody has measured a real motor
yet.** So the programs were tried on 27 December 2026 with 64 healthy virtual motors, whose true values are known.
Friction, play, torque per ampere, rotor, heat and delay were different for each motor, at random. So were the errors of
the load cell (up to 0.4 %), of the scale (0.3 %) and of the motor's own thermometer (1 K), and the warmth of the room,
another one for each position of the arm. 4 of the 1210 results lay outside the error that they name, by 9 % of it at
most (simulated):

| Result | X4: error it names (±) | X4: farthest off | X6: error it names (±) | X6: farthest off |
| --- | --- | --- | --- | --- |
| Torque per ampere | 1.8 to 2.1 % | −0.6 to +0.4 % | 1.8 to 2.9 % | −0.7 to +0.3 % |
| Friction in the gear | 0.01 to 0.08 N·m | 0 to +0.03 N·m | 0.06 to 0.28 N·m | −0.03 to +0.05 N·m |
| Delay, 99 of 100 steps | 1.5 ms | −0.2 to +0.3 ms | 1.5 ms | −0.2 to +0.1 ms |
| Torque for good, `hold` | 4.0 to 12.5 % | −4.0 to +0.5 % | 5.0 to 21.7 % | −6.6 to +0.4 % |
| From the winding to the plate, K/W | 15 to 32 % | −8 to +8 % | 10 to 28 % | −4 to +7 % |
| From the plate to the air, W/K | 15 to 41 % | −14 to +2 % | 11 to 38 % | −23 to +3 % |
| How much the gear gives | 1.1 to 8.4 % | −1.3 to +2.5 % | 0.8 to 6.1 % | −1.9 to +3.3 % |
| Inertia of the rotor | 3.0 to 3.2 % | 0 to +2.5 % | 3.0 to 3.4 % | 0 to +3.1 % |

For `hold` the table counts the middle between its two ends. It lies a little low, because the lower end
[goes down](#holding-torque-at-0-rpm) for what nobody can see.

All 64 motors got their full limits in one evening, and none was called better than it is. But for 44 of them `hold`
ended with `TOO CLOSE TO CALL`, because the limits of the [table](#what-the-answers-decide) lie closer together than one
evening can tell apart. Most of these motors were made to lie near a limit. Of the 15 that hold about a fifth more than
the highest one, 13 got a clear answer.

What no error covers:

- **The wrong hole** in the first `torque-constant`, when nobody looks (point 6 of
  [Torque from the load cell](#torque-from-the-load-cell)). `scaling` finds it out.
- **The motor's own thermometer.** `hold` goes by it, and its error counts with 1 K. If it shows a tenth less than the
  warmth of its copper, the result is about 4 % too high, with a fifth less about 8 % (simulated). The program [notices
  it](#holding-torque-at-0-rpm) only when it stands still, or when the metal around the motor is warmer than it says.
  The resistance of the copper would tell the truth, but nobody can read it here: 5 K more are 0.3 W more from the
  supply, less than the last digit of its display. The lower end of `hold` covers about a tenth.
- **Moving air.** A fan or an open window makes the answer 4 to 6 % too good with an X4, 7 to 8 % with an X6
  (simulated). No number shows it, so the program asks.
- **A scale that is wrong by less than 2 %.** Every torque rests on the scale that weighed the weights for the load
  cell. The steel disc finds a larger error, because its thickness says what it has to weigh: 0.629 kg for each
  millimeter. 1.5 % for the rest are in the error of the torque per ampere.
- **The next motor.** You measure one, and the next one may be some percent weaker.
- **The leg.** It [cools a drive less](#what-is-less-exact-than-on-a-full-bench) than the rig.

### Inertia of the rotor

Two things come first:

- **Setup A,** because the drive's calibration comes from there. Without it the controller stays at 20 rpm. The board
  forgets the calibration of a drive on the rig as soon as that drive has no power, so the program must send it again.
- **[The first braking](../../electrical/rig/README.md#the-first-braking),** because this test brakes the drive at every
  turn of the torque. If the clamp in the electronics box is dead, fast braking destroys the drive.

Then:

1. Turn the torque round each time the drive reaches 60 rpm, ten times or more. Use the time in which the speed goes
   from 5 to 50 rpm or back, but not the first 20 ms after a turn: delays and filters inside the drive spoil those.
   After each turn the disc shakes in the play of the gear, and the readings swing around the trend. So the trend says
   which readings count, and the first and the last of them count least.
2. Take two torques, one about half as large again as the other. Start an X4 with 1.7 N·m and the bare face plate. If it
   needs about 50 ms from standstill to 60 rpm, its rotor is the light one: take 1.2 and 1.7 N·m, because with more it
   gets too fast for a clean reading. If it needs about half a second, the rotor is the heavy one: take 3 and 4.5 N·m,
   as for the X6. **A gear that rubs more than others needs more,** at least twice its friction. With less it stands
   still, or never comes to 60 rpm.
3. Run it with the bare face plate and with the disc, with the same torques and at the same temperature of the motor.
   Both torques must give the same inertia.

Let a₁ be the acceleration with the bare face plate and a₂ the one with the disc, both with the same torque and without
friction. Friction slows the drive down while it speeds up, and helps while it brakes, so it drops out of the mean of
both. A light rotor in a gear that rubs brakes too fast to be read. Then the two torques show the friction: it is the
same with both.

- Rotor plus face plate: J = J_added × a₂ / (a₁ − a₂). The torque is not needed.
- Torque: T = J_added × a₁ × a₂ / (a₁ − a₂). Compare it with the torque per ampere from setup A. If both agree, both
  tests are right.
- J_added is m × (D² + d²) / 8 from your own disc, plus 0.00032 kg·m² for the ring, the six screws and the small holes.
  D is the outside diameter, d the hole in the middle.
- Subtract the spacers and the face plate from J: 0.00016 kg·m² (X4) or 0.00020 (X6).

### Torque from the load cell

Force = change of the reading in mV/V ÷ slope. Torque = force × lever length, corrected by the weight of the arm.

1. Read the zero before the load cell is fitted, lying on its side with nothing on it.
2. Calibrate it once: hang it by one rod end from a hook in a ceiling beam, or from a pull-up bar, made for 50 kg or
   more, and hang about 5, 10 and 20 kg from the other one, one at a time, a hand's width above the floor. Anything
   that hangs will do. Weigh it piece by piece on the scale that weighs the disc: 10 g in 5 kg are 0.2 %. The slope
   counts, not the 2 mV/V of the data sheet. Without this step every torque may be 5 % off.
3. The arm and the upper half of the load line press on the load cell with their own weight: 0.37 N·m with the 110 mm
   hole, 0.48 N·m with the 160 mm hole. Subtract it.
4. Press slowly up and down again, both ways, and draw the torque over the motor's amperes. Loading and unloading make
   two lines. The slope between them is the torque per ampere, and half their distance is the friction of the gear. **An
   X6 does not follow smoothly:** its gear sticks and then slips, and the torque climbs in stairs. Only the last moment
   before each slip lies on the line. The programs use only those moments. What the gear holds there is more than what
   it holds back while it turns. Half the height of a slip is the difference. This shows best at a small torque that
   changes slowly, so `torque-constant` begins with 3 N·m (X4) or 6 N·m (X6) in 8 seconds.
5. **No result rests on the zero,** because all of them use slopes. The zero shows something else: when it moves by more
   than 5 N, somebody has pulled too hard at the load cell, or its cable pulls.
6. **Look in which hole the load line hangs.** No sensor sees it before the torque per ampere is known, and the wrong
   hole makes every torque a third too small or half too large. An X4 in the 160 mm hole looks like a motor that counts
   peak amperes (0.69 times the maker's figure), and an X6 that does count them looks like a good one in the 110 mm hole
   (1.03 times). `scaling` comes next and finds that out, because all its torques then seem 1.45 or 0.69 times as large
   as the manual says. The disc finds it once more. From then on every program that presses on the locked arm goes up
   and down first, for 8 seconds, and compares load cell and amperes. Not by one quick push: a gear that sticks lets the
   arm stand anywhere within its friction, and that can look like the wrong hole or hide it.

**Most torque that a program may ask for:** 21 N·m from an X4 and 37.8 N·m from an X6. Up to there nothing slips, and
every part holds twice as much before it bends or breaks. No question needs more. At the drives' own peak of 36 and
60 N·m the plates on the X4's output may slip. Nothing should break, but the factor is down to 1.2. Stay at the highest
torques for a few seconds only: 21 N·m bring a cold X4 to 100 °C in 44 seconds (maker).

**On the locked arm the torque must not jump to these values.** After a jump the arm swings on by nearly as much again.
Let the torque rise over 0.2 s or longer, or jump by 8 N·m at most with an X4 and by 15 N·m with an X6.

### Holding torque at 0 rpm

**Keep the temperature and watch the torque.** Press with 10 N·m (X4) or 15 N·m (X6) until the motor's own sensor shows
78 °C. That lies between two limits: the controller warns at 75 °C and stops the drive at 85 °C. From then on take
torque away, just so much that the motor stays at 78 °C. A weak motor that is still warm gains 20 K in a minute, so
begin a little earlier with it: the program looks a third of a minute ahead. The plate goes on getting warmer for hours,
so the torque goes on falling, more and more slowly. Nobody has to wait for its end: 30 to 90 minutes of the curve show
where it leads.

Do not hold a fixed torque and wait until the temperature looks steady. The aluminium of rig and arm needs hours for the
last degrees. Whoever stops when the motor gets less than 1 K warmer in ten minutes reads 2 to 14 % too much, the more
the slower the plate gets warm (simulated, for plates that need 8 to 45 minutes).

**What the program works out:**

1. The torque is measured, not taken from the command: after the hold the drive presses down and up once more. That
   gives the torque per ampere of the warm drive and the friction of its gear. **The friction hides a part of the
   load,** 0.1 to 0.5 N·m in an X4 and up to 2 N·m in an X6, so it must not count as torque of the motor.
2. The heat in the winding is torque² × the resistance of copper, which grows by 0.39 % for each K. The motor follows
   this heat and the room with a lag that nobody knows. All lags between 3 minutes and 4 hours are tried, and each
   counts by how well it fits.
3. torque for good = torque at the end of the run × √(71 K ÷ the rise that the run leads to), corrected for the copper.
   A rise is the motor's own temperature minus that of the room, thermistor 3. The maker's figures and the tables
   [above](#what-the-answers-decide) count with 71 K. The robot's own limits, 75 and 85 °C in a warm room, are already
   in those tables.
4. The error holds everything that may be wrong: the lag, the load cell, the scale, the friction, magnets that get
   weaker when they are warm, the sensors, and a current that the motor tells while it is limp. If thermistor 3 climbs,
   a part of that goes into the lower end, because it may be the motor's own warmth.
5. **The lower end goes down by another 3 % (X4) or 4 % (X6)** for what nobody at the rig can see and what makes the
   answer too good: a thermometer that follows only a part of the copper, moving air, a thermistor 3 that catches a
   little warmth. 44 virtual motors of each kind had a little of all of it at once, and small errors of scale and
   current. Without this step the truth lay below the lower end for 15 of the X4 and 24 of the X6, by up to 4.3 %. The
   worst half of them was tried again with it: one X4 of 41 motors was left, by 0.1 %, and in five more runs thermistor
   3 got too warm to count (simulated). The number is a choice, not a measurement.
6. The run ends as soon as no limit of the tables for 18.5 and for 20 kg lies inside the error, or after 90 minutes.
   Less than 30 minutes are practice and do not count.

**Who watches the motor's own thermometer?** The controller, the board and this program all go by that one sensor. If it
stood still, nothing would stop a motor that burns: in the simulation the winding of an X6 got to 244 °C, and the sensor
said 25 °C. So thermistors 1 and 2 are the witnesses. A winding that makes heat is never colder than the metal around
it. The program lets the motor go when one of the two shows more than 5 K above the motor's own sensor for a minute, or
gets 5 K warmer while that sensor stands still. And it does not begin before all three thermistors give numbers that can
be right.

**Which thermistor is which?** They look alike, and with 2 and 3 swapped the answer is 12 to 19 % too good (simulated).
So before the first run with a motor somebody holds the end of number 3 between two fingers, and the program says which
one gets warm. From the tenth minute on housing, plate and air have to be warm in this order. In healthy virtual motors
the plate was 7 K or more warmer than the air by then. And the air may not climb by more than 4 K. If one of the two
fails, the run does not count.

**Three positions.** A motor that stands still heats its three windings unevenly, and the angle of its rotor decides
how. So run the test in three positions and keep the lowest result: as built, then with the upper rod end one full turn
farther out, then one full turn farther in than as built, which is two full turns in from the second position. To turn
it:

1. Take the power off as before every change. Wait until motor and plate both show less than 45 °C, then lift the sheet
   out.
2. Take the upper M8 × 40 out and swing the load line to the right.
3. **Hold the load cell at its upper block** while you loosen the upper thin nut, turn the rod end and tighten the nut
   again. The cell must never carry your turning force. At least 8.8 mm of thread stay in the load cell.
4. Swing the line back and put screw, washers and locknut in as before.

One turn moves the arm by 0.65° at 110 mm, which is 23° at the X4's rotor. At 160 mm it is 0.45°, or 9° at the X6's
rotor. That is enough: a position that you did not try can heat one winding by 6 % more at most, which is 3 % of the
torque ([calculated](#calculations)). The program adds these 3 % to its error. It also feels at the first gentle push
whether the arm stands somewhere else than in the runs before. The drives report the current of each phase (command
`0x9D`), so a recording can show how uneven it was.

### Heat

At 0 rpm no power leaves as motion. So every watt that the supply sends into the drive becomes heat: read volts times
amperes from the supply.

- Winding to plate: (motor's own sensor − thermistor 2) ÷ watts. This belongs to the drive and does not depend on the
  mount. It is the number that nobody can calculate.
- Mount to air: watts ÷ (thermistor 2 − thermistor 3). This belongs to the rig. About 0.7 W/K are expected with an X4,
  its own case included.
- With both numbers you can work out what the same drive holds on any other mount: multiply the torque by
  √((A + B) ÷ (A + C)). A is winding to plate in K/W, B is 1 ÷ the W/K of the rig, C is 1 ÷ the W/K of the other mount.
  The table under [Calculations](#calculations) has the W/K for two joints of the leg, and what comes out if A is as the
  maker's test suggests.
- Read the amperes of the supply before the hold and while the motor still presses. When the hold is over it is limp.
- A run that is clear after half an hour ends before the plate has stopped getting warmer. The program knows how much
  less heat the motor will get in the end (point 3 above), but not how much warmer the plate will be by then. So both
  numbers lie between two ends, and their errors hold both of them.

### Delay

Start each step from 2 N·m or more, so that all play is closed: half a newton meter more than two and a half times the
friction of the gear. Go up by 6 N·m with an X4 and by about 11 N·m with an X6. **Between two steps press a little
farther than the last one and come back.** Without that the gear first has to wind itself up through twice its friction,
and that looks like 1 to 4 ms of delay in an X6 (simulated).

The arm swings on the load cell after each step. Read the frequency f of that swing from the recording: the rig's own
delay, until 10 % of the step have arrived, is 0.072 ÷ f. Subtract it. At 116 Hz that is 0.6 ms. If the X4's rotor is
the heavy one, use the 160 mm hole for this test: the arm then swings at 56 Hz and not at 39.

### How much the gear gives

When a foot hits something, the rotor of the drive swings on and winds up its own gear. In simulated stumbles over a bar
of 30 to 45 mm this is the hardest load of the whole leg. How hard it gets depends on how much the gear gives. Bought
gears of this size suggest 8,600 N·m/rad (estimated), which is 0.14° at 21 N·m. The rig shows it with parts that are
there anyway:

1. While you calibrate the drive in setup A, record its angle together with the torque: slowly up and down between
   −21 and +21 N·m, also with an X6, and only for a second or two above 15 N·m.
2. Hang the load line into the other hole of the arm and do the same again. Where the bracket goes for each hole stands
   in [step 10](../../docs/guide/04-build-the-rig.md#step-10-the-lever-arm-and-the-load-cell-setup-a), point 7.
3. Draw the angle over the torque that the load cell shows. Let a be the slope with the 110 mm hole, b the slope with
   the 160 mm hole, both in degrees for each N·m.

The rig itself gives twice as much with the short lever as with the long one (6.6 and 13.2 kN·m/rad, calculated). So:

- **the gear gives 2 × b − a**, and with the estimate that is 0.0067° for each N·m,
- the rig gives a − b with the long lever, about 0.0044°,
- the play of the gear is the step in the angle where the torque goes through zero.

**If 2 × b − a comes out near zero, the drive reads its angle behind the gear.** Then it shows what the rig gives, and
the gear stays unknown. The maker's CAN manual does not say clearly on which side the angle is taken. Write that down as
well: the controller sees less of the rotor's swing then.

### Speed and braking

Do this with the disc, as the last test of a drive.

- **Braking.** Start with [the first braking](../../electrical/rig/README.md#the-first-braking), in small steps from
  5 rpm on: it shows whether the clamp burns the energy. Only then brake from close to the controller's limit, 83 rpm
  with an X4 and 107.8 rpm with an X6, with a little more torque each time, up to what the robot will use. Disc and
  rotor hold 2 to 6 J. The drive turns a part of that into heat and sends the rest back into the 48 V line, whose
  voltage the board reads. On the robot up to twelve drives do this at once.

**Never faster than these limits.** The maker allows an X4 83 rpm at 48 V, and the robot asks for no more. Beyond that
the drive may break.

### Slow and quiet movement

This robot has to show moods, not only walk. While it breathes, its joints turn by a few degrees per second
([simulated](../../docs/expression.md#gestures)). A drive that jerks or whines there spoils it. The rig shows that for
nothing: in the free setup the drive creeps at 3, 10 and 30 degrees per second in both directions, the program records
angle and current, and you listen from one meter away. If an X6 jerks or whines where an X4 does not, that counts in the
choice as well. The program is `python -m trike_bench quiet`, and
[chapter 9](../../docs/guide/09-test-the-motors.md#the-rest-of-the-scaling-and-the-test-that-listens) leads through it.

### Brake

Torque = force × 0.110 m, corrected by 0.26 N·m for the weight of the load line. The nut sets the torque, the load cell
tells you how large it really is. Turn the nut only with the power off. The friction of the gear takes its part before
the cork gets anything. So compare the torque at the cork **plus this friction** with what the amperes promise: 0.90 to
1.10 times is fine (our choice). Friction also grows with the speed, in a healthy gear by up to 0.1 N·m for each rad/s
(assumed). So the program accepts a little less at 30 rpm, and says how much more the gear takes there than at 5 rpm.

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

- **read**: a shop's price in a search result on that day. For the two drives it was the shop's own page, which said
  "In Stock". The other shops' pages could not be opened from where this was written. Check price, stock and size
  before you order.
- **records**: from this project's own notes.
- **estimated**: no price was seen. The list says what such a part usually costs.
- **Parts from sheet** are estimated from their size: material, length of the cut, threads and $5 for handling each
  piece. [`prices.py`](prices.py) shows the rates.

The owner approved this list on 24 December 2026, up to $3,000 for the whole rig with 8 % sales tax and $200 for
shipping, tools not included (D83). Four shops are asked first:
[the messages](../../hardware/triceratops_build/outreach/QUESTIONS_RIG_SHOPS_DRAFT.md).

Ask the shop before you order the drives:

- Which X6 does it ship? You need the X6-P20-60-E, not the X6-P20-50-E-L. Motor, data plug and adapter plate differ.
- Which firmware do the drives have? Write the version down.
- Are both EtherCAT cables of each drive in the box, and one RJ45 adapter plate for each kind of drive? The X4 needs
  V2.0, for a plug with 5 contacts. The X6-P20-60-E needs V1.0, for 4 contacts. EtherCAT is the second, faster data line
  of the drives. The rig does not use it, but [a later trial](../../hardware/plem_trial/README.md) does. Bought later,
  these small parts cost about $40.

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
| `PROFILE-S8-40x40x250`, `PROFILE-S8-40x40x320`, `PROFILE-S8-40x40x345` | 2 bars of 1 m, here 1 pack of 4 | 49.99 | 49.99 | 80.00 | [read, 2026-12-23](https://www.homedepot.com/p/335665143) | The offer does not say how wide the slot is: ask, it must be 8 mm. You cut the six pieces yourself. Two bars are left over. High: a profile shop that cuts to length, estimated |
| `BRACKET-S8-40` | 1 pack of 10 | 15.99 | 15.99 | 55.00 | [read, 2026-12-23](https://www.newegg.com/p/0ZD-02CT-01S53) | Without screws and nuts. How thick it is where the screws go through was not seen: ask. High: CAD 76.13 at bearingscanada.com, with 20 slot nuts and 20 screws |
| `SLOTNUT-S8-M8` | 1 pack of 25 | 11.99 | 11.99 | 37.45 | [read, 2026-12-24](https://www.walmart.com/ip/Uxcell-M8-Roll-in-Spring-T-Nut-with-Spring-Sheet-Carbon-Steel-for-3030-4040-Series-8mm-Slot-25-Pack/750063646) | High: five packs of 4 at $7.49, zoro.com G7572014. Try one nut in your profile before you open the rest |
| `INSULATOR-35-M8` | 1 pack of 4, with screws | 17.69 | 17.69 | 23.99 | [read, 2026-12-23](https://www.walmart.com/c/kp/standoff-insulator) | The link shows a list of offers. Take the one called SM-35 M8, 35 mm high. The SM-30 beside it is 30 mm high: wrong. With a data sheet: nVent ERIFLEX 548480, about $5.08 each at steinerelectric.com. High: 8 pieces |
| `PLYWOOD-18-610x610` | 1 panel 2 × 2 ft, 3/4 in | 15.89 | 16.21 | 26.83 | [read, 2026-12-24](https://homedepot.com/p/Columbia-Forest-Products-3-4-in-x-2-ft-x-2-ft-PureBond-Birch-Plywood-Project-Panel-4582/311925829) |  |
| `LUMBER-19x64x1300` | 1 board 1 × 3 in, 8 ft | 2.51 | 5.00 | 8.33 | estimated, 2026-12-24 | Seen only in packs: $25.08 and $28.17 for ten furring strips, $41.63 for five planed boards, homedepot.com |
| `PAINT-MATTE-BLACK` | 1 can, 12 oz | 4.76 | 7.26 | 9.59 | [read, 2026-12-24](https://www.homedepot.com/p/202315061) | Rust-Oleum High Heat, flat black, 7778830. Low: another listing of the same can. High: acehardware.com |
| `CLAMP-F-150` | 2 | 18.07 | 21.96 | 48.10 | [read, 2026-12-24](https://www.homedepot.com/p/DEWALT-6-in-600-lbs-Bar-Clamp-with-2-1-2-in-Throat-Depth-DWHT83827/303120291) | Do not buy them if you have two. Low: a pack of two from WEN, homedepot.com 305967725. High: Bessey TGJ2.506 |
| `SHEET-PC-405x405x4` | 1 sheet 16 × 16 × 3/16 in | 12.79 | 12.79 | 30.00 | [read, 2026-12-24](https://www.zoro.com/zoro-select-colorless-polycarbonate-polycarbonate-sheet-16-l-x-16-w-x-316-thick-bulk-ps-pc-322/i/G7863543/) | High: a local shop that cuts it to size, estimated |
| `LOADCELL-S-50KG` | 1 | 40.00 | 40.00 | 235.00 | [read, 2026-12-23](https://www.robotshop.com/products/phidgets-steel-s-type-load-cell-50kg-c3) | Phidgets FRC4163, class C3, M8, overload 75 kg, 3 m of cable. Its size was not seen: ask before you order. 60 to 88 mm high, at most 53 mm wide and 18 mm thick fits. High: Zemic H3-C3-50kg, 76.2 × 50.8 × 12.7 mm by its data sheet |
| `ROD-END-M8-MALE` | 2 | 14.32 | 14.32 | 40.00 | [read, 2026-12-23](https://123bearing.com/bearing-housing/rod-end/tsm/sa8-t-k) | SA8-T-K, $7.16 each. The T stands for a PTFE liner: without it the ball has play. High: a brand's part, estimated |
| `ISO4762-M8x16-8.8` | 1 pack of 100 | 12.00 | 18.29 | 28.39 | [read, 2026-12-24](https://www.zoro.com/zoro-select-m8-125-cylindrical-socket-head-cap-screw-16-mm-l-100-pk-sc22080160-100p1/i/G1553876/) | Class 12.9, does as well. Low: two small packs, estimated. High: 50 pieces, zoro.com G202507281 |
| `ISO4762-M8x30-8.8` | 3 packs of 4 | 4.00 | 11.25 | 15.69 | [read, 2026-12-24](https://zoro.com/midwest-fastener-m8-125-socket-head-cap-screw-black-oxide-steel-30-mm-length-4-pk-75984/i/G202508387) | This shop sells the pack only in threes. Low: six single ones, estimated. High: 100 pieces, zoro.com G0065838 |
| `ISO4762-M8x40-8.8` | 10 pieces | 2.00 | 9.30 | 15.95 | [read, 2026-12-24](https://www.zoro.com/8020-m8-125-socket-head-cap-screw-black-oxide-steel-40-mm-length-11-8540/i/G0817341/) | This shop sells them in tens. Low: two single ones, estimated. High: ten in stainless steel, zoro.com G1949818 |
| `TEENUT-M8` | 1 bag of 2 | 1.47 | 3.75 | 8.19 | [read, 2026-12-27](https://homedepot.com/p/Everbilt-M8-1-25-Zinc-Plated-Steel-T-Nut-2-Piece-per-Bag-803828/204281864) | Low: Everbilt 862928, the same store. High: ten with an 11 mm barrel, zoro.com G700934060. The barrel of the other two was not seen: measure it in the store |
| `ISO4762-M6x20-8.8` | 1 pack of 100 | 5.89 | 10.54 | 13.90 | [read, 2026-12-24](https://www.zoro.com/zoro-select-m6-100-socket-head-cap-screw-black-oxide-steel-20-mm-length-100-pk-m070000600020/i/G9464655/) | Class 12.9, does as well. Low: the same pack while it is on sale. High: two packs of 8, zoro.com G302507761 |
| `ISO4762-M4x20-12.9` | 1 pack of 100 | 8.00 | 20.49 | 20.49 | [read, 2026-12-24](https://www.zoro.com/zoro-select-m4-070-socket-head-cap-screw-socket-black-oxide-alloy-steel-20-mm-length-100-pk-m4c20kcs/i/G1277272/) | Low: a pack of 25, estimated |
| `ISO4762-M3x12-12.9` | 1 pack of 100 | 6.65 | 6.65 | 10.00 | [read, 2026-12-24](https://zoro.com/zoro-select-m3-050-socket-head-cap-screw-black-oxide-steel-12-mm-length-100-pk-m070000300012/i/G2341586) | Its class was not seen. The same series is class 12.9 at 14 mm: ask |
| `ISO4762-M3x14-12.9` | 1 pack of 100 | 3.39 | 3.39 | 25.00 | [read, 2026-12-24](https://zoro.com/zoro-select-m3-050-socket-head-cap-screw-black-oxide-steel-14-mm-length-100-pk-m070000300014/i/G2846645) | High: RS PRO 606-392, EUR 23.20 for 200 |
| `ISO4762-M3x20-12.9` | 1 pack of 100 | 6.95 | 6.95 | 10.00 | [read, 2026-12-24](https://www.zoro.com/zoro-select-m3-050-socket-head-cap-screw-black-oxide-steel-20-mm-length-100-pk-m070000300020/i/G9464585/) | As for M3 × 12: ask for the class |
| `ISO4017-M8x70-8.8` | 1 | 1.00 | 3.00 | 20.59 | estimated, 2026-12-24, [see](https://belmetric.com/m8x1-25-hex-bolt-steel-8-8-din-931-933/) | This shop sells single M8 bolts from $0.24. Ask for DIN 933, threaded up to the head: DIN 931 is wrong. High: 100 pieces, DIN 933, zoro.com G1973128 |
| `ISO4026-M8x20-45H` | 1 pack of 10 | 2.00 | 3.15 | 7.00 | [read, 2026-12-24](https://www.zoro.com/zoro-select-sckt-set-scrw-flat-m8x125mmx20mm-pk10-m512400800020/i/G0826865) | Stainless steel, does as well here. Low and high estimated |
| `ISO4035-M8-04` | 3 or a small pack | 2.00 | 4.00 | 12.19 | estimated, 2026-12-24, [see](https://www.zoro.com/zoro-select-jam-nut-m8-125-316-stainless-steel-not-graded-plain-4-mm-ht-50-pk-jn9xx00800-050p1/i/G2457043) | In US shops: jam nut M8, DIN 439, 4 mm high. High: this pack of 50 |
| `DIN985-M8-8`, `DIN985-M4-8` | 1 pack of 100 M8, one M4 | 3.00 | 9.50 | 12.00 | [read, 2026-12-24](https://www.zoro.com/i/G9009183/) | $9.15 for the M8, the rest is estimated. Low: four single nuts |
| `ISO7089-M3-200HV`, `ISO7089-M4-200HV`, `ISO7089-M8-200HV`, `DIN6797-A-M8` | packs of 20 | 4.00 | 9.00 | 16.00 | estimated, 2026-12-24 |  |
| `DIN9021-M8` | 1 pack of 100 | 3.95 | 6.79 | 8.30 | [read, 2026-12-24](https://www.zoro.com/i/G2296341/) | Low: the same pack in another listing. High: two packs of 8 at $4.15, zoro.com G702519623 |
| `ISO8734-3x20` | 1 pack of 10 | 9.89 | 9.89 | 12.00 | [read, 2026-12-24](https://www.zoro.com/zoro-select-dowel-pin-416ss-3-diax20mm-l-pk10-mdp15-8/i/G0341704/) | 416 stainless, hardened. This series is sold with HRC 36 to 42, softer than pins after ISO 8734, but hard enough (calculated). Harder: 100 pieces with HRC 52 to 62 for $27.59, zoro.com G3032985. The soft stainless ones for about half the price are not strong enough |
| `WOODSCREW-4x30`, `WOODSCREW-4x16` | 2 small packs | 4.00 | 8.00 | 12.00 | estimated, 2026-12-24 |  |
| `THREADLOCK-MEDIUM` | 1 tube, 6 ml | 5.94 | 6.39 | 10.99 | [read, 2026-12-24](https://www.homedepot.com/p/Loctite-0-2-fl-oz-Threadlocker-Blue-242-1773398/307999743) | Loctite 242. Low: heb.com. High: Loctite 243, walmart.com |
| `TAPE-WARNING-50` | 1 roll, 54 ft | 10.97 | 10.97 | 20.01 | [read, 2026-12-24](https://homedepot.com/p/Empire-2-in-x-54-ft-Adhesive-Marking-Tape-76-0050/308810458) |  |
| `TAPE-POLYIMIDE-12` | 1 roll, 1/2 in | 7.29 | 9.95 | 21.00 | [read, 2026-12-24](https://www.walmart.com/ip/JVCC-EGPF-01-Kapton-Polyimide-Film-Tape-1-2-in-x-36-yds-Amber-Transparent/173548636) | High: uline.com S-7595 |
| together |  | 308.39 | 384.45 | 893.98 |  |  |

**Only for the brake, setup C (extra)**

| Part | Order | Low | Likely | High | Price from | Note |
| --- | --- | --- | --- | --- | --- | --- |
| `CORK-COASTER-100x6` | 1 pack of 6 | 6.00 | 9.00 | 15.00 | estimated, 2026-12-23, [see](https://www.widgetco.com/products/1-4-x-4-round-cork-coasters-6-pack) | Right kind and size, but no price was seen. Five are left as spares |
| `F8-16M` | 1 | 5.99 | 10.49 | 16.50 | [read, 2026-12-24](https://www.zoro.com/ezo-thrust-bearing-8mmbore-dia-grooved-875lb-f8-16m/i/G2401546) | Low: one piece at walmart.com. High: ten pieces at lily-bearing.com |
| `DIESPRING-20x10x25-RED` | 1 | 3.00 | 7.00 | 15.00 | estimated, 2026-12-23, [see](https://www.berger-tools.co.uk/Die_Springs/R_-_Red_Die_Spring_Iso10243_-_Heavy_Load/PartPage/R20-025/) | GBP 1.30 there. What a US shop asks for one spring was not seen |
| `TAPE-DOUBLE-SIDED` | 1 roll | 4.00 | 6.00 | 10.00 | estimated, 2026-12-24 |  |
| together |  | 18.99 | 32.49 | 56.50 |  |  |

**Drives**

| Part | Order | Low | Likely | High | Price from | Note |
| --- | --- | --- | --- | --- | --- | --- |
| `RMD-X4-P36-36-E-L` | 1 | 269.00 | 269.00 | 400.00 | [read, 2026-12-24](https://myactuator.us/products/rmd-x-series/rmd-x4-p36-36-e-l) | The maker's US shop, in stock. Other shops: $379 with duty at openelab.com, $400 at aifitlab.com (24 Dec 2026) |
| `RMD-X6-P20-60-E` | 1 | 428.00 | 428.00 | 741.84 | [read, 2026-12-24](https://myactuator.us/products/rmd-x-series/rmd-x6-p20-60) | The maker's US shop, in stock. High: robotshop.com on 24 Dec 2026, US duty included. The maker's shop may send the X6-P20-50-E-L: ask first |
| together |  | 697.00 | 697.00 | 1,141.84 |  |  |

**The whole rig**

|  | Low | Likely | High |
| --- | --- | --- | --- |
| mechanics | 431 | 573 | 1,196 |
| brake, an extra | 19 | 32 | 56 |
| drives | 697 | 697 | 1,142 |
| electrics | 819 | 1,079 | 1,852 |
| sum | 1,966 | 2,381 | 4,246 |
| with 8 % sales tax and $200 for shipping | 2,323 | 2,772 | 4,786 |
| left of the $3,000 | 677 | 228 | −1,786 |

<!-- end: prices -->

**The likely sum stays below $3,000, but only by $228.** The X6 from another shop than the maker's uses that up alone.
So do any two of these: the X4 from another shop, a load cell for $235, a clamp for $232, a stop button for $143. The
high sum counts the dearest offer for every part, all at once.

If it gets too dear, save in this order: leave out the brake; borrow the two clamps; have the aluminium parts quoted by
two shops. The X4, the load cell and the rod ends go on to the leg, and the X6 to the robot. They are not lost. Two bars
of profile and three brackets are left over. Keep them for the next stand, for example that of the head.

## Files

| File | What it does |
| --- | --- |
| [`model.py`](model.py) | Every made part and every setup. Dimensions stand at the top. |
| [`bought.py`](bought.py) | Shapes of bought parts that only the rig has, and the sheets that fit |
| [`check.py`](check.py) | Do screws meet threads, does anything overlap or touch while it turns, can a laser cut it, is it strong enough? |
| [`calc.py`](calc.py) | The calculations below |
| [`leg_heat.py`](leg_heat.py) | How well the leg's plates cool a drive, to compare them with the rig's. Not part of the build |
| [`prices.yaml`](prices.yaml), [`prices.py`](prices.py) | The price list and its sums |
| [`pictures.py`](pictures.py) | The pictures for this page and for the guide |
| [`build.py`](build.py) | Writes the files for the workshop, the bill and the tables |

```bash
python -m cad.rig.check                 # about a minute
python -m cad.rig.build                 # checks, then writes what has changed
python -m cad.rig.build --check         # only says what is out of date
python -m cad.rig.calc                  # prints the tables below
python -m cad.rig.prices                # prints the price list
python -m cad.rig.leg_heat              # one to three minutes: how well the leg cools its drives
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
| Spacers on the output, friction | X6 | 37.8 N·m | 99 N·m | 2.6 | 1.6 | 12 × M4 |
| Arm or disc on the face plate, friction | X6 | 37.8 N·m | 180 N·m | 4.8 | 3.0 | 6 × M6 |
| Lever arm, bent and twisted | X6 | 13.6 MPa | 240 MPa | 17.6 | 11.1 | worst beside the outer hole |
| Upper M8 screw, bending | X6 | 96 MPa | 640 MPa | 6.7 | 4.2 | as if the washers did not help |
| Rod end | X6 | 236 N | 8,200 N | 34.7 | 21.9 | lowest static load found for this size |
| Lower bracket, bending | X6 | 38.8 MPa | 140 MPa | 3.6 | 2.3 | its ribs left out |
| Slot nut of the lower bracket | X6 | 592 N | 2,500 N | 4.2 | 2.7 | the bracket tips over its heel |
| Insulator, bending | X6 | 5.27 N·m | 45 N·m | 8.5 | 5.4 | strength of a smaller kind; that of SM-35 was not found |
| Insulators on their posts, friction | X6 | 150 N | 562 N | 3.7 | 2.4 | tightened by hand, 3 N·m assumed. The insulator and the slot nut both hold |
| Slot nut under a post | X6 | 392 N | 2,500 N | 6.4 | 4.0 | two brackets on each post |
| Rail screw in the board | X6 | 544 N | 3,125 N | 5.7 | 3.6 | against its preload at 5 N·m |
| Base board, bending between the rails | X6 | 1.51 MPa | 20 MPa | 13.2 | 8.3 | a strip 200 mm wide carries it |
| Face plate, bent by the brake's spring | X6 | 120 MPa | 240 MPa | 2.0 | does not count | setup C at 12 N·m with slippery cork |
| Center bolt, bent by the load line and pulled by the spring | X6 | 73.4 MPa | 640 MPa | 8.7 | does not count | the same |

**Error of the torque reading** (N·m)

| Source | X4 at 8.5 N·m | X4 at 21 N·m | X6 at 12 N·m | X6 at 37.8 N·m |
| --- | --- | --- | --- | --- |
| load cell, 0.1 % of its range | 0.054 | 0.054 | 0.078 | 0.078 |
| its zero, 10 K warmer than when it was zeroed | 0.027 | 0.027 | 0.039 | 0.039 |
| calibration with known weights, 0.2 % | 0.017 | 0.042 | 0.024 | 0.076 |
| lever length, 0.4 mm of play in the screw holes | 0.031 | 0.076 | 0.030 | 0.095 |
| load line 2° out of square | 0.005 | 0.013 | 0.007 | 0.023 |
| weight of the arm, corrected to 5 % | 0.018 | 0.018 | 0.024 | 0.024 |
| friction in the upper rod end | 0.061 | 0.152 | 0.060 | 0.188 |
| all together, one reading | 0.095 | 0.186 | 0.116 | 0.242 |
| all together, mean of loading and unloading | 0.074 | 0.115 | 0.100 | 0.160 |

One reading is good to 1.1 % (X4, 8.5 N·m), 0.9 % (X4, 21 N·m), 1.0 % (X6, 12 N·m), 0.6 % (X6, 37.8 N·m). The mean of
loading and unloading is good to 0.9 %, 0.5 %, 0.8 %, 0.4 %.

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

| Rotor | Inertia at the output (kg·m²) | Torque | rad/s² without disc | with disc | ms to 60 rpm | Errors of the accelerations count | Error of the result |
| --- | --- | --- | --- | --- | --- | --- | --- |
| X4, a tenth of the maker's figure | 0.0106 | 1.5 N·m | 139 | 25 | 45 and 249 | × 1.2 | 1.8 % |
| X4, maker's figure | 0.1063 | 3 N·m | 28 | 19 | 223 and 325 | × 3.2 | 4.5 % |
| X6, maker's figure | 0.0254 | 3 N·m | 117 | 40 | 54 and 155 | × 1.5 | 2.2 % |

Each acceleration is taken as known to 1 % (assumed). With 3 % the error of the result is three times as large. The
maker's figure for the X4 can be read in two ways, as it stands or as a tenth of it. This test decides even then.

**The disc at speed, and after a stop**

| Rotor | Speed | How it gets there | Energy (J) | Keeps turning after a stop (s) |
| --- | --- | --- | --- | --- |
| X4, a tenth of the maker's figure | 83 rpm | the controller's limit | 2.2 | 2.6 |
| X4, a tenth of the maker's figure | 124.5 rpm | the controller switches the drive off | 5.1 | 3.9 |
| X4, a tenth of the maker's figure | 222 rpm | nothing holds the drive back | 16.1 | 6.9 |
| X4, maker's figure | 83 rpm | the controller's limit | 5.9 | 6.7 |
| X4, maker's figure | 124.5 rpm | the controller switches the drive off | 13.2 | 10.1 |
| X4, maker's figure | 222 rpm | nothing holds the drive back | 41.9 | 18.0 |
| X6, maker's figure | 107.8 rpm | the controller's limit | 4.7 | 0.5 |
| X6, maker's figure | 161.7 rpm | the controller switches the drive off | 10.6 | 0.8 |
| X6, maker's figure | 176 rpm | nothing holds the drive back | 12.6 | 0.9 |

The rim moves at 2.7 m/s when the controller switches off, and at 3.7 m/s if nothing holds the drive back. After a stop
only the drive's own friction brakes the disc (0.2 N·m in an X4, 1.6 N·m in an X6, maker). The last speed is calculated:
the maker's speed without load times 48 V over the drive's rated voltage.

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

Assumed: for each degree that it is warmer than the room, a square meter of painted plate gives off 9 W, one of clear
anodized plate, as on the leg, 8 W and one of bare metal 5.5 W. The spots that stay without paint count as painted,
which is 3 % too much at most. The drive's own case adds about 0.2 W/K.

| Hold at 0 rpm | Heat in the copper | Plate warmer than the room | 63 % of that after | If the plate were bare |
| --- | --- | --- | --- | --- |
| X4, 8.5 N·m | 17 W | 26 K | 14 min | 35 K |
| X6, 12 N·m | 26 W | 40 K | 19 min | 54 K |

The same drive on the leg:

| Place | Drive | Mount to air, case included (W/K) | Torque that it holds | With the plates at their worst | With no resistance in the drive as well |
| --- | --- | --- | --- | --- | --- |
| the rig | X4 | 0.68 | 100 % | 100 % | 100 % |
| the rig | X6 | 0.66 | 100 % | 100 % | 100 % |
| hip pitch | X4 | 0.56, at worst 0.55 | 96 % | 96 % | 90 % |
| hind knee | X4 | 0.51, at worst 0.47 | 94 % | 93 % | 83 % |
| hind knee | X6 | 0.52, at worst 0.48 | 93 % | 91 % | 86 % |
| roll | X4 | 0.39, at worst 0.36 | 89 % | 87 % | 73 % |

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
| rails, twisted | 0.56 | 0.48 | 0.48 |
| insulators | 0.06 | 0.10 | 0.10 |
| lever arm | 0.11 | 0.25 | 0.25 |
| all together | 1.84 | 1.95 | 1.95 |
| as stiffness at the output (kN·m/rad) | 7 | 13 | 13 |

| Rotor on the locked arm | Lever | Swings at (Hz) | 10 % of a step reaches the cell after (ms) |
| --- | --- | --- | --- |
| X4, a tenth of the maker's figure | 110 mm | 116 | 0.6 |
| X4, a tenth of the maker's figure | 160 mm | 164 | 0.4 |
| X4, maker's figure | 110 mm | 39 | 1.8 |
| X4, maker's figure | 160 mm | 56 | 1.3 |
| X6, maker's figure | 160 mm | 111 | 0.6 |

<!-- end: calculations -->

## Limits

- **No load above about 30 rpm.** The brake would get too hot, and nothing else on the rig can take power from a drive
  that turns.
- **One X4 and one X6.** How much two drives of the same kind differ stays unknown until the leg's drives arrive.
- **No test on a plastic mount.** Work it out from the temperatures.
- **The rig's own delay** is up to 1.8 ms. Differences of less than about 0.3 ms cannot be seen (estimated).
- **Shocks** are not covered: no drop tests, no hammering, no running into a hard stop.
- **The stop button cuts the power, it does not brake.** With an X4 the disc may keep turning for 10 seconds, and for
  18 if the controller had let it run away.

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
3. **Load cell.** The one in the price list was not seen with its size. Ask before you order: 60 to 88 mm high, at most
   53 mm wide and 18 mm thick, threads at least 12 mm deep. How far it bends is assumed, 0.35 mm at its rated load, and
   that makes up over a third of the arm's give.
4. **Insulators.** Two makers give threads 10 and 11 mm deep. The rig needs 9. How strong this size is was not found:
   the factor of 8.5 uses the strength of a smaller kind.
5. **Cork.** Friction of 0.25 to 0.5, wear, smell and grabbing are guesses. One table gives 0.35 for cork on iron. Try
   the brake with an X4 and 3 N·m first.
6. **Holes from a laser** may be up to a few tenths of a millimeter off or tapered. Not checked with a shop. Try each
   screw and pin by hand before you put the parts together.
7. **Heat.** 9 W/m²K for a painted plate, 8 for an anodized one and 5.5 for a bare one come from the usual formulas for
   still air and from tables of emissivity. The hold test measures the first of them.
8. **Slot joints and screws** are taken as rigid. The real frame is softer, so the arm swings more slowly than
   calculated. A second calculation with all beams in space gave 10 to 30 % more give. The delay test measures it.
9. **Profile.** The shop in the price list does not say how wide the slot is. It must be 8 mm.
10. **The leg's plates.** How well they cool is known only from [`leg_heat.py`](leg_heat.py), calculated for the leg as
    it is drawn now. Run it again when its plates change: [`calc.py`](calc.py) reads the result from
    [`cad/leg/heat.json`](../leg/heat.json). On the finished leg the drive's own sensor will show whether it is right.
11. **Speed.** What an X4 does above 83 rpm at 48 V stays open until somebody decides to risk one drive for it.

## Other motors on this rig

The face plate has six M6 threads on a circle of 80 mm. The insulators hold any plate with four 9 mm holes in a square
of 130 mm. So one new plate and one new pair of spacers bring another motor onto the rig, for example a servo for the
head or the tail of the robot ([`robot/expression.yaml`](../../robot/expression.yaml)). Neither is drawn yet. Those
servos make 2 N·m at most. Take a smaller load cell for them, for example 5 kg: the one of 50 kg errs by 0.06 N·m in the
110 mm hole.

- **Does the head stay up without power?** That hangs on the friction in the servo's gear, and nobody has measured it
  ([plan for expression](../../docs/expression.md#without-power-everything-stays-where-it-is)). Fit the lever arm level,
  without the load line, and leave the servo without power. Hook a luggage scale into the 110 mm hole. Pull straight up
  until the arm moves, then straight down. Half the sum of both forces times 0.11 m is the friction. If the arm sinks by
  itself, the friction is less than 0.1 N·m (calculated from its weight).
- **The red button must stop the servo too.** These servos take 12 V or 5 V, and the box of chapter 5 gives 48 V.
  [It has room for a converter](../../electrical/rig/README.md#room-for-a-servo-of-the-head-or-the-tail) behind the
  contactor. With a supply of its own the red button does not reach the servo. Then plug that supply into the switched
  strip: its switch is the stop.

## Sources

- **Drives:** the maker's 3D models, data sheets and motor tables, read with
  [`cad/common/fetch_maker_files.py`](../common/fetch_maker_files.py). X4: data sheet of 8 August 2026. X6: motor table
  of 3 September 2026. Both give the moment of inertia without saying on which side of the gear.
- **Load cell:** [Phidgets' guide](https://phidgets.com/docs/Load_Cell_Guide) and
  [a shop's page](https://www.active-robots.com/steel-s-type-load-cell-50kg-c3.html) for creep, overload and cable.
  [Transcell BSA](https://www.transcell.com/wp-content/uploads/BSA-V18.7.pdf) and
  [Zemic H3](https://www.zemiceurope.com/media/Documentation/H3_Datasheet.pdf) for others that fit.
- **Profile:** [item, profile 8 40 × 40 light](https://www.item24.com/en-us/profile-8-40x40-light-natural-2633) for its
  stiffness against twisting and for the pull that its slot takes.
- **Insulators:** sizes from [Baoan](https://baoanjsc.com.vn/products/standoff-busbar-insulator-china-sm-series-SM-35_524828_en.aspx)
  and [Tobins](https://www.tobins.com.au/TechInfo/SM_Busbar_Insulators.pdf), which also gives 27 N·m for the M8 screws.
- **Friction of cork:** [table at Engineers Edge](https://engineersedge.com/coeffients_of_friction.htm).
- **Die spring:** [Berger Tools R20-025](https://www.berger-tools.co.uk/Die_Springs/R_-_Red_Die_Spring_Iso10243_-_Heavy_Load/PartPage/R20-025/).
- **Emissivity:** [table at The Engineering ToolBox](https://www.engineeringtoolbox.com/emissivity-coefficients-d_447.html),
  0.77 for anodized aluminium, 0.09 for bare sheet.

All but the maker's files were read in search results, not on the pages themselves. Check them against the data sheet of
what you buy.
