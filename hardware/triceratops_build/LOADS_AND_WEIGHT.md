# How heavy the robot may be, and how hard its legs work

For everybody who draws a part of this robot, buys its motors or puts it together.

**Nothing has been built or measured.** The robot stands, walks and stumbles in a computer. The text says where a number
comes from: **simulated**, **calculated**, **estimated** or from a **maker**.

![Weight of the robot and temperature of its warmest motor](loads_and_weight/heat.png)

## In short

- **The motors decide how heavy the robot may be, not the metal.** A walking robot leans on its motors without a pause,
  and that warms them. The warmest ones bend the knees.
- **As light as its budget the robot walks well.** With everything on board it weighs 18.6 kg, and in 19 of 20 walks its
  warmest motor stays below 69 °C. The controller warns at 75 °C and stops at 85 °C.
- **With the electric parts that are chosen so far it weighs 20.5 kg, and that is too much:** 79 °C, in the worst walk
  90 °C.
- **The best way out saves money: the small motor X4 at the front knees too.** It takes away $318 and 1.0 kg. The robot
  then has one kind of motor, and 19 of 20 walks stay below 76 °C. Lighter electric parts do about the same for $530.
  [If the body gets heavier than its budget](#if-the-body-gets-heavier), the robot needs both.
- **On rough ground such a robot needs breaks,** with X4 as with X6 at the front knees. Only with the large motor X6 at
  all four knees it can go on and on.
- **All of this hangs on one number that nobody has measured:** the 8 N·m that an X4 holds for long, by its maker. The
  [motor rig](../../cad/rig/README.md) will tell. **Do not buy motors for the knees before.**
- **The center of mass belongs 24 to 28 mm ahead of the middle between front and hind hips.** Further back the knees get
  hot, further forward the steps lose their rhythm. [Two bathroom scales](#two-bathroom-scales-show-it) show where it
  is.
- **Walking asks little of the metal. A stumble asks for much more,** and the gears inside the motors are the weakest
  link in it.

| Word | What it means here |
| --- | --- |
| X4, X6 | the two sizes of motor. An X4 weighs 0.36 kg and costs $269, an X6 weighs 0.82 kg and costs $428 (maker, 24 December 2026) |
| Knee | in the front legs it is often called the elbow |
| Budget | what every part may weigh, so that the robot comes to 18.6 kg |
| Everything on board | the robot carries [parts for its expression](../../docs/expression.md#mass) in head, chest, back and tail. 0.78 kg of them are planned, 1.20 kg is the most |
| Rhythm | how evenly the left and the right feet take turns: 1.00 is perfect. Below 0.75 a walk does not pass the test of mesozoic-labs |

## Which motors, and which electric parts

Four choices cost money: the motors at the front knees, those at the hind knees, two contactors and a circuit board.
**The cheapest one comes first.** Measure an X4 on the rig, then take the first line whose torque it holds.

<!-- made by simulation/weight.py: choice -->

| Motors at the front / hind knees | Electric parts | Costs | Robot | An X4 must hold on the rig | Average walk | 19 of 20 walks stay below | Average walk over bumps of 10 mm |
| --- | --- | --- | --- | --- | --- | --- | --- |
| X4 / X4 | chosen | about $318 less | 19.5 kg | **8.0 N·m** | 68 °C | 76 °C | 88 °C |
| X6 / X4 | chosen | as planned | 20.5 kg \* | **8.3 N·m** | 70 °C | 79 °C | 84 °C |
| X4 / X4 | chosen, two of them lighter | about $212 more | 18.5 kg | **7.6 N·m** | 64 °C | 71 °C | 83 °C |
| X6 / X6 | chosen | about $318 more | 21.5 kg \* | **6.8 N·m** | 55 °C | 64 °C | 62 °C |
| X6 / X4 | chosen, two of them lighter | about $530 more | 19.5 kg | **7.9 N·m** | 66 °C | 74 °C | 79 °C |
| X6 / X6 | chosen, two of them lighter | about $848 more | 20.5 kg \* | **6.6 N·m** | 54 °C | 61 °C | 60 °C |
| X6 / X4 | as light as the budget |  | 18.6 kg | **7.4 N·m** | 63 °C | 69 °C | 74 °C |
| X4 / X4 | as light as the budget |  | 17.6 kg | **7.2 N·m** | 61 °C | 67 °C | 78 °C |

<!-- end: choice -->

Simulated with everything on board. The temperature is that of the warmest motor after more than half an hour of the
same walk in a room of 30 °C (calculated). In a room of 20 °C it is 10 °C lower. "Must hold" means: 19 of 20 walks then
stay below the 75 °C at which the controller warns. Costs are compared with the plan, without tax and shipping.

\* **Heavier than the 20.4 kg that the hind leg was checked for.** At 20.5 kg every place of [the
leg](../../cad/leg/README.md#strength) still keeps its safety factor. At 21.5 kg the bearing inside the pitch motor, the
screws of the yoke and the upper link miss theirs by 1 to 3 %, and the bumper at the knee gets too small for a fall
(calculated). So make the leg a little stronger before you choose that line.

- **X4 at the front knees:** on a flat floor front and hind knees are then equally warm. You give away five things:
  - *Long walks on rough ground.* Over bumps the front knees work hardest, and an X4 there gets
    [about 5 °C warmer](#when-the-ground-is-rough-or-something-is-wrong) than the warmest motor of the heavier robot.
  - *Strength in reserve.* For a moment an X4 pulls half as strong as an X6: 18.9 instead of 37.8 N·m at a knee. This
    walk needs 17, gestures and getting up need 8. A hard landing takes all of it, and the robot still stands.
  - *Speed.* An X4 turns at 83 rpm at most, an X6 at 108. This walk needs 51. A trot may need more.
  - *A strong gear.* A stumble brings a front knee up to 59 N·m. For a moment the maker allows an X6 60 N·m, an X4 only
    30. Hips and hind knees have [this problem](#how-hard-the-legs-are-hit) with every choice.
  - *A paw for minutes.* One front leg then carries both, and
    [an X4 gets too warm if that lasts](#how-hard-the-legs-are-hit).
- **Lighter electric parts:** two lighter contactors for about $200, and one circuit board in place of the parts on a
  rail for about $330 (estimated). They take 1.0 kg away. The maker of the contactors has not confirmed that they may
  switch this direct current, and nobody has designed the board.
- **X6 at the hind knees** cool them for good. The warmest motor then sits at a hind hip, and [rough
  ground](#when-the-ground-is-rough-or-something-is-wrong) does no harm. But they add 1.0 kg, and they have to hold 9.4
  N·m on the rig themselves, or 8.8 with the lighter electric parts. The 12 N·m that the simulation counts with come
  from the maker's paper on a sister model.

### If the body gets heavier

The budget gives the body 0.80 kg. Nobody has drawn it yet. With holders, covers and screws it may well come to 2 kg
(estimated). The same choices in a body of 2.05 kg, which uses up what is held back for surprises (simulated, 54 walks
each, everything on board):

<!-- made by simulation/weight.py: body -->

| Motors at the front / hind knees | Electric parts | Robot in a body of 2.05 kg | An X4 must hold on the rig | Average walk | 19 of 20 walks stay below |
| --- | --- | --- | --- | --- | --- |
| X4 / X4 | chosen | 20.5 kg \* | **8.6 N·m** | 72 °C | 82 °C |
| X6 / X4 | chosen | 21.5 kg \* | **8.9 N·m** | 75 °C | 86 °C |
| X4 / X4 | chosen, two of them lighter | 19.5 kg | **8.1 N·m** | 68 °C | 76 °C |
| X6 / X6 | chosen | 22.5 kg \* | **7.3 N·m** | 58 °C | 67 °C |
| X6 / X4 | chosen, two of them lighter | 20.5 kg \* | **8.4 N·m** | 70 °C | 80 °C |
| X6 / X6 | chosen, two of them lighter | 21.5 kg \* | **6.8 N·m** | 56 °C | 63 °C |

<!-- end: body -->

- **The choice of motors stays the same:** X4 at all four knees are still the cheapest way. At 20.5 kg every place of the
  leg keeps its safety factor.
- **The choice of the electric parts does not.** With those of today an X4 would have to hold 8.6 N·m, more than the 8.0
  that its maker promises at 10 rpm. With the two lighter ones it is 8.1, just at the limit.
- **So draw the body first,** as light as you can. Buy no lighter contactors and design no circuit board before its
  weight is known.

### How heavy may the robot be?

Each kilogram warms the warmest motor by 4 to 5 °C, no matter in which part it sits (simulated). So this is what the
rig's answer means:

<!-- made by simulation/weight.py: allowed -->

| An X4 holds on the rig | Robot with X6 in front | Robot with X4 in front |
| --- | --- | --- |
| 9.0 N·m | 21.8 kg | 21.4 kg |
| 8.5 N·m | 20.8 kg | 20.3 kg |
| 8.0 N·m | 19.8 kg | 19.3 kg |
| 7.5 N·m | 18.8 kg | 18.2 kg |
| 7.0 N·m | 17.8 kg | 17.2 kg |

<!-- end: allowed -->

Calculated from the simulated walks, X4 at the hind knees, everything on board. A robot with the planned parts only is
0.4 kg lighter.

**A stiffer walk is not cooler.** That is one that pushes its joints harder towards their places (280 or 320 instead of
235 N·m/rad). But it bears disturbances better: with 275 N·m/rad 5 instead of 1 of 12 walks pass under hard pushes
(simulated, the robot of the budget with the planned parts).

### How sure is that?

One thing is changed at a time. Each cell shows what 19 of 20 walks stay below, then the worst walk:

<!-- made by simulation/weight.py: sure -->

| What is different | X4 / X4, chosen | X6 / X4, chosen | X6 / X6, chosen | X6 / X4, budget |
| --- | --- | --- | --- | --- |
| Nothing: all walks, as above | 76 °C, 96 °C | 79 °C, 90 °C | 64 °C, 69 °C | 69 °C, 77 °C |
| Only walks 1 to 54 | 77 °C, 80 °C | 80 °C, 83 °C | 63 °C, 65 °C | 70 °C, 73 °C |
| Only walks 55 to 108 | 77 °C, 96 °C | 80 °C, 90 °C | 64 °C, 69 °C | 70 °C, 77 °C |
| Only walks 109 to 162 | 74 °C, 76 °C | 76 °C, 78 °C | not simulated | 68 °C, 69 °C |
| The first 54, and heavy rotors in every X4 (0.106 instead of 0.039 kg·m²) | 82 °C, 86 °C | 87 °C, 92 °C | 68 °C, 73 °C | 78 °C, 83 °C |
| The rod of a knee loses 20 % instead of 10 | 88 °C, 114 °C | 92 °C, 106 °C | 66 °C, 80 °C | 79 °C, 89 °C |
| The motors hold 10 % less than their makers promise | 86 °C, 112 °C | 90 °C, 104 °C | 72 °C, 78 °C | 78 °C, 88 °C |
| They hold 10 % more | 68 °C, 85 °C | 70 °C, 79 °C | 58 °C, 62 °C | 62 °C, 69 °C |

<!-- end: sure -->

- **The motor itself is the largest unknown.** Its maker promises 8.5 N·m at rest and 8.0 at 10 rpm, and the
  temperatures here count with 8.0. 10 % less torque count as much as 2 kg.
- **The [motor rig's page](../../cad/rig/README.md#what-the-answers-decide) asks for more:** 8.0 instead of 7.4 N·m for
  a robot of 18.5 kg. It counts the single worst of 54 walks of December 2026, this page what 19 of 20 walks need.
- **The worst walk is a matter of luck.** Each set of 54 walks has another one. The 96 °C belong to a single walk. Its
  robot leaned on one front foot and on the hind foot across from it, so one front knee did too much of the work.
- **The number for 19 of 20 walks is good to about 2 °C,** or 0.2 N·m on the rig (calculated from the scatter of the
  walks).
- **Each walk has its own robot.** It weighs up to 0.5 kg more or less than the table says, and its center of mass sits
  up to 3 mm further forward or back, because nobody builds exactly what is drawn.
- **This walk is written by hand.** A trained one can be better or worse. Whoever trains it should look at the torque of
  the knees from the first day.

### When the ground is rough, or something is wrong

24 walks for each cell: how warm the warmest motor gets on average if the walk goes on like that, and how many walks
pass the test of mesozoic-labs (simulated, everything on board):

<!-- made by simulation/weight.py: conditions -->

| What it has to cope with | X4 / X4, chosen | X6 / X4, chosen | X6 / X4, budget |
| --- | --- | --- | --- |
| Nothing: the walks above | 68 °C, 153 of 162 | 70 °C, 153 of 162 | 63 °C, 159 of 162 |
| 2 kg more on its back | 78 °C, 21 of 24 | 82 °C, 22 of 24 | 73 °C, 22 of 24 |
| Zero points of the joints wrong by up to 1° | 78 °C, 18 of 24 | 80 °C, 18 of 24 | 70 °C, 20 of 24 |
| Motors that hold their place only 60 % as stiffly | 84 °C, 5 of 24 | 87 °C, 3 of 24 | 72 °C, 8 of 24 |
| Its highest speed all the time | 71 °C, 24 of 24 | 71 °C, 24 of 24 | 64 °C, 24 of 24 |
| A hard push from any side every 5 s | 75 °C, 13 of 24 | 77 °C, 15 of 24 | 69 °C, 10 of 24, 1 fell |
| Hills and hollows, up to 6° steep | 97 °C, 18 of 24 | 91 °C, 20 of 24 | 80 °C, 22 of 24 |
| Bumps of 10 mm | 88 °C, 22 of 24 | 84 °C, 22 of 24 | 74 °C, 24 of 24 |
| Bumps of 20 mm | 99 °C, 16 of 24 | 93 °C, 16 of 24 | 82 °C, 18 of 24 |

<!-- end: conditions -->

- **On rough ground the knees work harder, above all the front ones.** With the electric parts that are chosen so far
  the robot then needs a break after 5 to 20 minutes (estimated), with X4 as with X6 in front. The one with X4 gets 5 °C
  warmer there, but stays 2 °C cooler on a flat floor, because it is 1 kg lighter (the same walks compared).
- **"Bumps" means an uneven floor all the way,** a lawn or gravel. A door sill now and then does not count.
- **Weight counts everywhere.** Over bumps of 10 mm the average walk of the budget's robot stays below the warning.
- **Set the zero points with care.** Joints that are off by up to 1° cost 7 to 10 °C, almost as much as 2 kg on the
  back.
- **The motors have to be as stiff as they are told to be.** At 60 % most walks lose their rhythm. The motor rig
  measures [what the numbers mean](../../cad/rig/README.md#what-it-answers): two scales in the maker's manual differ by
  a factor of 2.
- **Hard pushes** spoil the rhythm of about half of the walks. One of 72 ended with a fall.

## Where the weight has to sit

![Balance, temperature and rhythm](loads_and_weight/balance.png)

**The rule: after every change of parts put the battery so that the center of mass lies 24 to 28 mm ahead of the middle
between front and hind hips.** With an X4 at the front knees it is 22 to 26 mm. Share of the walks that go wrong
(simulated, the robot of the budget; no robot fell):

<!-- made by simulation/weight.py: rule -->

| Center of mass, mm ahead | X6 in front: a motor above 75 °C | the rhythm is lost | X4 in front: a motor above 75 °C | the rhythm is lost |
| --- | --- | --- | --- | --- |
| less than 20 | 65 % | 0 % |  |  |
| 20 to 22 | 6 % | 0 % | 0 % | 0 % |
| 22 to 24 | 3 % | 0 % | **0 %** | **0 %** |
| 24 to 26 | **1 %** | **0 %** | **0 %** | **5 %** |
| 26 to 28 | **0 %** | **3 %** | 0 % | 10 % |
| 28 to 30 | 0 % | 9 % | 0 % | 5 % |
| 30 to 32 | 0 % | 8 % |  |  |
| 32 or more | 0 % | 26 % |  |  |

<!-- end: rule -->

- **Too far back:** the robot rocks more from side to side, and the hind knees carry too much.
- **Too far forward:** in slow walks left and right feet no longer take turns.
- **The rule belongs to this walk.** Another one may want another balance. So let the battery move.

### Two bathroom scales show it

![The robot on two bathroom scales](loads_and_weight/scales.png)

You need two bathroom scales of the same height, two stiff boards of 20 × 40 cm, a tape measure and the twelve zero pins
of the legs.

1. **Take the power away.** The battery stays in its place, but unplugged.
2. **Hold the robot from above** with the straps of its frame, a hand's width above the floor. Push the zero pins into
   hips and knees of all four legs, so that nothing can bend.
3. **Put a board on each scale** and set both scales to zero.
4. **Lower the robot:** both front feet on one board, both hind feet on the other. The straps hang loose, but stay on.
5. **Measure L,** the distance from the middle of the front feet to the middle of the hind feet. It should be 520 mm.
6. **Write down both weights.** Then let the scales change places, and take the mean of both results.

The center of mass lies so many millimeters ahead of the middle:

    ahead = L / 2 × (front − hind) / (front + hind)

For example 10.2 kg in front and 7.9 kg behind: 520 / 2 × 2.3 / 18.1 = 33 mm. That is too far forward. **24 to 28 mm are
54.6 to 55.4 % of the weight on the front feet.**

How exact is it? (calculated for a robot of 18.2 kg)

<!-- made by simulation/weight.py: scales -->

| What is wrong | The result is wrong by |
| --- | --- |
| Each scale shows steps of 0.1 kg | 1.4 mm |
| One scale shows 0.2 kg too much, the other 0.2 kg too little | 5.7 mm |
| The same, but the scales have changed places, and you take the mean of both results | 0.0 mm |
| L is measured 5 mm too long | 0.3 mm |
| One scale stands 5 mm higher than the other | 2.7 mm |

<!-- end: scales -->

So let the scales change places. Then about 2 mm of error are left, which is good enough for a range of 4 mm. In a
[test of 43 bathroom scales](https://bmcpublichealth.biomedcentral.com/articles/10.1186/1471-2458-13-1194) they differed
by about 0.2 kg from each other at 10 kg (read in the summary only). One scale is enough, too: put a block of the same
height under the other feet, and weigh twice.

### Where the battery goes

Middle of the battery, in millimeters ahead of the middle between front and hind hips (calculated for the robot of the
budget with X6 in front; below zero: behind it). 100 mm of battery move the center of mass by 6 mm.

<!-- made by simulation/weight.py: battery -->

| On board for expression | Robot | Center of mass ahead with the battery at −4 mm | Battery for 24 mm | Battery for 28 mm |
| --- | --- | --- | --- | --- |
| nothing | 17.4 kg | 20 mm | +53 mm | +117 mm |
| the planned parts | 18.2 kg | 28 mm | −75 mm | −8 mm |
| everything | 18.6 kg | 24 mm | +1 mm | +69 mm |
| only tail and back | 17.9 kg | 12 mm | +194 mm | +260 mm |
| only the head | 17.7 kg | 27 mm | −59 mm | +6 mm |

<!-- end: battery -->

- **One place serves the planned parts and everything:** 4 mm behind the middle. There the battery stands in the
  simulation.
- **If only back and tail are filled, no place helps.** The battery would have to stand where the front hips are.
- **Without anything for expression** it belongs 57 mm further forward.
- **Motors move the balance too.** Two X4 at the front knees instead of X6 put it 8 mm further back, two X6 at the hind
  knees 12 mm.

## What every part may weigh

![Where the weight goes](loads_and_weight/budget.png)

<!-- made by simulation/weight.py: budget -->

|  | kg | mm ahead | How sure | With the electric parts that are chosen so far |
| --- | --- | --- | --- | --- |
| Four legs, without motors | 3.85 | -0 | drawn, or from a maker and estimated |  |
| Motors in the legs | 3.80 | 33 | drawn, or from a maker |  |
| Power and safety | 1.45 | 29 | aim: nobody has designed it | 2.89 |
| Motors that swing the legs sideways, at the hips | 1.44 | 0 | drawn, or from a maker |  |
| Battery with its holder | 1.09 | -4 | aim: nobody has designed it | 1.13 |
| Four hip modules, without motors | 0.95 | -0 | drawn, or from a maker |  |
| Head and neck | 0.86 | 363 | drawn, or from a maker and estimated |  |
| Body: one closed box, with ports, skids and handles | 0.80 | 10 | aim: nobody has designed it |  |
| Shell, skin and bumpers of the body | 0.80 | 3 | aim: nobody has designed it |  |
| Wires, along the legs too | 0.75 | 10 | aim: nobody has designed it | 1.19 |
| Computer, boards, camera, sensors | 0.58 | -24 | drawn, or from a maker and aim: nobody has designed it | 0.61 |
| Tail with its motors | 0.32 | -435 | drawn, or from a maker and estimated |  |
| Held back for surprises | 0.31 | 0 | aim: nobody has designed it |  |
| Skin on the legs | 0.28 | -15 | estimated |  |
| Cooling | 0.10 | 169 | aim: nobody has designed it |  |
| **The robot without anything for expression** | **17.38** | 20 |  | **19.33** |
| Planned for expression | 0.78 |  | estimated |  |
| **The robot that walks here** | **18.16** | 28 |  | **20.11** |
| Rest of the reserve | 0.42 |  | room for more |  |
| **Everything on board** | **18.58** | 24 |  | **20.53** |

<!-- end: budget -->

Calculated. "mm ahead" is where the middle of the group lies, seen from the middle between front and hind hips.

- **Only the hind legs are drawn.** The front legs are derived from them. Body, shell and wires are aims.
- **The electric parts do not fit.** Most of what they weigh too much is in contactors, relays, fuses and wires.
- **The body will hardly stay at 0.80 kg.** [What 2 kg would change](#if-the-body-gets-heavier).
- **0.31 kg are held back for surprises.** That is 4 % of what nobody has drawn yet: thin. Take nothing from it without
  asking.
- **Nobody takes from the 1.20 kg for expression.** A robot that shows no mood is not this robot.
- **Weight in the hips and thighs warms the motors as much as weight in the body** (simulated). Below the knee it counts
  less for the heat, but more when a foot hits something.

## How hard the legs are hit

**Standing, gestures, a hard landing and a power failure** ask less of the metal than a stumble. Simulated for the
chosen electric parts and everything on board, with X4 and with X6 at the front knees. The temperature is what the
warmest motor would reach after more than half an hour in a room of 30 °C (calculated):

<!-- made by simulation/weight.py: events -->

| The robot | Weight, front knees | Warmest motor if it lasts for long | Hardest pull of a drive | Hardest push on a stop | Hardest push on a foot |
| --- | --- | --- | --- | --- | --- |
| It stands still | 19.5 kg, X4 | 54 °C, hind knee | 4 N·m, hind knee | none | 52 N, front |
| It stands still | 20.5 kg, X6 | 55 °C, hind knee | 4 N·m, hind knee | none | 55 N, front |
| It holds its hardest pose | 19.5 kg, X4 | 127 °C, front knee | 8 N·m, front knee | none | 97 N, front |
| It holds its hardest pose | 20.5 kg, X6 | 80 °C, front knee | 9 N·m, front knee | none | 103 N, front |
| It sits down and stands up | 19.5 kg, X4 |  | 7 N·m, hind hip pitch | 13 N·m, front knee | 82 N, front |
| It sits down and stands up | 20.5 kg, X6 |  | 8 N·m, hind hip pitch | 14 N·m, hind hip pitch | 85 N, hind |
| It is let go 60 mm above the floor | 19.5 kg, X4 |  | 19 N·m, front knee | none | 570 N, front |
| It is let go 60 mm above the floor | 20.5 kg, X6 |  | 22 N·m, front knee | none | 556 N, front |
| It loses its power | 19.5 kg, X4 |  | none | 115 N·m, front knee | 507 N, front |
| It loses its power | 20.5 kg, X6 |  | none | 106 N·m, front knee | 549 N, front |

<!-- end: events -->

An X4 may pull 21 N·m (18.9 at a knee, where the rod costs 10 %), an X6 37.8. A stop takes 150 N·m, a foot of the hind
leg 1,003 N ([how the leg bears it](../../cad/leg/README.md#strength)).

**The hardest pose is the paw,** because one front leg then carries what two carried before. A handshake lasts a few
seconds and is easy. If somebody does not let go, an X4 at the front knee reaches the warning after 2 to 9 minutes, and
within a minute if it is still warm from a long walk (estimated). The controller then has to put the foot down. If the
robot stands taller, no motor gets too warm: [the twelve poses](../../docs/expression.md#the-twelve-poses).

**A stumble is the hard case.** The robot walks over steel bars of 30 and 45 mm that lie across its way. Each cell shows
the mean of the hardest hits of all walks, then the hardest of all (simulated, everything on board, with gears that give
a little):

<!-- made by simulation/weight.py: hits -->

| Robot | Weight | Hind knee, N·m | Hind hip pitch, N·m | Front knee, N·m | Front hip pitch, N·m | Hind foot, N | Front foot, N |
| --- | --- | --- | --- | --- | --- | --- | --- |
| X4 / X4, chosen | 19.5 kg | 51, 73 | 34, 51 | 45, 59 | 83, 120 | 436, 611 | 555, 871 |
| X6 / X4, chosen | 20.5 kg | 52, 71 | 33, 52 | 44, 57 | 84, 117 | 434, 646 | 562, 828 |
| X6 / X6, chosen | 21.5 kg | 39, 43 | 36, 75 | 44, 60 | 86, 104 | 366, 607 | 588, 955 |
| X6 / X4, chosen, in a body of 2.05 kg | 21.5 kg | 49, 61 | 30, 47 | 43, 58 | 84, 110 | 426, 536 | 565, 850 |
| X6 / X4, budget | 18.6 kg | 52, 65 | 34, 48 | 38, 47 | 64, 109 | 477, 609 | 576, 1,036 |
| X4 / X4, chosen, heavy rotors | 19.5 kg | 74, 88 | 49, 78 | 66, 89 | 131, 170 | 614, 841 | 756, 988 |
| X6 / X4, budget, heavy rotors | 18.6 kg | 69, 84 | 50, 83 | 48, 62 | 106, 130 | 559, 773 | 660, 784 |
| X6 / X4, budget, hard soles | 18.6 kg | 64, 94 | 44, 59 | 49, 62 | 81, 112 | 580, 900 | 757, 1,112 |
| X6 / X4, budget, soles printed from TPU | 18.6 kg | 74, 115 | 58, 85 | 65, 77 | 87, 134 | 682, 992 | 1,081, 2,928 |

<!-- end: hits -->

- **The soft sole protects the leg.** On the harder sole of December the hind knee takes 64 instead of 52 N·m on
  average, and the front foot 757 instead of 576 N. It gives 1 mm for every 410 N, the soft one for every 157 N (both
  between 100 and 200 N). On a flat floor the robot walks the same with both, and its motors get equally warm.
- **So cast the soles, do not print them.** TPU from a printer is about 45 times as stiff as the cast rubber. With it a
  hind knee took up to 115 N·m, a hind hip pitch 85, and a front foot 2,900 N. No leg is drawn for that.
- **Heavy rotors hit about 1.5 times as hard.** Nobody knows yet how heavy the rotor of an X4 is. The motor rig measures
  it. If it is the worse of two possible values (0.106 instead of 0.039 kg·m² at the output), look at both legs again
  before you order them: a front hip pitch then took up to 170 N·m, a hind one 83.
- **The gear inside the motor is the weakest link.** Its maker allows an X4 30 N·m for a moment. A stumble brings two to
  four times as much, and nobody publishes what the gear survives. So let the first leg run against a bar on its stand
  before you order the motors of the other three.
- **Nobody knows how much the gears give.** 8,600 N·m/rad are estimated from bought gearheads of the same size. Gears
  that are three times as soft, or perfectly stiff, brought softer hits (simulated in December).
- **A heavier robot is not hit harder at its hind legs** (18.6 to 21.5 kg).
- **Single hits scatter.** Trust the means more than the hardest hit.

Draw a leg for these loads. They were simulated in December 2026 with heavier legs and a harder sole, so they are on the
safe side for today's robot:

| What happens | Hind leg: foot; roll, pitch, knee | Front leg: foot; roll, pitch, knee |
| --- | --- | --- |
| It walks | 175 N; 8, 9, 20 N·m | 322 N; 9, 15, 14 N·m |
| It stumbles | 1,003 N; 30, 60, 110 N·m | 1,064 N; 31, 133, 67 N·m |
| The power fails: on the stops | 435 N; –, 18, 150 N·m | 647 N; –, 22, 142 N·m |
| It falls on its side | 1.9 to 3.7 kN on the bumper of one knee | the same |
| Millions of times | ±10, ±12, ±15 N·m | ±10, ±17, ±15 N·m |

## How far to trust this

- **Nothing is measured.** Two assumptions decide: the 8 N·m of the X4 (maker), and that the rod of a knee loses 10 % of
  the torque (estimated). The motor rig measures the first one, the stand of the leg the second.
- **The weight is half a plan.** Of the 17.4 kg without anything for expression 9.2 kg are drawn or known from makers,
  2.4 kg are estimated, and 5.8 kg are aims that somebody still has to reach.
- **Nobody has looked at** stairs, children who sit on it, somebody who lifts it by one leg, and transport.

## Do it again

```bash
python -m simulation.weight         # the tables and pictures of this page
python -m simulation.events         # standing, gestures, a hard landing, a power failure
```

The first one takes the walks from [`results.json`](loads_and_weight/results.json). For new walks and stumbles you need
the [tools for the training model](../../simulation/to_main/README.md) in mesozoic-labs. WORK is the folder that they
make, ID the number of the robot's model in it. 54 walks take about five minutes:

```bash
cd simulation/to_main/measure
ROBOT="new, center of mass 26 mm ahead"
python causes.py --tree WORK/trees/ID --old WORK/old --out WORK/walks --official --mass full "$ROBOT"
python stumbles.py --tree WORK/trees/ID --old WORK/old --out WORK/bars --seeds 8 "$ROBOT"
cd ../../..; python -m simulation.weight --collect WORK/walks WORK/bars
```

`python simulation/to_main/measure/causes.py --help` lists the other names: motors, electric parts, soles, balance.
`--first 5000` makes other walks. `--under bumps-10mm,push-1 --seeds 24` in place of `--official` makes walks over bumps
and with pushes. After a change of the design the walks have to be simulated again: a test compares their robot with
today's.

**What you cannot repeat with this repository:** the table of loads for a drawing. It comes from a study of December
2026 whose programs are not here.
