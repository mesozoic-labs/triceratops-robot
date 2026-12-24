# Head: neck, skeleton and stand

**Status, December 2026: designed and checked on the computer. Nothing is ordered, built or measured, and nobody else
has checked it yet.** Every number here is calculated, estimated, or from a maker's or a shop's page. The head
[rests until the robot walks](#where-this-stands).

This is the robot's own head. It nods, turns, tilts, opens its jaw, shuts its eyes and moves its brows. On a stand it is
also a unit for the desk that lives by itself. Four screws, one plug and one USB cable move it from the stand to the
robot.

![The head without its skin, on its stand](pictures/unit.png)

*The bare skeleton on its stand. The skin gets screwed on from outside.*

| You want to | Go to |
| --- | --- |
| know what is finished, what is missing, and where to go on | [Where this stands](#where-this-stands) |
| know how it moves and why | [How it works](#how-it-works) |
| set its clutches | [Set the clutches](#set-the-clutches) |
| know what it costs, and what a cheaper one leaves out | [What it costs](#what-it-costs) |
| order parts | [PARTS.md](PARTS.md) |
| know in which order it goes together, and what you reach later | [ASSEMBLY.md](ASSEMBLY.md) |
| check the strength, the balance, the forces on a finger | [CALCULATIONS.md](CALCULATIONS.md) |
| design another face, or connect something | [INTERFACE.md](INTERFACE.md) |
| see the circuit boards, the cables, and how STOP works | [electrical/head](../../electrical/head/README.md) |
| write a program for it | [firmware/head/LINK.md](../../firmware/head/LINK.md) |
| read what it can say with its body | [docs/expression.md](../../docs/expression.md) |

## Where this stands

The robot gets its body and learns to walk first. The head is bought and built after that: decision D82 of 24 December
2026 in the [decision log](../../hardware/triceratops_build/DECISION_LOG.md). Until then this folder rests, and a weight
[stands in for the head](INTERFACE.md#5-for-the-body-that-carries-the-head). Whoever goes on finds here where to begin.

| | State |
| --- | --- |
| Neck, skull, jaw, eyes, lids, brows, stand | drawn, with the files for workshops ([machine/head](../../machine/head)) and for printing ([print/head/skeleton](../../print/head/skeleton)) |
| What the body needs to know: mass, port, room, current | [final](INTERFACE.md#5-for-the-body-that-carries-the-head), as far as it goes without a skin |
| Boards, cables, firmware | [electrical/head](../../electrical/head/README.md#where-this-stands) and [firmware/head](../../firmware/head/README.md#where-this-stands) say it themselves |
| Skin with horns, beak and frill, collar around the neck | **missing.** [INTERFACE.md](INTERFACE.md#2-for-whoever-makes-a-skin-or-another-face) says where it is screwed on, what room it has, and that 365 g are left for it |
| Sounds and gestures | **missing** |
| A guide with a picture for every step | **missing.** [ASSEMBLY.md](ASSEMBLY.md) has the order of the parts |
| A list to order from | **missing.** [PARTS.md](PARTS.md) has all parts and prices, but no shop was asked |

**Checked by its author, on the computer only:** screws, overlaps, every gap up to the hard stops, springs, cables, the
order of assembly, strength, balance, clutches, tipping, the force on a finger, the gap to the front legs, and that
files, tables and lists agree. [CALCULATIONS.md](CALCULATIONS.md) names each check with its command.

**Nobody else has checked it yet.** Somebody else should build all files again from a clean copy, calculate torques,
clutches, spring and tipping in a way of their own, push a 10 mm and a 25 mm finger into every gap, and look up ten of
the prices.

**Look at these three first:**

1. **The slip clutches.** Neck, jaw and brows all count on nylon that slips on nylon at the same force after a year as
   on the first day. Print one disc and one lever, and pull.
2. **The eye.** Glue one half ball to one display. If the picture gets dull or full of bubbles, the face needs another
   lens, and bracket and lid change with it.
3. **The chin above the front hips.** A skin that follows the animal keeps 2.8 mm from them, calculated without play.
   But gears have play, nylon bends, and a printed skin is never exact. Plan for more air there, or let the program keep
   the nose a little higher when the head looks down.

**Open points:**

- **It costs more than it was meant to:** about $2,300 as a unit for the desk, with tax and shipping.
  [What it costs](#what-it-costs) says what a cheaper one leaves out. Nobody has decided that.
- **The movement gives way, not the shape.** Beside front legs the program holds the head back in some corners, for
  example with the nose down and the head turned far. So the skin can keep the deep chin and the wide frill of the
  animal. The other way is possible too: all angles, but up to 30 mm cut out of the chin, and a strip of up to 28 mm off
  the frill. The owner has not been asked yet.
- **The front legs go on changing while the head rests.** The forbidden corners, the gap of the chin and the rooms for
  skin and body are calculated for the legs of December 2026. Before you draw a skin, run
  `python -m cad.head.check robot` and `python -m cad.head.sweep` again.
- **The covers against pinching are not drawn:** the collar around the neck, the closed corner of the mouth, the sheet
  in the throat. They come with the skin. Without them the head pinches.
- **Some gaps are small.** Where parts pass each other, 0.4 to 0.5 mm are left at the tightest places, and a printed
  part may be off by 0.3 mm (estimated). Pushed by hand to its hard stops, the head comes within 0.1 mm of the balance
  spring. If something rubs, sand the nylon there. `python -m cad.head.check moving` lists the places.
- **The supply lies outside of the stand,** so that no mains voltage is inside. The first plan had it inside.
- **The magnets of the foot** are counted with 45 N each on a steel plate of 2 mm. The shop names 49 N, and such numbers
  are usually meant for thick steel.
- **Not every price was read somewhere:** the ones for metal parts, printed parts and some small packs are estimated.
  And nobody has seen a picture of the ends of the balance spring, or knows whether an M3 fits the hole of the magnets.
  Look before you order.
- **What nobody can know before a first part exists** stands under [What is not proven](#what-is-not-proven).

## Before you reach in

**Press STOP before a hand goes into the open head or near the neck.** STOP takes the power from every servo. Eyes,
lights and controller stay on: a head that looks at you may be safe, and a dark one may not be. Look at the red lamp
behind the small hole in the right side of the stand. It has to be dark.

- **The skeleton has gaps that open and close.** The skin and a collar around the neck cover them later. Until then
  children and visitors stay an arm's length away while the servos have power.
- **Tie long hair back, take off scarves.** Lids, levers and links turn.
- **The balance spring is tight:** it pulls with up to 33 N. Wear glasses when you hook it in or out, and let its screw
  out first.
- **The head comes off its foot** when somebody pulls hard. That is meant so. A cord catches it.
- After STOP the head stays where it is or sinks slowly. Hold it while you work under it.

## What it can do

| Joint | Range | Fastest gesture | Servo | Its clutch slips at |
| --- | --- | --- | --- | --- |
| Nod | 25° up, 28° down | 20° in 0.25 s | XC430-W240-T | 1.5 N·m |
| Turn | 35° to each side | 35° in 0.5 s | XC330-M288-T | 1.0 N·m |
| Tilt | 25° to each side | 25° in 0.35 s | XC330-M288-T | 0.7 N·m |
| Jaw | 25° open | 20° in 0.15 s | XL330-M288-T | 0.25 N·m at the servo |
| Two lids | wide open to shut | shut in 0.2 s | XL330-M077-T | no clutch: weak servo, light part |
| Two brows | 22° up and down | 30° in 0.2 s | XL330-M288-T | 0.25 N·m |

Some corners of the range are forbidden, or chin, frill and neck would meet something: nose down plus open jaw together
at most 28°, twice nose up plus tilt at most 65°. Beside the robot's front legs half of the turn counts too: nose down
plus jaw plus half the turn at most 28°, nose up plus tilt plus half the turn at most 47°.

![Seven moods of the skeleton](pictures/mood.png)

*Seven moods, from the settings of the firmware. Even the bare skeleton shows them.*

Lids and brows are parts of the skeleton, not of the skin. So every face gets the same moods. Worried and grumpy differ
in one thing above all: in a worried face the front end of the brow stands up, in a grumpy one it points down to the
nose.

![The left eye in four moods](pictures/eye.png)

## How it works

### Neck

![The neck with its parts](pictures/neck.png)

- **Every joint turns in bearings of its own.** No servo carries the head or takes a blow. A servo only gives torque,
  and it gives it through a clutch.
- **Nod:** the cradle hangs between two arms on two shoulder screws. The servo stands behind it. Two links push and pull
  at the same time, so nothing presses on the servo's shaft.
- **Turn:** a shoulder screw of 8 mm in two bearings carries the yaw plate. The servo hangs under the plate, with two
  links like those of the nod.
- **Tilt:** the skull turns around a tube on two bearings. The tube is held at both ends: behind in a block, in front by
  the *cage*, whose two claws grip the front end of the yaw plate. The servo sits in the skull and holds on to a second
  ring of the cage.
- **Three cables go through that tube:** the one of the nod's servo, USB, and the neck cable. Behind it they run freely
  for 106 mm to a post on the foot. There is room for them at every angle of the head, and they bend no tighter than
  23 mm ([cables.py](cables.py)).
- **A spring carries the weight of the nose.** One screw at the rear of the neck sets it. On the desk at most 0.02 N·m
  are left over. On a robot that leans, with the head turned aside, it can be 0.23 N·m: friction holds that.

### Slip clutches

![A slip clutch, and how it is set](pictures/clutch.png)

A split ring closes around a nylon disc on the servo's horn. A screw pulls it tight. Disc springs under its head keep
the pull even when nylon creeps or grows warm. When somebody turns the head by hand or knocks against it, the ring
slips and the gears of the servo stay whole.

After a slip the servo no longer knows where the joint is. So the head waits until somebody presses STOP and START. Then
it feels for its hard stops, slowly and with little force.

### Hard stops

Every joint has two. The nod has a steel pin in a slot, the turn a nose on each side of the cradle, the tilt a nose
under the tube, the jaw a screw in a slot on each side. Lids and brows run against edges of their brackets. Neck and
skull hold a push of 30 N at the snout and a pull of 30 N at the top of the frill
([strength](CALCULATIONS.md#strength), calculated).

### Without power

The head has to stay where it is when the power goes. Friction does that, together with the spring. Nobody has measured
how much friction the servos have. So nod, turn and tilt have brakes that a screw tightens: a washer with springs on
each link's pin, and a soft pad on the tube.

- **It needs** 0.25 N·m at the nod, 0.30 at the turn and 0.10 at the tilt, for the robot that leans. On the desk much
  less will do.
- **Measure it** with a luggage scale on the front plate of the skull, 135 mm from the middle of the neck: 0.19 kg is
  0.25 N·m. For the nod pull up, then down, and take the middle of both.
- **Set the balance spring** with the same two pulls, the skin on and the power off: turn its screw in while the pull up
  is the larger one, out while the pull down is. One turn moves its rear end by 0.7 mm.
- Tighten the brakes only if the head sinks. Whatever they hold, the servo has to push too.
- **The jaw shuts by itself:** its spring pulls a little harder than its friction holds. It presses with 3 N at most.

### The foot

A steel plate stays on the robot or on the stand. Four magnets hold the head on it. It lets go at about 7 N·m, a pull
of about 3 kg at the top of the frill, before the neck breaks or the robot tips over. A cord of 120 mm catches the
head, and its two cables unplug.

### Jaw

![The jaw, shut and open](pictures/jaw.png)

The jaw hangs in a hinge on each side. Its servo pushes it with a lever and a link. Its clutch is the weakest one in
the neck and the head, so that a finger between the beaks gets a squeeze and no more: 11 N at 30 mm in front of the
hinge, 2 N at the tip. The skin closes the corner of the mouth further back. A small spring takes the play out, so the
mouth does not rattle.

### Eyes, lids and brows

![The left eye cut through its middle, lid wide open](pictures/eye-side.png)

*Cut through the middle of the left eye. The servo of the lid sits in the half that is taken away.*

- **The eye is a round display behind a solid half ball of clear acrylic.** The ball is a stock part, 1 1/2 inch, sold
  in packs of two. It is glued on the display with clear glue that sets in the sun. The picture then seems to lie on
  the surface of the ball, 1.5 times as large, and one sees it from the side too (calculated, not tried).
- **The lid is a piece of a ball** around the same middle. One edge does the work of upper and lower lid. The gap to the
  ball stays the same at every angle, and nothing can be pulled in. It snaps on its axles. If hair or a finger gets
  caught, it pushes with 5 N for a tenth of a second and then with 2 N.
- **The brow is a soft ridge** on a shaft of its own. A crank with a small ball moves it, so its servo lies flat under
  the skin. It gives way. Its servo pushes with about 3 N at the front end, and its clutch slips at about 5 N.
- The pupils move and widen in the picture.

### Stand

![The stand with its left side open](pictures/stand.png)

- **The top has the robot's neck port:** the same four threads, the same opening, the same plug.
- **A steel plate of 6 kg** keeps it on the desk. It takes a pull of 31 N or more at the top of the frill to tip it, in
  the worst position of the head.
- **It stands on 37 × 35 cm.** A head with a skin like the training model's sweeps over about 50 × 45 cm when it moves,
  and is about 41 cm high.
- **STOP and START** are at the rear end, where the frill never reaches.
- **Mains voltage never enters it.** The supply lies on the floor or beside the desk and gives 12 V.
- The loudspeaker sits in a closed box behind the name of the project.

## Set the clutches

You need no power for this, only a **luggage scale** that shows steps of 10 g, and the test arm TR-H-113. Set every
clutch before you screw it to its servo.

| Clutch | Scale hooks in | Scale shows, when it slips | Turns of the screw after the springs touch |
| --- | --- | --- | --- |
| Nod | test arm, 100 mm | 1.53 kg | 1.3 |
| Turn | test arm, 100 mm | 1.02 kg | 0.8 |
| Tilt | test arm, 100 mm | 0.71 kg | 0.85 |
| Jaw | hole for the pin of the lever, 33.5 mm | 0.76 kg | 0.45 |
| Brows | cannot be measured this way | - | 1 |

1. Clean disc and ring with alcohol. Oil or grease makes them slip early.
2. Put the lever on its disc. Screw the disc on the front edge of the port plate: an M5 × 20 goes through its middle
   into one of the two front threads. The ears of the lever hang over the edge.
3. Turn the lever ten times by hand, all the way round.
4. Put the test arm on the lever, flat face down. Two M3 × 10 go into the nuts of its two pins.
5. Turn the clamp screw in until its springs just touch. Then turn it on as far as the table says.
6. Hook the scale in and pull slowly, square to the arm. Read it while the ring slips.
7. Turn the screw by an eighth and pull again, until the scale shows the number in the table. Three pulls within a tenth
   of it are good enough.

**For the tilt** the arm goes the other way round. The front ring of the cage goes on the disc. Put the boss of the arm
into the rear ring, from behind: its two teeth reach round the neck of the cage.

**Later, on the finished head,** a clutch is set by turns only: let its screw out until the springs are loose, touch
them, and turn on as the table says. The screws of nod and turn are open to the key, the one of the jaw too, through
the hole in the front plate, with the mouth open by about 12°. For the tilt the left eye has to come off
([ASSEMBLY.md](ASSEMBLY.md#what-you-reach-later)).

**Why the numbers may move:** nylon settles in the first days. Pull again after a week. If the program reports
`SLIPPED` in a normal gesture, tighten that screw by an eighth of a turn. Never go above the number in the table: a
servo's gears pay for it.

## Screws and threads

- **Four hex keys (2, 2.5, 3 and 4 mm) and one small cross-head screwdriver** open everything. Nearly all screws are
  M3, M4 and M5 with socket heads.
- **No thread is cut into nylon.** Every screw that somebody opens again goes into a metal nut. The nut sits in a
  pocket that fits its six sides, so it cannot turn. The nylon only feels the pressure of the nut, not the thread. That
  is why it lasts: steel on steel, however often one opens it.
- The small screws in the cases and horns of the servos cut their own thread, as their maker plans it. Turn them
  backward until they click into the old thread, then forward.
- Tighten with two fingers on the short end of the key: M3 0.5 to 1 N·m, M4 1.5, M5 3 (estimated for nuts in nylon).

## What it costs

**More than it was meant to.** The aim was $1,300, and $1,700 with tax and shipping at the most. No quote was asked for.
[PARTS.md](PARTS.md) names each part with its price and where that comes from. All amounts are US dollars, tools not
included:

<!-- made by cad/head/build.py: total -->

|  | Low | Likely | High |
| --- | --- | --- | --- |
| Skeleton and stand, this folder | $1,088 | $1,460 | $2,361 |
| Circuit boards, cables, supply (electrical/head) | $244 | $367 | $705 |
| Skin, a guess for 12 pieces and 361 cm³ of nylon | $102 | $170 | $325 |
| Together, before tax and shipping | $1,434 | $1,997 | $3,391 |
| With tax and shipping, estimated | $1,549 | $2,296 | $4,238 |
| Of this for the desk alone: stand, voice, buttons, supply | $368 | $573 | $1,082 |

<!-- end: total -->

The servos, the head board, the eyes and the printed skull belong to the robot too. The last line is what only the desk
needs. A head that goes straight on the robot leaves it out.

**A cheaper head leaves something out.** Each line works without the others:

<!-- made by cad/head/build.py: cheaper -->

| What to do | Saves about | What you lose |
| --- | --- | --- |
| Build the stand from boards that you have. Only port plate and button panel stay as drawn. It has to weigh 7 kg | $146 | A few hours of your time |
| Leave out loudspeaker, voice board and voice box | $86 | No sounds, and it does not hear |
| XL330-M288-T instead of XC330-M288-T for turn and tilt. Same case, screws and plug | $151 | About half the strength, plastic gears: slower, only for the desk, with loose brakes. Name the servo in drive.yaml, then the controller needs a new program file |
| Leave out the brows | $79 | Worried, curious and grumpy look nearly the same |

<!-- end: cheaper -->

With the first three together the head keeps its whole face and all its joints. A printer in a school or a library
saves more: PETG will do for the parts of the stand. Neck and skull are calculated for nylon (PA12), another plastic
needs its own calculation.

## A frill that moves

The frill is a part of its own. Today two screws on each side hold it still. A moving one fits later, without a new
head:

![Room for the two servos of a moving frill](pictures/frill-later.png)

1. Take the two M4 screws out of each side. The frill then turns about its two bosses in the large bores.
2. Put a servo XL330-M288-T into the root of the frill on each side. The skin keeps that room free
   ([INTERFACE.md](INTERFACE.md#where-it-is-screwed-on) says where).
3. Each servo pushes with a lever and a link against one of the empty M4 holes. Its clutch is the one of the brows.
4. Plug both servos into SPARE on the head board. The numbers 19 and 20 are kept for them.
   [electrical/head](../../electrical/head/README.md#add-a-moving-frill-later) tells what to change in the program.

It adds about 41 g and $90 (estimated). **On the robot it just fits:** the head uses 1,162 of the 1,204 g that it may
weigh there, if the skin stays at the 365 g that are planned for it.

## What it does better than the head of the training model

Reviews of that head found these faults:

| Fault | Here |
| --- | --- |
| It hangs on the shafts of small servos, without stops | Bearings, hard stops, slip clutches, and a foot that lets go |
| It cannot tilt | It tilts by 25° to each side |
| Servo wires run beside the motor cables through the whole body | The controller sits in the skull. One USB cable goes to the computer |
| A box for lights and levers sits on the brow, for all to see | Servos and levers lie under the skin |
| Loudspeaker and microphone sit above the computer's fan | A closed box in the stand, and later in the chest |
| The frill has two large holes. A real Triceratops had a solid one | For the skin to do: the skeleton needs no holes in it |

`envelope.step` and `shapes.json` show the outline of that older head. The simulation uses it until the new skin is
drawn. What a body has to leave free stands in [INTERFACE.md](INTERFACE.md#5-for-the-body-that-carries-the-head).

## Change something

All parts are drawn by programs. Install the [CAD packages](../README.md#install) first. Change a number, then build,
from the main folder of the repository:

```bash
python -m cad.head.check unit          # screws and overlaps, a few minutes
python -m cad.head.check moving        # every gap at every angle, about ten minutes
python -m cad.head.order               # does it still go together, about 15 minutes
python -m cad.head.calc                # weight, balance, strength
python -m cad.head.build               # checks again, then writes the files for the workshops
xvfb-run -a python -m cad.head.pictures
```

Two more commands are needed only sometimes, and no test reminds you of the second one:

- after a change to a part that carries the head: `python -m cad.head.stress`. It needs gmsh and CalculiX;
- after a change to neck, jaw, stand or front legs: `python -m cad.head.sweep`. It writes the rooms that skin and body
  leave free. [Its first lines](sweep.py) say how, and how long it takes.

| File | What is in it |
| --- | --- |
| [layout.py](layout.py) | axes and clutches: the numbers that several parts share. Ranges and stops come from [robot/expression.yaml](../../robot/expression.yaml) |
| [neck.py](neck.py), [skull.py](skull.py), [jaw.py](jaw.py), [eyes.py](eyes.py), [stand.py](stand.py) | the parts |
| [bought.py](bought.py) | outlines and grams of servos, screws, springs, displays |
| [model.py](model.py) | everything put together, with the order of the steps |
| [check.py](check.py), [order.py](order.py), [cables.py](cables.py) | the checks: gaps, order of assembly, cables |
| [calc.py](calc.py), [stress.py](stress.py) | weight, balance, clutches, strength |
| [mounts.py](mounts.py), [sweep.py](sweep.py) | where a skin is held, and the room that it must leave free |
| [prices.yaml](prices.yaml), [prices.py](prices.py) | what it costs |
| [drive.yaml](drive.yaml) | how far each servo turns for its joint. The firmware reads it |

## What is not proven

- **How nylon slips on nylon.** The table of the clutches counts with a friction of 0.25. With 0.2 a clutch slips a
  quarter too early, with 0.35 half too late. That is why each one is measured.
- **How the picture looks through the half ball.** It is calculated. Whether the glue stays clear and free of bubbles, a
  first eye has to show.
- **The friction of the servos without power,** and so whether the brakes are needed.
- **How long the balance spring lasts.** Its hooks carry 65 percent of what tears the wire. Two more are in the pack.
- **Play in the gears of the servos.** The maker gives no value. With half a degree the tip of the snout moves by about
  3 mm.
- **How well printed seats fit.** Seats of bearings have small ribs that give way. Whether one printing service meets
  them like another is not known.
- **How loud it is.** Small servos sing.

## What you could take on

| Task | You need | It is done when |
| --- | --- | --- |
| **Build one eye** and look at it from all sides | a display, a half ball, clear glue, any microcontroller | you have pictures from 0, 30, 60 and 80 degrees, and no bubbles |
| **Test a clutch** for a long time | the printed disc and lever, a luggage scale | you can say how its torque changes over a thousand slips, and over a month at rest |
| **Measure the friction** of a servo without power | an XC430 or XC330, a lever, small weights | you can say at which torque it begins to turn, cold and warm |
| **Make a collar for the neck** | cloth or soft foam, a wooden dummy of neck and head | no finger gets in at any angle, it does not hold the head back, and it comes off with the head |
| **Pull the foot off** a hundred times | the base, four magnets, a luggage scale | it lets go between 5.5 and 8.5 N·m every time |
