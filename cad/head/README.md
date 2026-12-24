# Head and neck: a placeholder

**Status, December 2026: a placeholder, not a design.** The head is the next thing to be designed: as a unit that
stands on a desk and later moves onto the robot (decision D77 in the
[decision log](../../hardware/triceratops_build/DECISION_LOG.md)). Until then this folder holds the outline of the old
head, the axes of its joints and the room for its mechanics. Nothing here is built, bought or approved for purchase.

- **`envelope.step`** opens in [FreeCAD](https://www.freecad.org/) and other CAD programs. Green glass is the outline,
  blue glass is room for the mechanics, red lines are the axes of the joints.
- **`shapes.json`** holds the same outline as numbers. It comes from the training model.

![Neck and tail with bearings, servos, springs, magnets and cables](../../docs/images/expression/arrangement.png)

*One way to build the neck, on the left. It fits and moves without touching anything (calculated). It is an example,
and its strength is not calculated.*

## What is settled

| | Where it stands |
| --- | --- |
| **It nods, turns, tilts, opens its jaw and blinks** (D14 and D77) | [the joints](../../docs/expression.md#joints-of-head-and-tail) with ranges, speeds and torques |
| **Its face:** eyes of about 35 mm, round screens under clear domes, shorter horns with round tips, and brows that move (D78) | the decision log. The brows are not among the joints yet |
| **The frill is a part of its own** with lights along its edge, so that a moving one fits later (D79) | the decision log |
| **It makes animal sounds,** no words (D80) | the decision log |
| **Two corners are forbidden,** or the chin meets the hips and the frill meets the shoulders | `guard` in [`robot/expression.yaml`](../../robot/expression.yaml) |
| **It hangs in bearings of its own,** with stops, slip clutches and a foot that lets go | [the six rules](../../docs/expression.md#head-and-tail-hang-in-bearings-not-on-servos) |
| **Its gaps get covered.** Between neck and head and at the front hips they can hurt a finger | [where it pinches](../../docs/expression.md#where-it-pinches) |
| **It fits on the neck port:** four screws, one plug, one USB cable | [the three ports](../../docs/expression.md#the-three-ports) |
| **A stop takes the power of all its servos.** Eyes, lights and the controller stay on, so the controller must never feed a servo | [power and the stop](../../docs/expression.md#power-and-the-stop), [data](../../docs/expression.md#data-and-computing) |
| **Without power it stays where it is.** A spring carries it, and each joint has enough friction | [the values](../../docs/expression.md#without-power-everything-stays-where-it-is) |
| **It may weigh 0.35 kg more** than the 0.85 kg in the training model | [mass](../../docs/expression.md#mass) |

## What is open

- **The face:** its exact shape, its surface, how the eyes look from three meters away.
- **How the frill is held.** The hole for the neck cuts it off its root.
- **The friction** of each joint without power. With too little of it a head that is turned aside swings against its
  stop when the body leans. Nobody has measured the servos, so every joint needs a place for a brake pad.
- **How it finds its angles again** after a clutch has slipped: with a sensor on the joint, or against a hard stop.
- **Strength:** no part of the neck is calculated against a knock or a fall.
- **The jaw and the eyelids:** where their servos sit is shown, how they pull is not.

## What the new head has to do better

Reviews of the old model found these faults:

| Fault | What is planned instead |
| --- | --- |
| The frill has two large holes. A real Triceratops had a solid one. The outline here still shows the holes | A closed frill |
| A box for lights and levers sits on the brow, for all to see | Lights along the edge of the frill, everything else inside |
| The head hangs on the shafts of small servos | Bearings, stops, clutches and a foot that lets go |
| Servo signals run beside the motor cables through the whole body | One USB cable, and a controller in the head |
| Loudspeaker and microphone sit above the computer's fan | A closed voice box in the chest |
| A camera in the brow shakes with every step | The camera sits in the chest. A second one in the snout is an option |

## What you could take on

| Task | You need | It is done when |
| --- | --- | --- |
| **Eyes on two round displays**: a pupil that looks around, widens and narrows | a small display and any microcontroller | people three meters away can say where it looks |
| **The breakaway foot**: four pot magnets between two plates | magnets, two plates, a luggage scale | it lets go between 5.5 and 8.5 N·m, a hundred times in a row |
| **A slip clutch** for 1.5 N·m, at most 29 mm across and 4.4 mm thick | a lathe or a friend with one, a luggage scale | it slips at the same torque after a thousand turns |
| **Measure the friction** of a servo without power | an XC430 or XC330, a lever, a set of weights | you can say at which torque it begins to turn, cold and warm. The neck needs 0.25 N·m, the tilt 0.1 N·m |
| **A collar for the neck** that closes the gap around it at every angle | cloth or soft foam, a wooden dummy of neck and head | no finger gets in, it does not hold the head back, and it can be taken off |
| **A closed frill** that can be printed and is light | a program for 3D shapes | it follows the outline, no edge can hurt, and you can say what it weighs and where it is held |

The boxes are drawn from [`robot/expression.yaml`](../../robot/expression.yaml), and
[`cad/body/arrangement.py`](../body/arrangement.py) holds the example.
[`cad/body/README.md`](../body/README.md#change-something) says how to change them and how to run the tests.
