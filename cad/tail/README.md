# Tail: a placeholder

**Status, December 2026: a placeholder, not a design.** This folder holds the outline of the tail, its two joint axes
and the room for its mechanics. Nothing here is built, bought or approved for purchase.

- **`envelope.step`** opens in [FreeCAD](https://www.freecad.org/) and other CAD programs. Green glass is the outline,
  blue glass is room for the mechanics, red lines are the axes of the joints.
- **`shapes.json`** holds the same outline as numbers. It comes from the training model.

The picture of [one way to fill the tail](../../docs/expression.md#one-way-to-fill-the-tail) shows how bearings, servos,
stops and spring can sit in it.

## What is settled

| | Where it stands |
| --- | --- |
| **It swings to both sides and lifts** (decision D14) | [the joints](../../docs/expression.md#joints-of-head-and-tail) with ranges, speeds and torques |
| **It hangs in bearings of its own,** with stops, slip clutches and a foot that lets go | [the six rules](../../docs/expression.md#head-and-tail-hang-in-bearings-not-on-servos) |
| **The gap between its root and the hind hips gets covered.** It can hurt a finger | [where it pinches](../../docs/expression.md#where-it-pinches) |
| **It fits on the tail port:** four screws, one plug, one USB cable | [the three ports](../../docs/expression.md#the-three-ports) |
| **A stop takes the power of both servos,** but not of the controller, so the controller must never feed a servo | [power and the stop](../../docs/expression.md#power-and-the-stop), [data](../../docs/expression.md#data-and-computing) |
| **Without power it stays where it is.** A spring carries it, and each joint has enough friction | [the values](../../docs/expression.md#without-power-everything-stays-where-it-is) |
| **Foot and tail may weigh 0.25 kg more** than the 0.26 kg of the training model's tail | [mass](../../docs/expression.md#mass) |

## What is open

- **All parts are still to be drawn.** The example shows that they fit, not that they are strong enough. The neck of
  [`cad/head`](../head/README.md) shows how a clutch, a stop, a brake and a foot that lets go can be made.
- **The servo in the foot must be small.** The foot is 30 mm deep, and 28.5 mm of a larger servo do not leave enough
  room for the foot itself. That is why an XC330 is planned here.
- **The end of the tail** is stiff today. A tip that bends would swing after the rest and look alive.
- **The friction** of the joints without power. It holds what the spring does not carry, and nobody has measured it.

## What you could take on

| Task | You need | It is done when |
| --- | --- | --- |
| **A tip that swings after the rest,** of rubber or of links | a printer that can print soft plastic | a film shows it beside a stiff one, and it weighs no more |
| **The yaw drive**: servo in the foot, crank and link of 28.5 mm | an XC330, printed parts, two bearings | the tail swings ±24° without play that one can see |
| **Gestures**: wag, flick, droop, raise | only the simulation in [`cad/body/model.py`](../body/model.py) | each one stays inside the ranges and speeds of `robot/expression.yaml` |

The boxes are drawn from [`robot/expression.yaml`](../../robot/expression.yaml), and
[`cad/body/arrangement.py`](../body/arrangement.py) holds the example.
[`cad/body/README.md`](../body/README.md#change-something) says how to change them and how to run the tests.
