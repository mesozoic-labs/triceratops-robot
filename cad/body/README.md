# Body: a placeholder with three ports

**Status, December 2026: a placeholder, not a design.** This folder shows where the body carries head, tail and
whatever you add, and which room has to stay free. Nothing here is built or approved for purchase. Do not order parts
from these files. The only one worth printing is the name plate.

[`docs/expression.md`](../../docs/expression.md) explains what the room is for and what a port is.

## Look without installing anything

- **`envelope.step`** opens in [FreeCAD](https://www.freecad.org/), which is free, and in other CAD programs. Open it
  together with those of [`cad/head`](../head/README.md) and [`cad/tail`](../tail/README.md): all three share one
  origin, so everything stands where it belongs.
- **Colors:** green glass is the outline of the skin, blue glass is room to keep free, gray is a port, red is the axis
  of a joint. Two small red balls are the centers of mass of the head, with its skin and without.
- **`name_plate.stl`** turns in the browser: click on it on GitHub.

![The reserved boxes with legs, body, head and tail drawn as glass](../../docs/images/expression/room.png)

## What is settled

| | Where it stands |
| --- | --- |
| **Three ports,** at neck, tail and back: place, holes, opening, plug | [the three ports](../../docs/expression.md#the-three-ports) |
| **The boxes** that stay free, and that they do stay clear of the moving legs | [the room](../../docs/expression.md#the-room-that-is-kept) |
| **The mass** that head, front, back and tail may add | [mass](../../docs/expression.md#mass) |
| **What hangs on the neck port:** mass, center of mass, current, the room that the moving head needs, and the weight that stands in until the head is built | [cad/head/INTERFACE.md](../head/INTERFACE.md#5-for-the-body-that-carries-the-head) |
| **The outline** comes from the training model, so that the simulated and the real robot look alike | `trunk_parts.json` |
| **The four hips.** Each hip module sits with four M6 screws on a flat face, 20 mm beside the middle of the robot | `SPINE` and `INTERFACE` in [`cad/leg/layout.py`](../leg/layout.py) |

These are proposals until the body is designed. Change one only with a reason, and run the tests after it.

## What is open

- **The chassis.** How it is built is decision D5 in the
  [decision log](../../hardware/triceratops_build/DECISION_LOG.md), and D5 is open. The chassis has to carry the hips
  and the three ports. Design each port and what holds it for 20 N·m and 300 N.
- **The way of the front cables.** In the old model of the body a cross tube runs through it. The cables pass over the
  mount of the front hips and go down in front of it, to camera and voice. Behind the faces of the hips there is room
  for side plates of 7 mm. A solid block between the hips has to end at z = −10 mm, below the plugs of the neck.
- **The slack of the cables.** When the foot of the neck or of the tail lets go, 160 mm of cable have to follow. They
  lie in one flat turn, behind the front hips and above the hind hips (`slack_front` and `slack_rear`).
- **The front rib of the body.** In the training model it goes through the place of the neck's servo. So here it stands
  10 mm further back (`RIB_BACK` in [`room.py`](room.py)). It ends 2 mm behind the neck and cannot come any further
  forward. The frill hides the place.
- **The chest.** The front roll drives reach to x = 363 mm and the camera to 398 mm. In the model of the living animal
  the chest ends near x = 250 mm at this height. So the robot's chest has to come forward, or the drives stay in view.
- **The skin.** Its thickness of 3 mm is assumed. Nobody has decided how it is split, held and taken off.
- **The forelegs.** They are not drawn yet. Their shape in the checks is estimated from the hind leg.
- **The balance.** The center of mass belongs 24 to 28 mm ahead of the middle between front and hind hips. Whoever fills a
  port moves it. The battery moves it back: [how far, and how two bathroom scales show it](../../hardware/triceratops_build/LOADS_AND_WEIGHT.md#where-the-weight-has-to-sit).

## What you could take on

| Task | You need | It is done when |
| --- | --- | --- |
| **Print the name plate** and find out how to hold it on the back. It is 75 × 33 × 6 mm | a 3D printer, or a print service | the words can be read and the plate stays on when you shake it |
| **Draw a port plate** with its four M5 threads and the opening | a CAD program | the four holes match those in `envelope.step`, and a calculation shows that it carries 20 N·m |
| **Build the voice box**: 0.3 liters around a small loudspeaker | loudspeaker, amplifier, a printed box | you can say how loud it is at one meter, and from which pitch on |
| **Build something for the back port**, a purr for instance | see [the example](../../docs/expression.md#add-something-step-by-step) | the tests pass, and it has run on your table |

Open an issue first and say what you take, so that nobody does the same work twice.

## Change something

You need the [CAD packages](../README.md#install). Run everything from the root of the repository.

| You want to | Change | Then run |
| --- | --- | --- |
| move or resize a box, a port, a joint | [`robot/expression.yaml`](../../robot/expression.yaml) | `python -m cad.body.room`, it prints every gap |
| write the STEP files again | | `python -m cad.body.envelopes` |
| write the tables of the document again | | `python -m cad.body.tables` |
| take over a changed leg | | `python -m cad.body.legs`, then `python -m cad.body.room` and `python -m cad.body.tables` |
| repeat the simulations | `pip install mujoco==3.10.0` | `python -m cad.body.study`, 40 minutes. `python -m cad.body.study joints` repeats one part |
| check everything | | `python -m pytest cad/tests/test_placeholders.py robot/tests/test_expression.py` |

| File | What it does |
| --- | --- |
| [`posture.py`](posture.py) | Turns a posture of the body into leg angles and names the limit that stops it |
| [`room.py`](room.py), [`legs.py`](legs.py) | Gaps between the boxes, the moving legs, head and tail. The legs come in simplified shapes |
| [`pinch.py`](pinch.py) | Where head, jaw and tail can pinch a finger, and how hard |
| [`arrangement.py`](arrangement.py) | One way to fill the tail. The neck is drawn in [`cad/head`](../head/README.md), and [`cables.py`](../head/cables.py) there lays the cables through it |
| [`model.py`](model.py), [`study.py`](study.py) | The simulated robot with head and tail: torques, gestures, added mass, walking. Results in `study.json` |
| [`envelopes.py`](envelopes.py), [`pictures.py`](pictures.py), [`tables.py`](tables.py) | Write STEP files, pictures and tables |

## If something goes wrong

| What you see | Why | What to do |
| --- | --- | --- |
| A test says "run python -m ..." | A number has changed, and a file made from it is old | Run that command and commit the file too |
| `... mm to ...` in a failed test | A box is too close to the part named there | Make the box smaller or move it, then run `python -m cad.body.room` |
| `No module named 'mujoco'` | Only simulations need it, so it is not among the CAD packages | `pip install mujoco==3.10.0` |
