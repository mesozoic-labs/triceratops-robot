# The picture studio

Clean pictures of the robot, made from its drawings: for the front page, the website, a talk. **Nothing in them has been
built yet.** The machine is exactly what is drawn. The animal is the life-size sculpture of an adult *Triceratops* from
[mesozoic-skins](https://github.com/mesozoic-labs/mesozoic-skins), made as small as the robot.

![A Triceratops with scaly brown skin, seen from the side. At its left hip the skin is open, and instead of the hind leg
the robot's leg of bare aluminium stands on the floor](../images/robot/becoming.jpg)

**Dinosaur becomes robot.** Whatever is drawn takes the place of the skin. Today that is the left hind leg with its
three motors. With each stage more of the animal turns into the machine.
[The same as a film of six seconds](../images/robot/becoming.mp4), made to run in a circle.

![The head of a Triceratops. A window in its cheek shows the robot's head inside: an orange eye with an eyelid and a
brow, small motors and printed brackets](../images/robot/head.jpg)

![The robot's hind leg alone on a dark floor](../images/robot/leg.jpg)

![The robot's head without a skin on a dark stand. It tilts its head, both orange eyes are wide open, and one brow is
raised](../images/robot/curious.jpg)

**The head shows its moods.** Asleep, one eye open, awake, curious, startled, glad to see you, and asleep again:
[a film of ten seconds](../images/robot/moods.mp4), made to run in a circle. No joint turns farther or faster than
[the robot's own rules](../../robot/expression.yaml) allow. The head is [stage 7](../steps.md) of the build. It comes
after the robot walks.

## What is true in these pictures, and what is not

| Picture | Exactly as drawn | Not so on the robot |
| --- | --- | --- |
| Dinosaur becomes robot | the leg and how it stands, its size beside a dinosaur of 1.2 m | The robot stands longer: 52 cm between front and hind hips, the animal at this size only 32 cm. Its legs stand wider: 14 cm from the middle, here 10.5 cm. Body, front legs, tail and skin are not designed yet, so the animal still wears its own |
| Head | everything inside the window, with the lids and brows lowered a little | The animal's head is a quarter larger here than in the first picture, so that its eyes meet the robot's. The robot gets a skin of its own, which is not designed yet |
| Leg | every part | The motors are simplified: only their outer shape is right |
| Moods | every part of the head, its circuit board, and how far and how fast it moves. A test compares every frame with the limits of the joints, the servos and the guard that keeps the chin off the front legs | The dark stand is only there for the picture. The cables are missing. The head gets a skin later |

Say so wherever you use them. "Drawn, not built yet" is enough.

## Make them yourself

You need about 3 GB on the disk and a computer that may work for half an hour. A graphics card is not needed.

1. The animal, beside this repository. Git LFS has to be installed.

   ```bash
   GIT_LFS_SKIP_SMUDGE=1 git clone --depth 1 https://github.com/mesozoic-labs/mesozoic-skins ../mesozoic-skins
   git -C ../mesozoic-skins lfs pull --include "triceratops_horridus/demo_skin/*"
   ```

2. The robot's parts as nets of triangles. This needs the environment of the CAD programs
   ([`cad/README.md`](../../cad/README.md)). Do it again whenever a part has changed.

   ```bash
   python docs/studio/export.py leg head moods
   ```

   The parts on the head's circuit board come from the library of 3D shapes of [KiCad 9](https://www.kicad.org/). If it
   does not lie in `/usr/share/kicad/3dmodels`, name its folder in the variable `KICAD9_3DMODEL_DIR`. Without it the
   board is a plain plate.

3. Blender as a Python package, in an environment of its own. It needs Python 3.11.

   ```bash
   python3.11 -m venv docs/studio/.venv
   docs/studio/.venv/bin/pip install -r docs/studio/requirements.txt
   ```

4. The pictures. Add `--size 800x400 --samples 10` for a quick look, `--clear` for one without a background.

   ```bash
   docs/studio/.venv/bin/python docs/studio/pictures.py becoming becoming.png
   docs/studio/.venv/bin/python docs/studio/pictures.py head head.png
   docs/studio/.venv/bin/python docs/studio/pictures.py leg leg.png
   docs/studio/.venv/bin/python docs/studio/pictures.py mood curious.png --view curious
   ```

5. The films. The frames of each take an hour or more; stop whenever you like, the next run goes on where this one
   ended. `film.py` needs `ffmpeg`.

   ```bash
   docs/studio/.venv/bin/python docs/studio/pictures.py film frames
   docs/studio/.venv/bin/python docs/studio/film.py frames becoming.mp4
   docs/studio/.venv/bin/python docs/studio/pictures.py moods frames-moods
   docs/studio/.venv/bin/python docs/studio/film.py frames-moods moods.mp4 --moods
   ```

`python -m pytest docs/studio` tests how the nets are cut, and that the film of the moods shows nothing that the head
cannot do. It needs numpy, pillow and pyyaml, but no Blender.

## When a new part is drawn

Add it to `export.py`, and in `pictures.py` to the class `Becoming`: which bones of the animal it replaces, how far the
skin opens, and where the part stands. Then make the pictures anew and put them into
[`docs/images/robot/`](../images/robot/). Another mood for the head is one more line in the timetable of `moods.py`.

The programs are under the Apache license 2.0, the pictures under CERN-OHL-P-2.0 like the drawings they show. The
sculpture is under the MIT license. Pass on the credit: *Triceratops robot by Michael Kudlaty, Mesozoic Labs*.
