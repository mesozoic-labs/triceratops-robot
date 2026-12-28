# The robot in simulation

![The simulated robot is curious, bows, yawns and sits](robot.png)

[`triceratops60.xml`](triceratops60.xml) is the robot as it is designed today, for the free simulator
[MuJoCo](https://mujoco.org/). You can look at it, move its joints and let it bow. The model on which its walk is
trained is made from the same file.

**Nobody has built or weighed this robot.** The hind legs are drawn, and the front legs are derived from them. The parts
of the trunk are not drawn yet: here they weigh what they may weigh at most, by [trunk_aims.yaml](trunk_aims.yaml). The
tail is still that of the training model of December 2026. The [head](../cad/head/README.md) is drawn. In this model it
still has the shape of December, and what the drawn one weighs more is among the planned parts.
[CHANGES.md](CHANGES.md) says what the robot weighs, how sure that is, and what is different from December.

The simulated robot is also simpler than a real one. Its legs are stiff and have no play, and its drives never get hot.
How hard they are to turn is a guess until the [motor rig](../cad/rig/README.md) has measured real ones.

## Look at it

You need Python 3.12, 3.13 or 3.14 and about 700 MB of space, with the repository. Run everything from the root of the
repository.

Linux and macOS:

```bash
python3 -m venv simulation/.venv
source simulation/.venv/bin/activate
python -m pip install -r simulation/requirements.txt
python -m simulation.view
```

Windows:

```powershell
py -m venv simulation\.venv
simulation\.venv\Scripts\activate
python -m pip install -r simulation\requirements.txt
python -m simulation.view
```

A window opens. Turn the robot with the left mouse button and zoom with the wheel. **Control** on the right has a slider
for every joint. For more, type a name into the terminal and press Enter:

| Name | What the robot does |
| --- | --- |
| `stand` | Goes back to all joints at zero |
| `bow` | Greets you |
| `lean` | Leans to its right, then to its left |
| `look_around` | Looks left, right and up |
| `tilt` | Tilts its head to both sides |
| `yawn` | Opens its mouth and shuts its eyes |
| `sit` | Sinks down and lets go, as the real robot does when something is wrong |

The poses of [expression.yaml](../robot/expression.yaml) have names too: `python -m simulation.view --list` shows them
all. On its way the robot keeps the limits of the real one: angles, speeds, torques and the distance between its legs.
The sliders do not keep the distance: with them you can make the legs collide.

**Make one of your own:** copy a pose under `poses:` in [expression.yaml](../robot/expression.yaml), change its name and
its angles, and type the new name.

**To end it,** close the window, or type `quit`.

- **`--mass planned`** adds the parts that are planned for its expression, `--mass reserve` all that head, chest, back
  and tail may ever add.
- **`--picture robot.png bow tilt`** writes a picture instead of opening a window. On a computer without a screen this
  needs the package `libegl1`.
- **Only Linux has been tried.** The packages exist for Windows and for macOS 14 or later. On macOS plain `python` is
  enough for this window. The viewer of mesozoic-labs needs `mjpython` there.
- **Without a screen**, for example on a server, put `MUJOCO_GL=egl` or `MUJOCO_GL=osmesa` in front of the command for a
  picture.

In a program of your own:

```python
import mujoco

from simulation.poses import Player, load_model

model = load_model(head=0.1, back=0.2)      # kilograms that you add to head, front, back or tail
data, player = mujoco.MjData(model), Player(model)
player.play("bow")
for _ in range(4000):                       # four seconds
    player(model, data)
    mujoco.mj_step(model, data)
print(data.sensor("fl_normal_load").data)   # newtons under the left front foot
```

If you move head and tail without the `Player`, keep to their highest speeds yourself, because MuJoCo does not limit a
servo's speed. The model has them as numbers in radians per second: `model.numeric("neck_yaw_speed").data`. The planned
and the greatest mass that each place may add are there too, in kilograms: `model.numeric("reserve_head_kg").data`.

## Let it walk

This folder has no walk. Walks are trained and played in
[mesozoic-labs](https://github.com/mesozoic-labs/mesozoic-labs/tree/main/environments/triceratops_horridus). The README
there says how, in Colab or on your own computer.

**A walk only fits the model it was trained on.** The file `data/robot_model_provenance.json` in that folder says what
its model was made from:

- **`simulation/triceratops60.xml` of this repository:** it fits, if both are still the same. With the two repositories
  side by side, this command in mesozoic-labs tells you:
  `python -m environments.triceratops_horridus.scripts.derive_robot_model --robot-repo ../triceratops-robot --check`
- **Something in `hardware/triceratops_build/`:** that is the model of December 2026, physics revision 2 there. Its
  walks, and all before it, belong to a lighter robot with other legs. They do not fit.

The training model holds head and tail still and fills the mass reserve with what is planned. The rest is the same, with
the same names.

## How hard the legs work

```bash
python -m simulation.events
```

This lets the robot stand, do every gesture, sit down and stand up. It drops it from 30 and 60 mm, and it cuts the power.
For each it prints how hard the motors, the stops and the feet are loaded. A name in quotation marks makes another robot,
for example `"new, X4 at the front elbows"`. Walks and stumbles are simulated in
[`to_main/measure/`](to_main/README.md).

**[How heavy the robot may be, and how hard its legs work](../hardware/triceratops_build/LOADS_AND_WEIGHT.md)** puts all
of this together: which motors, which weight, which balance. `python -m simulation.weight` writes the tables and pictures
of that page.

## When the design changes

```bash
python -m simulation.refresh
```

This weighs the robot again if a drawn part has changed, writes the files below and runs the tests. Weighing takes a few
minutes and needs the [CAD packages](../cad/README.md#install) in the same environment: install both
`requirements.txt`.

| File | What it holds | Comes from |
| --- | --- | --- |
| [`bodies.yaml`](../robot/bodies.yaml), in `robot/` | What every moving part weighs, where its center is, and where each number comes from | the CAD of the leg, and the December model for the rest |
| `meshes.json` | Outlines, so that one can see the parts | the same |
| [`triceratops60.xml`](triceratops60.xml) | The model | `robot.yaml`, `expression.yaml` and `bodies.yaml` in [`robot/`](../robot/) |
| [`CHANGES.md`](CHANGES.md) | What is different from the December model, and why | both models, compared by a program |

Never edit these by hand. The program that writes the model is
[`mujoco_model.py`](../robot/generators/mujoco_model.py). Fed with the numbers of December it gives the December model
again: that is one of the [tests](tests/).

Three things do not come from a drawing of the whole robot. Change them here, then run the command:

| What | Where |
| --- | --- |
| What the parts of the trunk may weigh, and where they sit, as long as nobody has designed it | [`trunk_aims.yaml`](trunk_aims.yaml), one row for each group of parts. Without this file you get December's trunk back |
| How hard the soles are, and how little they creep | `SOLE` in [`bodies.py`](bodies.py). It follows the cast sole of [cad/leg](../cad/leg/README.md). Two tests help to find the numbers |
| Where the center of mass should lie | `mass.center_ahead` in [`expression.yaml`](../robot/expression.yaml). `CHANGES.md` then says whether it does. If not, move the battery in `trunk_aims.yaml` |

Two things remain for you. The virtual board of the firmware has the same legs, so when the masses have changed, test
the firmware too: `cmake --workflow --preset host` in [`firmware/`](../firmware/). And when enough has changed for a new
training, [send it to mesozoic-labs](SEND_TO_MAIN.md).
