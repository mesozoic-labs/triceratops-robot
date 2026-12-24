# The robot's parts as programs

Every part of the robot is described by a small Python program. From it come the solid, the drawing and the files for
the workshop. The same program checks that the parts fit together: screws meet threads, nothing overlaps, moving parts
stay clear.

**You do not need any of this to order parts or to build.** The finished files are in [`machine/`](../machine/) and
[`print/`](../print/). You need it to change a part, to add one, or to see for yourself that the parts fit.

Nothing has been built or measured yet. The checks compare models with models.

## Look without installing anything

- **Drawings** are PDF files in `machine/`. They open in the browser.
- **Printed parts** are STL files in `print/`. GitHub shows them in 3D: click on one and turn it with the mouse.
- **Exact models** are STEP files. Open them with [FreeCAD](https://www.freecad.org/), which is free, or with any
  other CAD program.

## What is where

| Folder | What it holds |
| --- | --- |
| [`common/`](common/) | Tools and data that all parts share. The table below names each file. |
| [`leg/`](leg/) | One hind leg |
| [`rig/`](rig/) | The motor rig: one drive at a time on a table, for the tests that decide the motors |
| [`stand/`](stand/) | The stand for one leg. It is made from the motor rig when the rig's tests are over. |
| [`head/`](head/) | The head: neck, skull, jaw, eyes and brows, and a stand for the desk. Only its author has checked it, and it has no skin yet. It rests until the robot walks. |
| [`body/`](body/), [`tail/`](tail/) | The room that is kept for head, tail, voice and light, with one example of how to fill it. [`docs/expression.md`](../docs/expression.md) explains it. |
| [`tests/`](tests/) | Tests of all the above |
| `maker/` | The motor maker's own files, once you have downloaded them. Not in git, because the maker has not allowed copies. |
| [`../machine/`](../machine/), [`../print/`](../print/) | What the programs write: STEP, DXF and PDF for the machine shop, 3MF, STL and STEP for the printer. **Never edit these by hand.** |

A set of parts, such as the leg, is one folder with files that have the same names everywhere:

| File | What it does |
| --- | --- |
| `model.py`, sometimes `layout.py` | The parts. The dimensions stand at the top. |
| `check.py` | The checks. Prints what is wrong, or that all is well. |
| `build.py` | Runs the checks, then writes the files into `machine/` and `print/` |
| `bill.json` | What to make and what to buy. Written by `build.py`. |

In `common/`:

| File | What it gives you |
| --- | --- |
| [`part.py`](common/part.py) | `Part`: a part and a record of each of its holes. Sizes of threads, clearance holes and counterbores. |
| [`drives.py`](common/drives.py) | The two motors, X4 and X6, and the holes that hold them |
| [`fasteners.py`](common/fasteners.py), [`frame.py`](common/frame.py) | Bought parts: screws, nuts, washers, pins, bearings; T-slot profile, slot nuts, brackets, rod ends, load cell |
| [`assembly.py`](common/assembly.py) | `Assembly`: parts put together, with the checks for screws and overlaps |
| [`clearance.py`](common/clearance.py) | Smallest gaps between parts that move, over thousands of positions |
| [`drawing.py`](common/drawing.py), [`export.py`](common/export.py) | The PDF drawing, and all files with their list, `manifest.json` |
| [`marking.py`](common/marking.py) | Engraved numbers and words |
| [`render.py`](common/render.py), [`callouts.py`](common/callouts.py) | Pictures, and labels beside them |
| [`credit.py`](common/credit.py) | The credit that goes into every file |
| [`fetch_maker_files.py`](common/fetch_maker_files.py), [`check_against_maker.py`](common/check_against_maker.py) | Download the motor maker's 3D models and compare `drives.py` with them |

## Install

You need **Python 3.12** and about 1 GB of space. Python 3.13 does not work yet, because one of the packages does not
exist for it. Ubuntu 24.04 comes with 3.12: `sudo apt install python3.12-venv` adds what is missing. For other systems
take it from [python.org](https://www.python.org/downloads/). Run everything from the root of the repository.

Linux and macOS:

```bash
python3.12 -m venv cad/.venv
source cad/.venv/bin/activate
python -m pip install -r cad/requirements.txt
```

Windows:

```powershell
py -3.12 -m venv cad\.venv
cad\.venv\Scripts\activate
python -m pip install -r cad\requirements.txt
```

Only Linux has been tried. The packages exist for Windows, and for macOS 14 or later on Apple silicon.

Test it. This takes less than a minute and ends with a line such as `24 passed`:

```bash
python -m pytest cad/tests/test_common.py
```

The next time, you only need the `activate` line. Give the simulations in `hardware/` an environment of their own:
they need other packages.

## The commands

Put the name of the set where it says `leg`.

```bash
python -m cad.leg.check                 # does everything fit?
python -m cad.leg.build                 # check, then write the files that have changed
python -m cad.leg.build --check         # only say what is out of date
python -m pytest cad/tests              # all tests
```

## Your first part

The parts are made with [CadQuery](https://cadquery.readthedocs.io/en/latest/quickstart.html), a CAD program without
windows: you write what you would otherwise draw. Save this as `first_part.py` in the root of the repository:

```python
import cadquery as cq

from cad.common.assembly import Assembly
from cad.common.drawing import draw
from cad.common.drives import X4, cut_housing_mount
from cad.common.fasteners import Screw
from cad.common.part import Part

THICKNESS = 6.0

# 1. The outline: a square on the plane z = 0, pulled up by its thickness.
shape = cq.Workplane("XY").rect(90, 90).extrude(THICKNESS)
plate = Part("TR-X-001", "Test plate", shape, material="6061-T6 aluminium", process="mill")

# 2. The holes. Each one starts at a point on the surface and goes in a direction.
cut_housing_mount(plate, X4, cq.Location(), THICKNESS)          # everything that an X4 needs, from its own data
for x in (-36, 36):
    plate.clearance((x, -36, THICKNESS), "-z", "M6", THICKNESS)     # an M6 screw passes through
plate.tap((0, 36, THICKNESS), "-z", "M4", THICKNESS, through=True)  # a thread

# 3. Put it together with the drive and its screws, and check it.
bench = Assembly("test")
bench.add("drive", X4)
bench.add("plate", plate)
bench.screws("plate", "X4:housing", Screw("M3", 8.0))
problems = bench.check_screws() + bench.check_overlaps()
print("\n".join(problems) or "everything fits")

# 4. Write the files.
print(f"{1000 * plate.mass_kg:.0f} g")
cq.exporters.export(plate.solid, "test_plate.step")
draw(plate, "test_plate.pdf", revision="test")
```

Run it with `python first_part.py`. It prints:

```text
everything fits
111 g
```

Open `test_plate.pdf`. The plate stands there from three sides, with a table of all twelve holes.

Now change a dimension. Set `THICKNESS = 10.0` and run it again:

```text
plate/X4:housing/1: ISO4762-M3x8-12.9 holds 1.4 mm of thread in drive, needs 3.0
```

The same line comes for the other five screws. The plate got thicker, so the screws hardly reach the motor any more.
Give them 12 mm, `Screw("M3", 12.0)`, and everything fits again. Try 16 mm too: the check then says how much metal the
screws would cut out of the motor.

That is how all parts here are made. Delete the three files when you are done.

## Change a dimension of a real part

1. Find the part's number on the drawing, for example `TR-L-201`. Search the Python files of its set for the last
   three digits: `grep -n 201 cad/leg/*.py`. That leads you to the function that makes the part.
2. Look for the dimension at the top of `model.py` or `layout.py`. Do not change a number in the middle of a function
   if it has a name at the top.
3. **If the number comes from [`robot/robot.yaml`](../robot/robot.yaml),** it belongs to the whole robot: leg lengths,
   joint limits, torques. Changing it there changes the firmware and the ROS 2 model too. Ask first.
4. Run the set's `check`. It names what no longer fits. Change that as well, until it reports nothing.
5. Run the set's `build`. It writes only the files of parts that have changed.
6. Open the new drawing and look at it. A check does not see that a part became ugly, weak or hard to make.
7. Commit the program and the files in `machine/` and `print/` together.

## Add a part to a set

1. Take the next free number. The letter names the set: `TR-L-` for the leg. A number is never used for two parts.
2. Write a function in `model.py` that returns a `Part`, like those next to it. Draw it in the frame where it is
   easiest, for instance flat on z = 0. Where it sits in the machine comes in point 4.
3. Cut every round hole with `hole`, `tap` or `clearance`, never with CadQuery's own `cut`. Only then the drawing
   lists it and the screw check sees it.
4. Put the part into the assembly with `add`, and its screws with `screws`. Give holes that belong together the same
   `tag`: `screws` finds them by it.
5. Add the part to the list that `build.py` writes. In most sets this is `made_parts()`.
6. Run `check`, then `build`, and look at the drawing.

**For anything that touches a motor,** use `cut_housing_mount` and `cut_hub_mount` from `drives.py`, and place part
and motor with the same location. Then the two cannot be mirrored against each other. This is the easiest mistake to
make when you copy holes from a drawing by hand.

## What the checks see, and what they do not

| Check | What it catches | What it does not see |
| --- | --- | --- |
| `check_screws` | Bolt circles that are mirrored, turned or missing. Screws that are too short, too long or in the wrong thread. Locknuts whose ring is not filled. | Whether a key reaches the screw. Whether the torque is right. |
| `check_overlaps` | Two parts in the same place | Parts that only touch, fits, tolerances |
| `smallest_gaps` | Parts that come too close while they move | Parts that bend, cables, dirt |
| `build --check` | Files that do not match the program any more | A drawing that is correct but unclear |
| Strength, in each set's own calculations | Loads above the limit that stands beside them | Loads that nobody thought of. Fatigue, unless it says so. |

A check is worth something only if it has failed once. The tests therefore hand each check something wrong and see
whether it complains.

Say what a number is. In texts here, **measured** means measured on a real part, **maker** is from a data sheet, and
**calculated**, **simulated** and **estimated** mean what they say.

## If something goes wrong

| What you see | Why | What to do |
| --- | --- | --- |
| `pip` finds no matching version of `vtk` or `cadquery-ocp` | The wrong Python | Use Python 3.12 |
| `No module named 'cad'` or `'robot'` | You are not in the root of the repository | `cd` there |
| `No module named 'cadquery'` | The environment is not active | Run the `activate` line |
| `build --check` says "out of date" | The program has changed since the files were written | Run `build` and commit the files |
| A part is "out of date" although nobody changed it | Another version of CadQuery | Install the versions in [`requirements.txt`](requirements.txt) |
| `bad X server connection` when you make pictures | The computer has no screen, a server for example | Install `xvfb` and put `xvfb-run -a` in front of the command |
| `meshing failed` | Two faces of a solid touch in a line or a point | Move one of them by a tenth of a millimetre |

## The motor maker's files

The motors in `drives.py` are our own simple outlines. Each number was read from the maker's 3D models. To repeat the
comparison:

```bash
python -m cad.common.fetch_maker_files      # about 17 MB, into cad/maker/
python -m cad.common.check_against_maker    # half a minute
```

Do not commit the maker's files or pictures of them.

## License

The parts, the drawings and these programs are under the license that [`LICENSE.md`](../LICENSE.md) names, with the
credit line that goes with it. The build puts both into every file.
