# Contributing

Everything here is meant to be built by other people too. A sentence that you did not understand helps as much as a
better part.

| You have | Do this |
| --- | --- |
| A step that did not work, or a page that you did not understand | [Open an issue](https://github.com/mesozoic-labs/triceratops-robot/issues/new/choose), form "A step did not work" |
| Measured a motor, weighed a part, built something | [Send in measurements](#send-in-measurements) |
| A part that no shop has any more, or a better one | [Open an issue](https://github.com/mesozoic-labs/triceratops-robot/issues/new/choose), form "Part no longer available" |
| An idea, or a repair | [Change something](#change-something) |

**Can somebody get hurt by what you found?** Begin the title with DANGER.

Everything that you send is public. Leave out your address, order numbers and faces. An answer can take some days.

## Where hands are missing

Nothing of this needs the robot, and most of it costs nothing. Take one, say so in
[an issue](https://github.com/mesozoic-labs/triceratops-robot/issues), so that no two people do the same, and ask what
you need. You do not have to know dinosaurs.

| You know, or have | What would help most now | Begin here |
| --- | --- | --- |
| Patience and fresh eyes | Read a chapter as if you had to build from it tomorrow. Write down every place where you stop or guess | [Chapter 1](docs/guide/01-before-you-start.md) |
| Electronics | Look over the circuit board before anybody orders it: the way to stop, the 48 V, the clamp | [The board](electrical/pcb/README.md), [every single failure](electrical/stop_circuit.md#every-single-failure) |
| Small controllers, C++ | Write the driver for the motion sensor BNO085, or find a better way for the robot to sit down after a stop | [Open points of the controller](firmware/README.md#open-points) |
| ROS 2 | Let the virtual leg move on your computer. Then write a posture of the body, or the controller that runs a learned walk | [Try it](ros2_ws/README.md#try-it-now-without-any-hardware), [how to add something](ros2_ws/README.md#how-to-add-something) |
| Machine learning | Teach the simulated robot a walk that keeps its knees cool. The training lives in another repository | [Let it walk](simulation/README.md#let-it-walk) |
| Mechanical design | Check a number that a finger depends on: the rig, its clear sheet, the frame of the leg's stand | [Open points of the rig](cad/rig/README.md#open-points), [the stand under load](cad/stand/README.md#the-frame-under-load) |
| Animals, puppets, animation | Does a tilted head look curious from three meters away? Try the twelve poses, and draft a better one | [Look at it](simulation/README.md#look-at-it), [the plan for expression](docs/expression.md) |
| Machine safety, museums, events | Tell us what a host would ask before a walking robot comes near people | [The whole robot, later](SAFETY.md#the-whole-robot-later) |
| A MyActuator X4 or X6 | Measure it on [the motor rig](docs/guide/README.md), never loose on a table: [Safety](SAFETY.md). Nobody has done that for us yet | [Send in measurements](#send-in-measurements) |

## Send in measurements

**Nobody has measured one of these motors for us yet.** Yours may be the first numbers. Send the bad ones too: a
strange result with its recording is worth more than none.

The programs of [chapter 9](docs/guide/09-test-the-motors.md) and
[chapter 13](docs/guide/13-zero-and-test-the-leg.md) write everything by themselves: a file with the values of your
motors, and one folder with the raw recording for each run. **It stays on your computer until you send it.**

1. **Look into `run.yaml` of each run.** Under `note` say what was unusual: a noise, a cold room, a run that you
   stopped. Under `who` a nickname is enough.
2. **Gather everything in one folder.** Take a name for your rig that nobody else has, here `rig-blue`:

   ```bash
   python -m trike_bench share --as rig-blue
   ```

   This puts a copy of your values, your report and your recordings into `measurements/rig-blue/`. What the virtual
   board recorded is left out.
3. **Send that folder.** Either as a pull request, or without Git: pack it as a ZIP file and drop it into the form
   "Test results". GitHub takes files of up to 25 MB there. If yours is larger, the program names the recordings to
   leave out.

Never use somebody else's calibration file on your motors: with a wrong direction or zero a leg runs into its stops
with full force. More about the files: [`measurements/`](measurements/README.md),
[`bench_data/`](bench_data/README.md), [`calibration/`](calibration/README.md).

**Measured something by hand,** such as the weight of a part or the height of the load cell? Say what you measured,
with what, how often, and add a photo.

## Change something

### Every number has one home

Change it there, run the program behind it, and commit both together. **Never edit a file that a program writes.** It
says so at its top. In a page, such text stands between two lines that begin with `<!-- made by` or `<!-- table:`.

| You want to change | Edit | Then run, from the root of the repository |
| --- | --- | --- |
| A limit, a gain, a CAN number, a pin, the leg's geometry | [`robot/robot.yaml`](robot/robot.yaml) | `python3 robot/generate.py`. Then flash the controller again |
| Head, tail, poses, reserved room and weight | [`robot/expression.yaml`](robot/expression.yaml) | `python3 robot/generate.py` |
| A message between computer and controller | [`robot/link.yaml`](robot/link.yaml) | `python3 robot/generate.py`. Then flash the controller again |
| A part of the rig, the stand or the leg | `model.py` in [`cad/rig/`](cad/rig/), [`cad/stand/`](cad/stand/), [`cad/leg/`](cad/leg/) | `python -m cad.rig.build`, or `stand`, `leg`. It checks the fit and writes drawings, files and tables |
| The price of a mechanical part | `prices.yaml` in `cad/rig/` or `cad/stand/` | [the five commands for prices](#prices-and-quantities) |
| A wire, a plug, a test, a part in the rig's box | `wiring.yaml`, `tests.yaml`, `bill.yaml` in [`electrical/rig/`](electrical/rig/README.md#change-something) | `python -m electrical.rig.generate`. If a part changes, [the five commands for prices](#prices-and-quantities) |
| The same for the leg's box | the same files in [`electrical/`](electrical/README.md#change-something) | `python -m electrical.generate --full` |
| Which shop sells a part, and what may take its place | [`parts/catalog.yaml`](parts/catalog.yaml) | `python -m parts.build_lists` |
| What a stage of the build costs | [`parts/steps.yaml`](parts/steps.yaml) | `python -m parts.steps` |
| What the controller does | [`firmware/core/`](firmware/README.md#change-something), and a test first | `cmake --workflow --preset host` in `firmware/` |
| A measuring program, a motion of the leg | [`ros2_ws/src/`](ros2_ws/README.md) | its tests: [the checks](#the-checks) |
| A page | the page | `python docs/check_docs.py` and `python docs/check_site.py` |

### Prices and quantities

Each one stands in one file, and several lists are made from it. After a change run these five, in this order:

```bash
python -m electrical.rig.generate       # the box of the rig
python -m electrical.generate           # the box of the leg, which takes many parts over
python -m cad.rig.build                 # the frame of the rig, and the sums
python -m parts.build_lists             # the order list
python -m parts.steps                   # the costs of the stages
```

Quote a price only in the words of a link to the page that has it, as chapter 1 does. Then `python docs/check_docs.py`
names each line that is no longer right, and you correct it by hand.

### Step by step

1. **For anything larger than a repair, open an issue first.** It may already be planned, or somebody has to
   [decide it](#what-the-owner-decides).
2. Make a copy of the repository on GitHub ("Fork") and a branch in it. One matter for each pull request.
3. Change the source, run the program behind it, then the [checks](#the-checks) for what you touched.
4. If you change a part: say what it is for, what holds it, what it weighs before and after, and what it costs.
   Weight counts four times in a leg.
5. If you change a stop circuit, a limit or a warning: say what happens when each single part of it fails.
6. If somebody who has already ordered or built it has to know about your change: write an entry into
   [What has changed](docs/CHANGES.md). The hidden lines at its top show how.
7. Open the pull request. GitHub runs all checks again, on a clean computer.

### The checks

Run them from the root of the repository. The times are for a PC with four cores.

| You changed | Run | It takes |
| --- | --- | --- |
| any page | `python docs/check_docs.py`, `python docs/check_site.py` | 10 seconds |
| `robot/` | `python robot/generate.py --check` and `python -m pytest robot/tests` | 20 seconds |
| `parts/`, or any price | `python -m parts.build_lists --check`, `python -m parts.steps --check`, `python -m pytest parts` | seconds |
| `electrical/rig/` | `python -m electrical.rig.check`, `python -m electrical.rig.generate --check`, `python -m pytest electrical/rig` | 2 minutes |
| `electrical/` | `python -m electrical.check`, `python -m electrical.generate --check`, `python -m pytest electrical --ignore=electrical/rig` | 5 minutes. Without the program ngspice it leaves out the simulations, and says so |
| `cad/rig/` | `python -m pytest cad/tests/test_rig.py` and `python -m cad.rig.build --check` | some minutes |
| `cad/stand/`, `cad/leg/` | the same with `stand` or `leg` | some minutes |
| `firmware/` | in `firmware/`: `cmake --workflow --preset host`, then `sanitize`, then `teensy` | some minutes each |
| `ros2_ws/` | in `ros2_ws/`: `colcon build`, `colcon test`, `colcon test-result --verbose` | 10 minutes |
| `simulation/` | `python -m pytest simulation/tests` | a few minutes |
| a new file | `python robot/headers.py` puts name and license at the top of a source file, then `reuse lint` | a minute |

### On your computer

Only Linux (Ubuntu 24.04) has been tried. Where the table says "should", the packages exist and nobody has run it.

| | Linux | macOS | Windows |
| --- | --- | --- | --- |
| Pages, `robot/`, `electrical/` | yes | should | should |
| `cad/`, needs Python 3.12 and 1 GB | yes | should, version 14 or later on Apple silicon | should |
| `simulation/`, needs Python 3.12 to 3.14 | yes | should, version 14 or later | should |
| `firmware/` | yes | should | in Ubuntu inside Windows (WSL) |
| `ros2_ws/` | Ubuntu 24.04 | no. The measuring tools should | the same |

Give the CAD programs and the simulation an environment of their own: [`cad/`](cad/README.md#install) and
[`simulation/`](simulation/README.md#look-at-it) say how. For all other checks one is enough, with Python 3.12 or later.
Linux and macOS:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install pyyaml numpy scipy pillow pytest reuse
```

Windows:

```powershell
py -m venv .venv
.venv\Scripts\activate
python -m pip install pyyaml numpy scipy pillow pytest reuse
```

What `firmware/` needs stands in [its own page](firmware/README.md#build-and-test), what `ros2_ws/` needs in
[chapter 6, part C](docs/guide/06-set-up-the-computer.md#later-part-c-ros-2).

## What the owner decides

Propose, ask, record: **nothing is adopted without the owner of the project.** These need an answer before you build on
them:

- what gets bought, and everything that costs more
- how the robot looks, sounds and behaves
- which motors, which batteries, what stops the robot, how close people may come
- names, licenses, the credit

Answers stand in the [decision log](hardware/triceratops_build/DECISION_LOG.md) with a number, such as D82, the options
that were there, and the reason. If you want to reopen one, name its number and what has changed.

**In your own copy you decide everything.** The [licenses](LICENSE.md) allow that.

## Numbers, units, words

- **Say how sure a number is:** measured, maker, calculated, simulated or estimated. So far nothing is measured. Prices
  carry the shop, the date, and "read" or "estimated".
- **Never invent** a part number, a price, a link or a value from a data sheet. "Not verified" is a good answer.
- Millimeters, kilograms, newtons, N·m, °C, US dollars. Angles in degrees in the pages and in radians in the programs.
- Our own parts are called `TR-`, a letter for the group, and a number: R motor rig, S stand of the leg, L leg, H head,
  E electrics. Bought parts have an ID such as `ISO4762-M3x12-12.9`. A page names a part exactly as the bill does.
- Pages are in plain American English, but "aluminium". Short sentences, what to do first, no abbreviation without a
  word about it. A chapter begins with what you have at its end. Warnings stand before the step.
- The parts of the repository and what they hold: [README.md](README.md#what-is-here).

## Licenses and credit

- **The robot's own programs are under Apache 2.0. Everything that describes the machine, with the programs that draw
  and calculate it, is under CERN-OHL-P 2.0.** [LICENSE.md](LICENSE.md) says which folder is which.
- What you add gets the license of its place. [GitHub's
  terms](https://docs.github.com/en/site-policy/github-terms/github-terms-of-service) say so, too.
- **Did you make a new file yourself?** Put your year and name into the copyright line at its top. The check accepts
  every name.
- **Send only what you may give away.** No drawings, manuals, pictures or 3D files of a maker or a shop: link to them.
- Whoever passes on the files, or a robot made from them, passes on the credit line:

  > Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot

  With changes, "Based on the" stands in front. [How to give credit](LICENSE.md#how-to-give-credit)
