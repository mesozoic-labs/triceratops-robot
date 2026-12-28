# Files for the workshop

Drawings and files of every part that a workshop makes. Nobody has ordered or made one of them yet.

**Order only what a chapter of the guide tells you to order.**

| Folder | For | State, December 2026 | How to order |
| --- | --- | --- | --- |
| [`rig/`](rig/) | The motor rig: eight flat parts from a laser or a water jet, and the plans of its boards | ready to order | [Chapter 3](../docs/guide/03-order-made-parts.md) |
| [`stand/`](stand/) | The stand of the first leg: wood that you saw yourself | not ready, it waits for the leg | later |
| [`leg/`](leg/), [`leg/x6-option/`](leg/x6-option/) | The first hind leg: milled and turned parts, and three that change if its knee gets an X6 | drawn and checked. Wait for the leg's order list | later |
| [`head/`](head/) | Neck and skull | not ready, paused until the robot walks | later |

Printed parts are in [`../print/`](../print/), the circuit board has [its own page](../electrical/pcb/README.md).

## Which file is for whom

| File | What it is | Who gets it |
| --- | --- | --- |
| `.dxf` | The outline at full size, in millimeters. Every line in it is cut. Threads, chamfers and bends are not in it | Laser, water jet, router |
| `.step` | The exact 3D model, in millimeters | A shop that mills or turns, or [a program](../cad/README.md#look-without-installing-anything) in which you want to look at the part |
| `.pdf` | The drawing: sizes, threads, fits, material, finish, pieces, weight | **Every shop, together with the other file.** Threads and fits stand only here. And you, to check what arrives |
| `manifest.json` | The same facts for programs | nobody |

[How to read a drawing](../docs/guide/01-before-you-start.md#how-to-read-a-drawing)

**The number of a part** is the same in the guide, on the drawing, in the lists and in the file name:
`TR-R-101_drive_plate_x4.pdf` is number 101 of the group R. The groups: R motor rig, S stand, L leg, H head.

**The thickness in a STEP file is the metric one.** If you order from a sheet in inches, send the DXF and name the
thickness: [chapter 3](../docs/guide/03-order-made-parts.md#metric-or-us-sheet) says which ones go together.

**The version** stands on each drawing ("Design 0.1.0") and as `design_revision` in `manifest.json`. Write it on your
order. It counts for the whole robot, so it can rise although your part has stayed the same.
[What has changed](../docs/CHANGES.md) names every part that did change. If yours is among them, do not mix it with
parts of another version.

## Change a part

**Never edit these files.** A program writes them, and the next run would undo your change. Change the part in
`cad/<folder>/model.py`, then run, for the rig:

```bash
python -m cad.rig.build
```

It checks first whether everything still fits, then writes the files anew. [Contributing](../CONTRIBUTING.md) says the
rest.

## Make them, change them, sell them

You may. The license is [CERN-OHL-P-2.0](../LICENSE.md). Whoever passes on the files, or parts made from them, passes on
[the credit line](../LICENSE.md#how-to-give-credit). It stands in every file already: please leave it there.
