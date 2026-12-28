# Where it stands

28 December 2026. The work on this branch was paused on 24 December and has gone on since 27 December. Nothing has been
bought, built or measured yet: everything here is calculated or simulated.

**You can order and build the motor rig, stage 1.** Its guide, its order list and its programs were tried hard twice, at
the desk. Some of what came out could have hurt somebody. All of that is repaired, and the tests run again after every
change. **But only simulated motors have run.** Nobody has built the rig yet, so read [Safety](../../SAFETY.md) first,
and tell us what does not fit.

**Please do not order or build anything from stage 2 on yet.** The hind leg is drawn, and two different programs have
calculated it. Its order list and its building instructions are being written now. One risk stays open until a real leg
stands on its stand: [the bearings inside its motors](../../cad/leg/README.md).

## Finished on the computer

| Part | State |
| --- | --- |
| Guide, order list and programs of the motor rig | Tried hard twice at the desk, and repaired. Nobody has built it |
| Programs that move and test the first leg | The same, with a virtual leg |
| [Hind leg](../../cad/leg/README.md) | Drawn again, a third lighter, and calculated by two different programs. Nobody has built one |
| Program of the robot's board | All 18 groups of its tests pass. The finished file also runs in an emulator of the real chip |
| Electronics box of the first leg | Tried with two models of its wiring, [7,412 single faults in the second one](../../electrical/stop_circuit.md#every-single-failure). No licensed electrician has seen it. Somebody who builds control cabinets has to look at the finished box before its first 48 V |
| [Circuit board](../../electrical/pcb/README.md) for the leg and the robot | Designed and checked twice on the computer. Nobody has made one |
| Costs of the nine stages | [docs/steps.md](../../docs/steps.md) |
| Head: skeleton, boards, program | Finished by its authors, checked by nobody else. It rests until the robot walks |
| Plan for the PLEM trial | [hardware/plem_trial](../plem_trial/README.md) |

## Being worked on

What exists nowhere else in this repository lies in [half-finished-2026-12-28.tar.xz](half-finished-2026-12-28.tar.xz).
The archives of 24 and 27 December are still in the commits `2a136c3` and `aaa69ef`.

| Part | What is missing | In the archive |
| --- | --- | --- |
| How the robot walks with the lighter legs | Is being simulated for three weights of the body | `brief/DIET.md` |
| Building instructions and order list of the first leg | Being written | `brief/LEG_GUIDE.md` |
| Front leg | Specification only | `brief/FRONT_LEG.md` |
| Body | What it has to do is written down, and its electric parts are drafts. Three concepts are being drawn | `work/body/`, `brief/BODY.md` |
| How the robot looks from outside | Studies of its covers are being drawn. Nothing is chosen yet | `work/pictures/look/` |
| Pages for mesozoiclabs.com | A draft on a branch of the [website's repository](https://github.com/mesozoic-labs/website), not public | `work/website/` |

`machine/leg` and `print/leg` hold the files of the lighter leg since 28 December. **Do not use the ones from before:**
they belong to a leg that is too heavy, and their printed cable guide TR-L-704 has no channel for its cables.

## If somebody else has to go on

1. Unpack the archive outside the repository. The folder names are the ones that the instructions in `brief/` use.
2. When everything has been taken over, delete this page, the archive and the two notes that lead here.
