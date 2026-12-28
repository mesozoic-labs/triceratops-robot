# Where it stands

28 December 2026. The work rests at this point for now. Nothing has been bought, built or measured yet: everything here
is calculated or simulated.

**You can order and build the motor rig, stage 1.** Its guide, its order list and its programs were tried hard three
times, at the desk, the last time on 28 December. Some of what came out could have hurt somebody. All of that is
repaired, and the tests run again after every change. **But only simulated motors have run.** Nobody has built the rig
yet, so read [Safety](../../SAFETY.md) first, and tell us what does not fit.

**Please do not order or build anything from stage 2 on yet.** The hind leg is drawn, two different programs have
calculated it, and a simulated robot walks with it. Its order list and its building instructions come next. One risk
stays open until a real leg stands on its stand: [the bearings inside its motors](../../cad/leg/README.md).

## Finished on the computer

| Part | State |
| --- | --- |
| Guide, order list and programs of the motor rig | Tried hard three times at the desk, and repaired. Nobody has built it |
| Programs that move and test the first leg | The same, with a virtual leg |
| [Hind leg](../../cad/leg/README.md) | Drawn again, a third lighter, and calculated by two different programs. Nobody has built one |
| [How the robot walks with these legs](LOADS_AND_WEIGHT.md), and how heavy it may be | Simulated. On a flat floor the robot did not fall in several thousand walks. Its weight and the motors at its knees decide how long it can go on |
| Program of the robot's board | All 18 groups of its tests pass. The finished file also runs in an emulator of the real chip |
| Electronics box of the first leg | Tried with two models of its wiring, [7,412 single faults in the second one](../../electrical/stop_circuit.md#every-single-failure). No licensed electrician has seen it. Somebody who builds control cabinets has to look at the finished box before its first 48 V |
| [Circuit board](../../electrical/pcb/README.md) for the leg and the robot | Designed and checked twice on the computer. Nobody has made one |
| Costs of the nine stages | [docs/steps.md](../../docs/steps.md) |
| Head: skeleton, boards, program | Finished by its authors, checked by nobody else. It rests until the robot walks |
| Plan for the PLEM trial | [hardware/plem_trial](../plem_trial/README.md) |

## Not finished

The drafts of the robot that stand nowhere else in this repository lie in
[half-finished-2026-12-28.tar.xz](half-finished-2026-12-28.tar.xz): programs, tables and texts. Nobody has checked them,
so do not order anything from them.

| Part | What is missing | In the archive |
| --- | --- | --- |
| Building instructions and order list of the first leg | Not begun. What they have to contain is written down | `brief/LEG_GUIDE.md` |
| Front leg | Specification only | `brief/FRONT_LEG.md` |
| Body | Two of three concepts are drawn and calculated by their authors: a box of bent sheet (about 2.0 kg) and one aluminium tube as a spine (about 2.2 kg). Nobody has checked or compared them yet. Each has a list of what is open. The third is not begun | `work/body/box/CONCEPT.md`, `work/body/spine/CONCEPT.md`, `work/body/DEMANDS.md`, `brief/BODY.md` |
| Electric parts of the body | A draft: which parts, what they weigh and cost | `work/body/POWER.md` |
| How the robot looks from outside | Three studies of its covers. Nothing is chosen yet | `work/pictures/look/` |
| Pages for mesozoiclabs.com | A draft on a branch of the [website's repository](https://github.com/mesozoic-labs/website). It is not live yet | Nothing |
| [Changes for the training project](../../simulation/to_main/README.md) | Made and tested in part, not sent. They wait for the motors at the front knees and for the weight of the body | Nothing |

`machine/leg` and `print/leg` hold the files of the lighter leg since 28 December. **Do not use the ones from before:**
they belong to a leg that is too heavy, and their printed cable guide TR-L-704 has no channel for its cables.

## If somebody else has to go on

1. Unpack the archive in an empty folder outside the repository. Run its `start.sh` there once, with two folders behind
   it: your copy of this repository, and the [Python environment](../../cad/README.md) of the drawings. It tells the
   programs where everything lies and compiles eight small helpers. For that you need a C compiler.
2. When everything has been taken over, delete this page, the archive and the two notes that lead here.
