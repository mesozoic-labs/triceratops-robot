# Paused on 24 December 2026

The owner asked for a pause, and the work on this branch stopped in the middle. Nothing has been bought, built or
measured yet.

**Please do not order or build anything from this branch yet.** A test reader who did not know the project found 27
mistakes in the guide for the motor rig. Five of them could hurt somebody, and not all of them are repaired.

## Finished

| Part | State |
| --- | --- |
| Program of the robot's board | Repaired. All 18 groups of its tests passed, run together with the first limit named below |
| Simulated robot | Up to date |
| Head: skeleton, boards, program | Finished by its authors, checked by nobody else. It rests until the robot walks |
| Order list of the motor rig | Still $2,783 with tax and shipping. A few lines have to change before anybody orders |
| Costs of the nine stages | [docs/steps.md](../../docs/steps.md) |

In the last run of the tests for the PLEM trial, one of 62 failed: `test_the_recorder_finds_the_simulated_delay`. The
computer was overloaded at that time, which can be the reason. Nobody has looked into it.

## Stopped halfway

The drafts, reports and instructions lie in [paused-2026-12-24.tar.xz](paused-2026-12-24.tar.xz).

| Part | What is missing | In the archive |
| --- | --- | --- |
| Guide and safety page for the motor rig | The repair of the 27 findings has begun. Compare every one of them again | `work/main/reports/wf_c4b690fe-235_2.txt`, `brief/RIG_PATH.md` |
| Programs that measure the motors | 31 mistakes on the rig are being repaired in a copy, not here | `work/main/reports/wf_fe20f5d7-38b_0.txt`, `brief/NUMBERS_REPAIR.md`, `work/numbers/` |
| Programs that move the leg | 19 findings. The leg can move when nobody expects it. Not repaired | `work/main/reports/wf_fe20f5d7-38b_1.txt`, `brief/ROS_CHECK.md`, `work/leg-moves/` |
| First limit of a new motor by its size | Tested, not put in yet | `work/main/first-limit.patch`, `work/main/first_limit_texts.py` |
| Electronics box of the leg | Texts were just moving in, the independent check has not begun | `work/leg-box/`, `brief/BOARDS.md` |
| Lighter leg | Decided, the drawing has begun. `cad/leg` is still the heavy one | `work/diet/DECISIONS.md`, `work/diet/designer/`, `brief/DIET.md` |
| Body | Demands and electric parts are drafts. No concept yet | `work/body/`, `brief/BODY.md` |
| Pages for mesozoiclabs.com/build | Researched, tried and designed. Nothing is in the website's repository | `work/website/`, `brief/WEBSITE.md` |

`machine/leg` and `print/leg` hold the files of the heavy leg. **Do not order or print them.** The lighter leg replaces
them, and the printed cable guide TR-L-704 has no channel for its cables. `python -m cad.leg.build` makes these files
from the drawings.

## How to go on

1. Unpack the archive outside the repository. The folder names are the ones that the instructions in `brief/` use.
2. First what could hurt somebody: the programs that move the leg, then the rest of the 27 findings.
3. Then the first limit, the programs that measure, the order list and the owner's order page.
4. After that the lighter leg, the front leg, the body and the website.
5. When everything has been taken over, delete this page, the archive and the two notes that lead here.
