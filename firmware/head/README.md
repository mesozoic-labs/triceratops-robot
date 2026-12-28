# Firmware of the head

The program of the head's own controller, a Raspberry Pi Pico 2. The same file runs on the desk stand and on the robot.
The head finds out by itself where it sits.

**Status 2026-12-24:** written, and tested in two ways: with simulated servos on a PC, and as a finished file in an
emulated controller. No real head exists yet, so nothing here was measured. Forces, friction and weights are calculated
or estimated.

> **Keep your hands out of the head while it moves.** The neck can press harder than a finger can bear. The numbers
> stand in [docs/expression.md](../../docs/expression.md). Before anybody reaches into the open head: press STOP, then
> pull the plug of the supply. What this program does for safety makes accidents rarer and milder. It replaces neither
> the guard nor the stop button nor your distance.

- [Where this stands](#where-this-stands)
- [Load the program](#load-the-program)
- [Give new servos their numbers](#give-new-servos-their-numbers)
- [The first start](#the-first-start)
- [What it does by itself](#what-it-does-by-itself)
- [When something is wrong](#when-something-is-wrong)
- [Settings](#settings)
- [With a computer](#with-a-computer)
- [On the robot](#on-the-robot)
- [How it keeps people safe](#how-it-keeps-people-safe)
- [Change something](#change-something)
- [What nobody has checked yet](#what-nobody-has-checked-yet)

What stands elsewhere: the electric parts, how to order them and how to test them in
[electrical/head](../../electrical/head/README.md), the mechanical parts in [cad/head](../../cad/head/README.md), every
command and state in [LINK.md](LINK.md).

## Where this stands

The robot gets its body and learns to walk first. The head is bought and built after that: decision D82 of 24 December
2026 in the [decision log](../../hardware/triceratops_build/DECISION_LOG.md). Until then this program rests. Whoever
goes on finds here where to begin. The boards have
[the same section](../../electrical/head/README.md#where-this-stands).

**Finished:** the whole program for stand and robot, the link to a computer with its tool, a simulated head, and the
file for the controller.

**Checked by its author,** simulated or calculated, never measured:

| What | How | Result |
| --- | --- | --- |
| Safety rules, faults, first start, idle life, memory | [tests](tests/) with simulated servos and people. [The table below](#how-it-keeps-people-safe) names the test for each rule | all pass, also with six other random beginnings |
| Other servos: XL330-M288 for turn and tilt, XL330-M077 for the brows | the same tests | all pass |
| Would the tests notice a mistake? | 42 rules were taken out of the program, one after the other | a test failed 40 times at once. The other two rules then got tests of their own |
| Waking between the front legs | 200 nights for each case, with clutches that slip while the head has no power | one clutch by up to 12°: no leg touched. All three by up to 25°: chin or frill touched a leg in 102 nights, gently, and in 8 a person had to put the head straight once. In the end every angle was right |
| The finished file | [an emulated controller](tests/emulator/run.mjs) with servos on its wires, both displays and the touch chip | 20 seconds from plugging it in to STOP, with a touch and a noise: it wakes, lives and stops as the simulated head does |

**Nobody else has checked it yet.** Two independent checks were planned and have not begun.

**Missing:** sounds, and gestures and shows that a computer plays. The program for the robot's computer (ROS 2). Both
build on [LINK.md](LINK.md) and on the package [trike_head_link](python/trike_head_link/). The skin, a guide for
builders, and every measurement on real parts.

**Look at these three first:**

1. **The force on a finger** at lids, brows and the corner of the mouth. As soon as the first head moves, a kitchen
   scale shows whether [the calculated numbers](../../docs/expression.md) are right. Children stand in front of this
   head, so nothing counts more.
2. **The friction of the turn.** On a robot that leans by 15 degrees, with everything on the neck that its weight limit
   allows, this servo has nothing to spare. With more than 0.30 N·m of friction in all it no longer gets everywhere, and
   while it wakes it may take the weight of the head for its stop (simulated). But the head needs just as much friction
   to stay where it is [without power](../../cad/head/README.md#without-power). So the brake has to be set with care,
   and a lighter skin helps. The desk stand does not have this problem.
3. **Where chin and frill pass the front legs.** The rule `guard` in
   [expression.yaml](../../robot/expression.yaml) was calculated for the legs of December 2026 and for the shape of the
   living animal. If the legs or the skin come out differently, it has to be calculated again before the head wakes on
   the robot.

**While the head rests, others may change [expression.yaml](../../robot/expression.yaml) or
[drive.yaml](../../cad/head/drive.yaml).** This program does not follow by itself: its build and its tests then stop and
say so. Run the generator, the tests and `make_ready`, as [Change something](#change-something) shows.

## Load the program

Nobody needs a compiler for this. The finished file is in the repository.

1. Download [ready/trike-head.uf2](ready/trike-head.uf2). On GitHub the button for it is called "Download raw file".
2. Hold the button BOOTSEL on the controller, plug its USB cable into the computer, then let go of the button. A drive
   named RP2350 appears, like a USB stick.
3. Copy the file to this drive. The drive disappears and the new program starts.

For the next version nobody has to reach the button. Press STOP, then on a computer that is
[set up](#set-up-the-computer), in the folder `firmware/head/python`:

```bash
python3 -m trike_head_link loader
```

The same drive appears. Copy the new file to it. Settings and numbers of the servos stay.

Whoever wants to be sure that the file arrived whole compares its checksum with [ready/SHA256SUMS](ready/SHA256SUMS):
`certutil -hashfile trike-head.uf2 SHA256` on Windows, `shasum -a 256 trike-head.uf2` on a Mac, `sha256sum
trike-head.uf2` on Linux. [ready/NOTICES.txt](ready/NOTICES.txt) names the works of others in the file and their
licenses.

## Give new servos their numbers

Every new servo comes with the number 1. The head has to know which one is the jaw and which one a lid. Do this on the
table, before the servos are built in. No computer is needed, and no servo pulls while it goes on. Left and right are
the animal's own, not those of somebody who looks into its face.

> **A used servo** may have been told by its former owner to turn as soon as it gets power. Leave everything off its
> horn until it has its new number.

1. Put the supply in, but do not press START.
2. Hold the small button SET on the head board for two seconds. The eyes show the first joint: `NECK PITCH`, `SERVO 11`,
   `PLUG IN`, `THEN START`.
3. Plug this one servo in, at the place of the head board that [the list of plugs][plugs] names. Press START.
4. After a few seconds the eyes show `DONE`, `PRESS STOP`, and the lamp of this servo lights up. Write its number on it.
5. Press STOP. The eyes ask for the next one. Servos that have their number may stay plugged in. Turn STOP until it
   jumps out before you press START again.

After the last one the usual eyes come back. A short press on SET passes over a joint, holding it for two seconds ends
the whole thing. `python3 -m trike_head_link number jaw` starts with a certain joint, for example for a spare part.

| The eyes show | What to do |
| --- | --- |
| `PRESS STOP`, but not `DONE` | START was pressed earlier. Press STOP, then go on with step 3 |
| `DONE`, `HOLD SET` | The head sits on the robot, where it has no STOP of its own. Hold SET for two seconds: that ends it |
| `NO SERVO`, `FOUND` | Look at the plug and the cable. The head tries again every few seconds |
| `MORE THAN`, `ONE NEW` | Two servos without a number are plugged in. Take one out |
| `WRONG TYPE` | This joint needs another type. [The list of parts][parts] says which |

**Two servos were mixed up,** left and right, or jaw and brow? Nobody has to unscrew them. With
[a computer](#set-up-the-computer) they get each other's number. All plugs stay in:

```bash
python3 -m trike_head_link swap left_brow right_brow
```

The eyes show both joints and `SWAP`, `THEN START`. Press STOP, turn it until it jumps out, press START. When the eyes
show `DONE`, press STOP again. If the supply was pulled halfway, the head says after the next START which servo does not
answer. `python3 -m trike_head_link number` with the name of that joint gives it a number again, and you can start anew.

[plugs]: ../../electrical/head/README.md#plug-it-together
[parts]: ../../electrical/head/README.md

## The first start

Everything is built in, nobody's hand is near the head, and the way is free for the horns.

1. Put the supply in. The eyes light up and look around. Nothing moves, the servos have no power.
2. Press START. For about a second still nothing moves: the head asks every servo who it is, how it is set and where it
   stands.
3. Now the joints look for their hard stops, slowly and with little force, always in the same order: mouth and lids
   shut, the head bows, the brows and the tilt, last the turn. That is how each one learns its angle. The first time
   they visit their other stops as well, one joint after the other, first one eye and then the other. In the simulation
   all this takes 18 to 20 seconds the first time, and 5 to 9 later.
4. The head raises its nose, as if it looked up to you, and begins to live.
5. Clap your hands while it holds still, or type `python3 -m trike_head_link mood surprised`. Its eyes open wide, the
   front ends of both brows go up, and the mouth opens a little. If a brow goes down instead, or moves in place of the
   mouth, [two servos were mixed up](#give-new-servos-their-numbers).

If it does not get that far, it stops, and the eyes say why: [see below](#when-something-is-wrong).

**Test this every day before anybody else comes near.** Press STOP while the head moves. No joint pushes back any more,
the head stays or sinks slowly, and the eyes stay on. Turn STOP until it jumps out: still nothing moves. Only START
wakes the head again. The whole daily test takes a minute and stands in
[electrical/head](../../electrical/head/README.md#how-stop-works-and-its-daily-test).

## What it does by itself

On the stand it needs no computer. It breathes, blinks with uneven gaps, and glances around: the eyes first, then the
head follows. It is never quite still.

- **A hand on a touch pad:** it looks to that side, draws back a little, and after a moment enjoys it. It leans into the
  hand, narrows its eyes, and the edge of the frill sparkles.
- **A sudden noise:** it starts, eyes wide open, then looks around for a while, one brow up. If the noise goes on it
  cares less and less. In a loud room it takes a louder one. It does not listen while its own servos are loud.
- **Nobody there:** after a while it yawns, its head sinks, and it falls asleep. A touch or a noise wakes it.
- **Something holds a joint:** it gives way and tries again later, more gently.

![What a touch and a noise do](pictures/reactions.png)

These are its moods. A program chooses them, or the head by itself when somebody touches it, when it is startled or
tired. The first five faces are those of the picture that was approved on 2026-12-24 (D78).

<!-- made by generate.py: moods -->
| Mood | What it means | Front ends of the brows | Eyes open | Pupils | Nose | Tilt | Mouth |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `CALM` | Content | level | 82 % | medium | 2° down |  |  |
| `CURIOUS` | Something is new | left level, right up | 98 % | wide | 5° up | 17° |  |
| `WORRIED` | It is afraid | up | 68 % | wide | 15° down | 5° |  |
| `GRUMPY` | It wants to be left alone | down | 63 % | small | 11° down |  |  |
| `SURPRISED` | A fright | up | 100 % | small | 10° up |  | 13° |
| `HAPPY` | It wants to play | up | 86 % | medium | 6° up | 4° | 5° |
| `SLEEPY` | Tired | level | 32 % | medium | 14° down | 3° |  |
| `ASLEEP` | Asleep | level | 0 % | medium | 25° down | 10° |  |
<!-- end: moods -->

![All moods, drawn from what the firmware does](pictures/moods.png)

The skin in these pictures is a sketch. The angles and the eyes are what the program makes. In bright daylight a screen
looks pale, so brows and lids have to show the mood: [how it looks in the sun](pictures/daylight.png), and the
calculation behind it, [stand here][screens].

The head makes the sounds of an animal, from a loudspeaker that the computer drives. It never uses words. What appears
on its eyes when something is wrong is for the person who looks after it.

[screens]: ../../electrical/head/README.md#why-this-controller-and-what-the-eyes-can-do

## When something is wrong

The servos lose their power at once, the frill pulses slowly in red, and the eyes show up to three lines: the joint,
the reason, the number of its servo. Without a joint the first line is `FAULT`. Remove the cause, press STOP, release
it, press START.

| The eyes show | What it means | What to do |
| --- | --- | --- |
| `NO ANSWER` | The servo did not answer after START | Its plug, or the cable before it in the chain. Has it got its number? If several are missing, look at the first one of the chain |
| `LOST` | The servo stopped answering while the head was awake | A loose plug, or a cable that is pulled when the head turns |
| `WRONG TYPE` | Another type sits there than the joint needs | Two servos mixed up, or a wrong one ordered |
| `SERVO ERROR` | The servo itself reports overload, heat, a wrong voltage or a shock | Let it cool. Does the joint move freely by hand? If it comes back at once, change the servo |
| `DISOBEYS` | The servo does not do what it is told, or its numbers cannot be true: it goes neither forward nor back, lets go by itself, or tells the same number all the time | Is the joint jammed? Move it by hand while STOP is pressed. If it runs freely, change the servo |
| `TOO HOT` | The servo is close to the heat at which it switches itself off | Wait ten minutes. Something rubs, or the spring of the neck carries too little |
| `SETTINGS` | The servo did not take a setting that keeps people safe | Try once more. If it stays, change the servo |
| `NO STOP` | The joint did not meet its hard stop where it should be | Something is in the way, a rod or a horn is loose, the brake of this joint is too tight, or [two servos were mixed up](#give-new-servos-their-numbers). On the robot: [put the head straight](#on-the-robot) |
| `BEYOND STOP` | The joint stands further out than its stops allow | A horn sits wrong by some teeth, or a clutch has slipped far. At a lid: [left and right were mixed up](#give-new-servos-their-numbers) |
| `LOW VOLTS` | Too little voltage for the servos | The fuse SERVOS on the stand, a plug, or the 5 V converter |
| `HIGH VOLTS` | The supply gives too much | The wrong supply. Pull it at once |
| `POWER STUCK` | The small servos have power although the head has switched it off | Do not use the head. Change the head board |
| `DATA WIRE` | The answers of the servos are broken | Two servos with the same number, a loose plug, a bad cable |
| `TOO SLOW` | The program missed its time several times | Should not happen. Load the file again. If it comes back, open an issue in the repository |
| `INTERNAL` | A check inside the program failed | The same |

`PRESS STOP`, `THEN START` is no fault. The program has just started, or a computer has switched the servos off or
cleared a fault. Nothing moves until somebody has looked at the head and pressed both buttons. No program can do that.

The green lamp on the controller says the same from a distance: a short flash each second while the servos are off,
steady while they are driven, quick flashes at a fault.

**A joint goes a part of the way, stops, waits and tries again, though nobody holds it.** It rubs more than its servo
may push, and the head takes that for a hand (`YIELDING`). Loosen the brake of this joint
([cad/head](../../cad/head/README.md#without-power)), or look for a cable or a skin that is caught.

**After a blow** or a fall one joint may stay where it is while the rest lives on. Then its clutch may have slipped, and
the head does not know its angle any more. Look whether anything is broken, take your hands away, then press STOP and
START. With a computer `python3 -m trike_head_link find` does the same without STOP. On the robot the neck comes to the
middle for that, and the head wakes once more.

**One joint sits some degrees off** after the first start, the head tilts to one side or the mouth does not shut: a
finger or a cable was close to a hard stop, and the head took it for the stop. Clear the way, press STOP and START. When
it wakes the next time it notices the difference and measures anew.

## Settings

They need [a computer](#set-up-the-computer) once, and stay when the power goes. While the servos are on the head only
uses them. It writes them down when the servos are switched off, so press STOP before you pull the plug.

```bash
python3 -m trike_head_link set                        # shows them
python3 -m trike_head_link set light=0.3 liveliness=0.5
```

<!-- made by generate.py: settings -->
| Setting | What it does | As delivered |
| --- | --- | --- |
| `light` | brightness of the frill, 0 to 1 | 0.7 |
| `screen` | brightness of the eyes, 0.05 to 1 | 1 |
| `liveliness` | how much and how often it moves by itself, 0 to 1 | 0.8 |
| `touch` | sensitivity of the touch pads, 0 off, 1 highest | 0.5 |
| `ear` | sensitivity to noise, 0 off, 1 highest | 0.5 |
| `sleep_after` | falls asleep after so long without touch and noise. 0: never | 12 min |
| `left_eye`, `right_eye` | How the display is mounted, in quarter turns: 0, 1, 2 or 3 | 0 |
<!-- end: settings -->

If an eye stands on its side or on its head, turn it: `set left_eye=1`, then 2 or 3 until it is right.

## With a computer

### Set up the computer

On Ubuntu 24.04, in a terminal:

```bash
sudo apt update
sudo apt install git python3-serial python3-yaml
git clone https://github.com/mesozoic-labs/triceratops-robot.git
cd triceratops-robot/firmware/head/python
python3 -m trike_head_link --help
```

**Windows and Mac:** the same programs should run there, but nobody has tried it.
[Chapter 6 of the guide](../../docs/guide/06-set-up-the-computer.md#windows-and-macos) shows how to get Python, Git and
an environment for Python. In this environment type `pip install pyserial pyyaml`, and write `python` where this page
says `python3`.

### Talk with the head

One USB cable goes from the computer to the head. In the folder `firmware/head/python`:

```bash
python3 -m trike_head_link                 # state, faults, angle, force and heat of every joint, touch, noise
python3 -m trike_head_link watch           # what happens, line by line
python3 -m trike_head_link mood curious    # for 15 seconds
python3 -m trike_head_link rest            # settle gently. live: wake up again
python3 -m trike_head_link limp            # servos off at once. After that only STOP and START wake it
python3 -m trike_head_link --help          # all of it
```

The first line of every answer says with whom you talk: the head's own number, its firmware and its port, or
`SIMULATED head`. Asking changes nothing. A fault stays until you press STOP and START.

A program of your own:

```python
from trike_head_link import Head

with Head.open() as head:                       # "tcp://localhost:7060" is the simulated head
    head.wake()                                 # on the stand press START first. Takes some seconds
    for step in range(200):                     # a slow nod toward one side
        head.move({"neck_yaw": 20, "neck_pitch": step / 20}, gaze=(10, 0))
        head.poll(0.02)
```

**When a program ends, the head does not stay still.** It settles, and on the stand it lives by itself again some
seconds later. Before you reach into it, press STOP.

The head answers only to a program that was made from the same description: both compare a fingerprint. If they differ,
load the firmware file that came with your copy of the repository.

If Linux answers "Permission denied", the serial port belongs to a group that you are not in. Run
`sudo usermod -aG dialout $USER`, then log out and in again.

**Without a head** you can talk with a simulated one. It needs Linux, or WSL on Windows. In the folder `firmware/head`:

```bash
sudo apt install build-essential cmake
cmake --workflow --preset host             # takes some minutes the first time
build/host/trike-head-sim --start
```

Then add `--port tcp://localhost:7060` to the commands above, in a second terminal. Type `touch left_cheek`, `noise`,
`hold neck_yaw 10` or `stop` into the window of the simulated head and see what it does.

## On the robot

Four screws, one plug, one USB cable. Nothing is loaded or set anew. A resistor in the stand tells the head that it sits
there. On the robot this contact stays open, and then the head never begins by itself: it waits until the robot's
computer sends WAKE or LIVE. When the computer falls silent the head settles, rests, and after a minute lets go. After
a fault the computer has to send CLEAR and WAKE, because nobody reaches a button on a walking robot.

**Beside front legs a turned head has less room.** So there the turn counts as well:
[How it keeps people safe](#how-it-keeps-people-safe) has the numbers. The turn goes where a program wants it, the nod
takes what is left, and then tilt and mouth. A gesture that is made on the stand may come out smaller on the robot.

**Before the first WAKE put the head straight ahead and level by hand,** and also after you have loaded a new program or
changed the controller. Press the robot's STOP before you reach in, and release it when your hands are away. In the
simulation all 200 first starts went well that way. When the head hung anywhere instead, 18 of 200 ended with
`NO STOP`, and some angles stayed up to 3 degrees wrong.

The robot stands while the head wakes. The head shuts mouth and eyes, turns with its nose a little up, bows as far as
it can, and tilts at last. The first time it also bows before it turns, needs about 22 seconds, and its chin may touch a
leg, gently. Later the head remembers its stops: the neck comes to the middle and then feels for them, in about
8 seconds (simulated).

If a joint of the neck says `NO STOP`, one of its clutches has probably slipped so far that chin or frill met a leg.
Put the head straight in the same way, then let the computer send CLEAR and WAKE. The head has forgotten what misled it.

The neck holds stronger on the robot, because every step of the legs shakes it. The robot may lean by up to 15 degrees
while the head wakes (simulated, with everything on the neck that its weight limit allows). If it leans more, the turn
takes its own weight for the hard stop, and the fault is `NO STOP` too.

## How it keeps people safe

These rules are part of the firmware. No program on a computer can switch them off.

<!-- made by generate.py: limits -->
| Rule | Its numbers stand in | Test that shows it |
| --- | --- | --- |
| Nothing moves before START. After a fault, after LIMP, after new numbers and after a restart of the controller a person has to press STOP and START on the stand. No program can do it for them |  | on the stand no program brings the servos back: somebody has to press STOP and START |
| The servos never get their power back before they were really without it for 0.3 s | [head.yaml](head.yaml) | LIMP and LIVE in one breath: the servos lose their power before they get it again |
| First every servo has to answer, be of the right type, take its settings and send fresh numbers. A lid has to stand where a lid can be. Until then none may pull | [head.yaml](head.yaml) | one servo is not there: nothing moves, and the eyes name it |
| A new servo without a number never moves | [head.yaml](head.yaml) | a new servo never moves, wherever it is plugged in |
| To find its angle a joint goes slowly to a hard stop, with no more force than it has while it holds. After 4 tries in vain it is a fault | [head.yaml](head.yaml) | a rod is off, or something sits in the way of a joint |
| Each joint keeps its range, speed and acceleration, whatever the computer sends | [expression.yaml](../../robot/expression.yaml) | wild wishes never lead out of range, into a forbidden corner, or too fast |
| The head keeps clear of the body: nose down plus mouth at most 28°, twice nose up plus tilt at most 65°. On the robot half the turn counts as well, because of the front legs: nose down plus mouth plus half the turn at most 28°, nose up plus tilt plus half the turn at most 47° | [expression.yaml](../../robot/expression.yaml) | wild wishes never lead out of range, into a forbidden corner, or too fast |
| On the robot the neck comes to the middle before it feels for its stops, by what it remembers of them. So chin and frill touch no leg, even if one clutch has slipped by 12 degrees at night | [head.yaml](head.yaml) | it wakes without touching a leg, wherever the head hangs and even if clutches have slipped at night |
| Full force only for a joint that moves fast. While it holds or moves slowly it has 45 %, the nod 55 %, the turn 65 %, the jaw 55 %. On the robot the neck has 80 to 100 %. Full force of the neck is 0.55 to 1.2 N·m at the servo | [head.yaml](head.yaml) | a finger under a closing lid, brow or jaw feels little, and it does not last |
| What somebody holds gives way: jaw, lids and brows after 0.12 s, the neck after 0.3 s. Then only 25 % of the force is left for 1.5 s. After that it tries again, gently, and if it is still held it waits longer, up to 6 s | [head.yaml](head.yaml) | a child holds the horns: the neck gives way, and comes back when it is let go |
| Something thin, a finger tip or a cable, stops a joint so near to its goal that it hardly shows. It feels the whole holding force for 0.5 s, then the joint gives way in the same manner | [head.yaml](head.yaml) | something thin is in the way: no joint presses on for long, and less and less often |
| While the head wakes, a joint that waits for its turn goes along with whoever moves it. When it has to give more than 50 % of its holding force, that takes it 0.3 s | [head.yaml](head.yaml) | somebody turns the head by hand while it wakes: it goes along, slowly too, and does not spring back |
| A servo that tells the same numbers for ever, or a place where it cannot be, is a fault after 0.05 s. One that uses more force than it may is a fault after 0.07 s, one that lets go by itself after 0.16 s at most, one that neither follows nor pushes after 0.3 s | [head.yaml](head.yaml) | a servo sends the same numbers for ever: its joint stops within a few hundredths of a second |
| After a blow, when a clutch may have slipped, the joint stays where it is until a person asks it to feel for its stop | [head.yaml](head.yaml) | a blow makes a clutch slip: that joint stays where it is until somebody asks it to find its stop |
| The 7 small servos together get at most 4.5 A | [head.yaml](head.yaml) | all small servos are blocked at once: together they never ask for more than their converter gives |
| 15 °C below a servo's limit the head moves less. 5 °C below the limit it switches all servos off | [head.yaml](head.yaml) | warm: it moves less. Hot: it stops, before the servo does |
| A supply below 9.5 V or above 14 V, or a small servo rail outside 4.4 to 5.8 V, is a fault | [head.yaml](head.yaml) | the 5 V converter is dead or weak, a wrong supply, a fuse |
| Without a Move from the computer for 0.5 s the head settles gently: with 25°/s, lids and brows with 6 % of their speed | [expression.yaml](../../robot/expression.yaml) | the computer falls silent: the head settles, rests and lets go |
| If the program hangs, every servo stops by itself after 0.1 s, and the controller restarts after 0.25 s | [head.yaml](head.yaml) | the controller hangs while a joint moves: every servo stops by itself |
| STOP needs no program. It takes the current from all servos | [electrical/head](../../electrical/head/README.md#how-stop-works-and-its-daily-test) | STOP lets go at once, in every state |
<!-- end: limits -->

What the program cannot do:

- It cannot feel a finger before the finger is held.
- It asks each servo 100 times a second. A blow that is over sooner can make a clutch slip unnoticed. Then this joint is
  some degrees off until the next STOP and START.
- The sensor inside a servo can stand still while the rest of it works. The head takes that for a hand that holds the
  joint: it gives way after 0.12 to 0.5 s. When the joint does not move the other way either, it is a fault. Until then
  the joint may have run to its stop once or twice. A joint that has nothing to do shows it only when it has to move.
- The largest servo has no setting for its current. Its drive keeps its force small. That is calculated, not measured.
- If the spring of the neck breaks, the weight of the head falls on a hand even without power.

## Change something

One description stands behind both sides. [link.yaml](link.yaml) holds every message, state and command,
[head.yaml](head.yaml) the servos, forces, moods and the idle life. Ranges, speeds and the forbidden corners come from
[robot/expression.yaml](../../robot/expression.yaml), the levers from [cad/head/drive.yaml](../../cad/head/drive.yaml).
Change it there, never in the files that are written from it, then:

```bash
sudo apt install build-essential cmake doctest-dev
python3 -m firmware.head.generate          # in the top folder. Writes C++, Python, LINK.md and the tables above
cd firmware/head
cmake --workflow --preset host             # simulated head and all tests
cmake --workflow --preset sanitize         # the same tests, every memory access checked. Takes some minutes
```

If you forget the generator, the build stops and tells you. If a number cannot work, for example a negative limit or a
force that makes a clutch slip, the generator says which one and why, and writes nothing.

**Other servos:** [head.yaml](head.yaml) lists under `types` which ones may sit at each joint, and
[drive.yaml](../../cad/head/drive.yaml) says which one does. For a cheaper head that stays on its desk, write
`XL330-M288-T` there for `neck_yaw` and `neck_roll`. Then run the generator, the tests and `make_ready` as below, and
number the servos anew. These two are weaker, so leave the brakes of turn and tilt loose. In the simulation the turn
works with up to 0.08 N·m of friction. That is 0.06 kg on a luggage scale, measured as
[cad/head](../../cad/head/README.md#without-power) shows it.

**Other random beginnings:** `HEAD_SEED=7 build/host/tests/trike-head-tests` runs all tests with the joints standing
somewhere else and with other moods of chance.

| Folder | What is in it |
| --- | --- |
| [core](core/) | The whole behavior, without a word about the chip. It runs on the PC and on the controller |
| [pico](pico/) | The controller: servo wires, displays, touch chip, microphone, lights, memory |
| [sim](sim/) | Servos with weight, friction, springs and clutches, and a person who presses buttons |
| [python](python/trike_head_link/) | The computer's side. It is copied into every program that needs it |
| [tests](tests/) | The tests, and the emulator that runs the finished file |
| [ready](ready/) | The finished file |

**A new file for the controller:**

```bash
sudo apt install git cmake build-essential gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib
python3 -m firmware.head.make_ready        # in the top folder. Fetches the Pico SDK 2.2.0 the first time
```

The file carries a name that is calculated from the sources. A test compares it with the sources as they are, so nobody
can forget to make a new one. The same compiler makes the same file again, byte for byte.

**The finished file in an emulator.** `node tests/emulator/run.mjs` runs `trike-head.uf2` itself, instruction by
instruction, with servos on its wires, two displays and a touch chip. It needs the npm package `rp2350js` 2.0.1. The top
of the file says how. One second of the head takes one to three minutes there, so no test runs it by itself.

## What nobody has checked yet

- **Everything that only a real head shows:** friction and weight of the joints, the weight of the skin, the warmth of
  the servos after an hour, what the ear hears beside running servos, how sensitive the touch pads are through the skin.
  The simulated head takes all this from estimates. The numbers in [head.yaml](head.yaml) that wait for it say
  "estimated".
- **The force on a finger.** It is calculated from the maker's curves. Measure it at the lids, the brows and the mouth
  with a small kitchen scale before the head meets children.
- **How old a servo's numbers are when they arrive.** The maker does not say. The program takes numbers that are up to
  0.04 s old (simulated). If a head stops with `DISOBEYS` though the joint moves freely, look here first.
- **The displays.** Their start values come from a published driver for the same chip. Another maker may mount the
  picture turned or mirrored.
- **The way past the front legs.** The places where chin and frill meet them are calculated with the shape of the living
  animal, good to half a degree. The skin that is really built decides.
- **The two cheaper servos** for turn and tilt work with a setting (a position gain of 1000) that was only simulated.
- **Windows and Mac.** The Python side was run on Linux only.
- **The emulator and the image for the controller.** GitHub runs the generator with `--check` and both test presets for
  every change, but neither the emulator nor the preset `pico`. Whoever changes the program runs those by hand.

---

Triceratops robot by Michael Kudlaty, Mesozoic Labs, <https://github.com/mesozoic-labs/triceratops-robot>. Firmware
under the [Apache License 2.0](../../LICENSES/Apache-2.0.txt).
