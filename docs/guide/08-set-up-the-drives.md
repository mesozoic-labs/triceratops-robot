# 8. Set up the drives

**You need:** the motor rig from [chapter 5](05-wire-the-rig.md), wired and tested, with one motor on it and nothing on
the face plate.

**Status, December 2026:** every step has been tried on the virtual board, none on a real motor. A real one may answer
in a way that its manual does not say. The tools then stop and tell you.

In this guide a drive is a motor with its gearbox and its electronics in one housing. "Motor" means the same.

**What you will have at the end:** a motor with a name and a number, and a list of all settings with which it left the
factory. Nothing turns in this chapter.

**Time:** a quarter of an hour for each motor (estimated). **Cost:** nothing new.

**One motor at a time:** part A with the motor that sits on the rig since [chapter 5](05-wire-the-rig.md), then all of
[chapter 9](09-test-the-motors.md) with the same motor. Only then comes the next one, and it begins here again.

| You need | Ready when |
| --- | --- |
| The motor rig with its box | Chapters [4](04-build-the-rig.md) and [5](05-wire-the-rig.md) are done to the end. **The setup is "free": nothing sits on the face plate** |
| The computer | [Chapter 6](06-set-up-the-computer.md), parts A and B |
| The Teensy in the rig | with the program of [chapter 7](07-flash-the-teensy.md) |
| The photo of the motor's label | from [chapter 2](02-order-the-rig.md#when-the-parcels-arrive). On the rig nobody can read the label any more |
| A felt pen that writes on metal | it lies beside the rig |

## Only one new motor on the cable

**Every motor leaves the factory with the number 1.** Two motors with the same number answer at the same time and obey
the same command. You would tell the one on the rig to turn, and the one on the table would turn as well, with nobody's
hand at a red button for it.

- Plug in one motor only: the one on the rig.
- **No other motor lies on the table with a cable in it.** Neither with its CAN wires nor with its power.
- That holds for each motor until it has [a number of its own](#later-part-b-the-number-of-its-place-in-the-leg).

## Safety

- **All rules of [chapter 5](05-wire-the-rig.md#safety) hold on.** Not alone, no hand past the clear sheet while the
  voltmeter is lit, and the test of the day before anything else.
- **Nothing sits on the face plate.** The motor stays limp in this chapter, but it has power. Nobody has seen yet that
  it does what it is told.
- **Stop when something happens that you cannot explain.** Write it down before you try again.

## Part A: Name and number

1. Begin as [every day](05-wire-the-rig.md#every-day): both mains plugs in, strip on, OUTPUT off, red button turned
   back, then the test of the day.

   ```bash
   python3 electrical/rig/watch.py test
   ```

2. Open a terminal in the repository and activate the tools. Give your rig a name of its own, such as `rig-blue`.
   [`measurements/`](../../measurements/README.md) shows which ones are taken. All results go into a file with this
   name. This guide writes `rig` wherever your name belongs.

   ```bash
   source ~/trike/bin/activate
   export TRIKE_ROBOT=rig
   ```

3. Set the motor up. It stays limp.

   ```bash
   python -m trike_bench setup-drive
   ```

   | It says or asks | You do |
   | --- | --- |
   | `Has the test of the day passed today ...?` | `y`, if it has. It asks once a day |
   | `OUTPUT of the 48 V supply off. Press START and let it go. Then switch OUTPUT on.` | that, in this order. The voltmeter lights up |
   | `Found: CAN number 1, name ...` | Nothing yet. A motor tells only the first part of its name |
   | `What is the serial number on its label?` | Type it from your photo. **The motor has power now, so no hand goes there.** No number? Choose a short name. The pen comes in step 4 |
   | `... knows a motor ... already ... Is it the same one?` | `y` only if it is the very same motor. A new one needs a name of its own |
   | `Does its label say RMD-X4-P36-36-E-L?`, or `RMD-X6-P20-60-E?` | Read it on the photo, to the last letter, then `y` or `n`. **The usual mistake:** an X6-P20-50 fits the same plates, but it is weaker, and its results do not count for the robot |

   Right when it ends with `Then write "CAN 1" on the motor.`

4. Red button. When the voltmeter is dark, OUTPUT off. Then lift the sheet out and write `CAN 1` on the motor with the
   pen, and the short name if it has no number. Put the sheet back. Hand out, button back.
5. **From now on switch OUTPUT off after every command,** and on again when the next one asks for it.

What has happened: the file `calibration/rig.yaml` now has an entry for this motor. It holds all settings with which it
came from the factory, because nobody can read them again later. The motor was also told to switch itself off when it
hears nothing for 0.05 seconds. The first run in chapter 9 shows whether it does.

**If the label says anything else,** the program stops. Ask the shop before you go on.

## The maker's own setup program

You do not need it for anything in this guide. If you use it, three things to know:

- **Never while the motor is connected to this rig.** Two masters on one cable talk at the same time. It needs its own
  adapter.
- **The motor may switch itself off again and again,** because it now lets go after 0.05 seconds of silence, and the
  maker's program may talk more seldom (not tried). Before you unplug the motor from the rig, run `python -m
  trike_bench setup-drive --long-timeout`. It then waits a whole second. Our board shortens that again before it starts
  the motor the next time.
- **Do not change the settings of its control loops, its zero or its program.** What chapter 9 measures would no longer
  be true. If somebody did, delete the motor's entry in `calibration/rig.yaml`, and do chapters 8 and 9 again.

## If it does not work

**Before a hand goes to the rig or into its box for one of these:** red button. When the voltmeter is dark, OUTPUT off.

| You see | Do this |
| --- | --- |
| `No motor answers` | Its plug, the CAN wires: tests T52 to T55 and V31 of [chapter 5](05-wire-the-rig.md#part-d-tests-without-power) |
| `There is more than one motor` | Red button. When the voltmeter is dark, OUTPUT off. Then unplug all but one |
| `Two motors answer to the CAN number 1`, or the CAN bus has errors, or the name changes from one try to the next | Two motors with the same number are on the cable. Red button. When the voltmeter is dark, OUTPUT off. Then look along every cable, and unplug all but one |
| `The motor should have number 8 now, but these answer: 1` | It has not started anew. Switch OUTPUT off until the voltmeter is dark, wait ten seconds, switch it on, then `find` |
| `The motor does not tell a name that the board knows` | An older program inside the motor. That is no fault. `setup-drive` then asks what its label says, and the board holds the motor to the limits of an X4 (3 N·m for now), also an X6. [Send us](https://github.com/mesozoic-labs/triceratops-robot/issues) what `find` shows, so that the board learns the name |
| `No power after three minutes` | OUTPUT off, red button back, START, OUTPUT on, in this order. The program tells the voltage that the board measures |
| `This program was held up for ... seconds` | The computer was asleep or too busy, and the board has cut the power. Close other programs and start again |
| `belongs to a real rig, and this is the virtual board`, or the other way round | Practice needs a name of its own: `export TRIKE_ROBOT=practice` |
| `... was not made on this computer` | The file came with somebody else's measurements, or from another computer of yours. `y` only if it is your own, from this very rig. Else give your rig another name |

Still stuck? [Open an issue](https://github.com/mesozoic-labs/triceratops-robot/issues) and paste what the terminal
said.

## Check before you go on

For the motor that is on the rig:

- [ ] `calibration/rig.yaml` has an entry with its serial number.
- [ ] `CAN 1` is written on it.
- [ ] No other motor has a cable in it.
- [ ] OUTPUT is off.

Next: [chapter 9](09-test-the-motors.md) lets this motor turn for the first time, and finds out what it can do.

## Later: Part B. The number of its place in the leg

**When all tests of chapter 9 are done with a motor,** and before it leaves the rig. Not earlier: the rig finds only a
motor with the number 1. In the leg three motors share one cable, and each needs a number of its own there.

| Leg | `roll` | `pitch` | `flexion` |
| --- | --- | --- | --- |
| Front left, `fl` | 1 | 2 | 3 |
| Front right, `fr` | 4 | 5 | 6 |
| Rear left, `rl` | 7 | 8 | 9 |
| Rear right, `rr` | 10 | 11 | 12 |

The first leg is the rear left one. `roll` swings it sideways, `pitch` forward and back, `flexion` bends its knee.

1. Tell the tool the place. This line is for the motor of the hip that swings forward and back:

   ```bash
   python -m trike_bench setup-drive --for rl_pitch
   ```

2. Answer the questions as in part A, and `y` to `Change its CAN number from 1 to 8?`
3. It then asks you to switch OUTPUT off, to wait, and to switch it on again. A motor learns its new number only when
   it starts.

   Right when it says `The motor has the number 8 now.`

4. Red button. When the voltmeter is dark, OUTPUT off. Then lift the sheet out, cross out `CAN 1` on the motor, and
   write the new number and the place, for example `CAN 8, rl pitch`.
5. Leave the red button pressed until the motor is off the rig.

Before you take the motor off the rig:

- [ ] The program has said `The motor has the number ... now.`
- [ ] `CAN 1` is crossed out on the motor, and its new number and its place stand beside it.
- [ ] The voltmeter was lit and is dark now, OUTPUT is off, and the red button is pressed.

Next: [the next motor](09-test-the-motors.md#later-the-next-motor), if one is still waiting.

**`fl_roll` keeps the number 1,** the same that every new motor has. Never plug a new motor into a cable with this one.

**Is a motor back on the rig one day?** Give it the number 1 again: `python -m trike_bench setup-drive --number 1`.

**Which motor has which number?** This looks for every motor on the cable of the rig and changes nothing:

```bash
python -m trike_bench find
```

Later, at the box of the leg, the same for its three motors:

```bash
python -m trike_bench find --profile leg
```
