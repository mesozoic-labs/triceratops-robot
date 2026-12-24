# The whole robot: a plan

This page plans the electrics of the complete robot. It is **not a wiring instruction**, and nothing in it is approved
for purchase. The legs come first, and what their tests change will change this plan too. [The nine stages of the
build](../docs/steps.md) say what is paid for when: the body with its power cable first, then the battery, then head,
tail and voice. Parts with prices stand in the list `robot` of [`bill.yaml`](bill.yaml), mostly taken from the [parts
record](../hardware/triceratops_kickoff/PARTS_PREMIUM.md). What the box of the leg can give to the robot stands in [the
README](README.md#what-can-move-into-the-robot-later).

![Block diagram of the robot: battery and power cable feed the drives through ideal diodes, main fuse, two contactors and a clamp. The converters for computer, eyes and sound branch off before the contactors, the one for the servos behind them. The Teensy speaks to the drives over three CAN lines, the computer to head, tail, back and voice over a USB hub](../docs/guide/images/wiring/blocks-robot.svg)

## How much current

<!-- table: robot-loads -->
| Load | Power from the bus | At 48 V | At 42 V |
| --- | --- | --- | --- |
| Walking, with computer and sensors (assumed in the design record: 150 to 280 W) | 280 W | 6 A | 7 A |
| All twelve drives at their torque limits, standing still, 20 °C | 1184 W | 25 A | 28 A |
| The same with windings at 100 °C | 1556 W | 32 A | 37 A |
| All twelve at their stall torque, 20 °C | 3738 W | 78 A | 89 A |
| Branch of a front leg: pitch and elbow at their limits, 100 °C | 369 W | 8 A | 9 A |
| Branch of a hind leg: pitch and knee at their limits, 100 °C | 194 W | 4 A | 5 A |
<!-- end -->

All rows are calculated, except the walking power, which the design record assumes. The battery of 146.5 Wh lasts 25 to
45 minutes of walking, if four fifths of it are used (calculated from 280 and 150 W).

## The parts and why

| Part | Plan | Why |
| --- | --- | --- |
| Battery | two packs with 6 cells each in series, 3.3 Ah | small enough for the trunk, two packs charge with ordinary chargers |
| Battery management | watches every cell. Its "discharge allowed" output drops a small relay whose contacts sit in the stop chain, like those of a button | a flat or hot battery makes the robot sit, and then takes the power. Decided in the record: D47 |
| Power cable | a 48 V supply on the ground, for work without the battery | the battery stays full, and the robot can stand for hours |
| Ideal diodes | one behind the battery, one behind the power cable | neither feeds the other. Braking current cannot reach a battery that has switched itself off |
| Main fuse | 50 to 60 A, for at least 58 V DC | protects a trunk line of 10 AWG. The 100 A fuse in the record would let that wire burn |
| Contactors | two in series, each with a feedback contact, with the same precharge as in the box of the leg | one welded contactor must not keep the drives alive |
| Clamp | active, 10.5 A or more at 52.5 V | [see below](#never-above-55-v) |
| Leg fuses | 15 to 20 A for each leg, and one for the roll drives | a leg can fail and the others can still sit down. 14 AWG to each leg |
| Stop relay and circuit board | the same as in the box, with 1.5 s delay | the leg tests them first |
| Stop button | on the robot's back, two contacts | for the person beside it |
| Radio stop | a receiver that opens two contacts when its signal is lost | for the person at a distance. Decided in the record: D15 |
| Converters in front of the contactors | 24 V isolated for the stop circuit and the Teensy, 12 V for the computer, 5 V for eyes, light and sound | these must live through a stop: to record why it happened, and to show it |
| Converter behind the contactors | 12 V for the servos of head, neck, jaw and tail, behind a fuse of its own | a stop must also take the power of everything that can pinch |

**Room for the circuit board:** 201 × 154 × 42 mm in one place, or two places after a saw cut. [The board's
page](boards.md#one-board-with-two-halves) compares the ways. It gets a cover, because a loose chip of metal can bridge
its contacts.

## Every 48 V wire in front of the contactors

This part of the robot is alive as long as battery or power cable are plugged in. If one of these wires touches the 24 V
side, the circuit board joins 24 V with 0 V, so that every coil drops ([why](boards.md#when-48-v-touch-the-24-v-side)).
From then on only a fuse ends the current. So each of these wires needs one of two things:

1. **A fuse of 5 A at most** at its source, made for at least 58 V DC. This is for the wires to the converters: 3 A for
   the one that makes 24 V, up to 5 A for the others.
2. **A second insulation over its whole length, and a way of its own** apart from all 24 V wires. This is for the wires
   that carry the current of the drives: from battery and power cable through main fuse and ideal diodes to the first
   contactor.

The rule holds for every machine with this circuit board. The box of the leg has two such wires: [the two wires that
have 48 V before START](power.md#the-two-wires-that-have-48-v-before-start).

## Never above 55 V

A full battery stands at 49.2 V and the drives allow 55 V. Between them lie only 5.8 V. The design record estimates that
a push which knocks the robot over sends 3 to 4 J back, at up to 550 W.

- **Capacitors alone are not enough.** 13,000 µF at 49.2 V would climb to 55.1 V with 4 J (calculated).
- **An active clamp is needed.** To burn 550 W at 52.5 V it must carry 10.5 A, so its resistor may have at most 5 Ω. For
  a moment one front leg alone can send back more than that, [calculated for the leg's
  box](README.md#a-leg-with-an-x6-in-its-knee).
- **First candidate:** the ODrive Regen Clamp of the leg's box. It compares its two sides, and with a full battery in
  front of it it would start at 51.7 V. What has to be tested: 60 A through it, and its cooling in a closed trunk.

## A stop

| Part of the robot | After a stop button, the radio stop or a word from the battery management | When the Teensy hangs, or the bus voltage is too high |
| --- | --- | --- |
| Legs | sink down, braked by their motors. No force after 1.3 s, or after 1.8 s if a part has failed | no force after 0.3 s at most: the robot drops |
| Head, neck, jaw, tail | no force at once | no force after 0.3 s at most |
| Eyes, light, sound, touch | stay on | stay on |
| Computer and camera | stay on, and record why | stay on |

- **Nothing starts again** before somebody has pressed START on the robot.
- **The servos lose their power in two ways** that do not need each other: at once, because the enable input of their
  converter hangs on the first contact of the stop relay (terminal `SERVO_EN` of the circuit board), and at the latest
  with the contactors, because the converter sits behind them.
- **What head, jaw and tail do without power:** springs and friction hold them where they are, only a wide open mouth
  shuts slowly. [The plan for head and tail](../docs/expression.md#without-power-everything-stays-where-it-is) has the
  numbers. Nobody has measured the friction yet.
- **The daily test** gets one more line as soon as there is a neck: press stop, and the neck must be limp.
- **Head and tail have controllers of their own.** When they hear nothing from the computer for 0.5 s, they bring their
  joints gently to rest or let them go.

One hole stays: **a controller that has gone wrong keeps power for up to 1.8 s after a stop** (calculated: the relay's
delay of 1.5 s with its tolerance). On the stand this hole is closed, because the relay stands at 0 s there ([why the
two differ](stop_circuit.md#at-once-on-the-stand-after-15-s-on-the-robot)). The robot needs the delay, or it would fall
at every stop. So it needs an over-speed trip that does not run on the Teensy: a second small controller that listens on
the three CAN lines, and whose contact switches K3 off at once when a joint moves too fast. It is not designed yet.

## CAN

Three lines with four drives each. This is decided (A7 in the [decision
log](../hardware/triceratops_build/DECISION_LOG.md)). All three end at one plug of the circuit board, J104.

| Bus | Drives | Shape |
| --- | --- | --- |
| 0 | pitch and flexion of both front legs | left leg, trunk, right leg |
| 1 | pitch and flexion of both hind legs | the same |
| 2 | the four roll drives | one line through the trunk |

- **The circuit board sits in the middle** of all three lines, so its own end resistors are off: all three switches of
  S101. The ends are in the plugs of the last drives, as on the single leg.
- **On the stand** the leg hangs on bus 0 with all three drives, and switch 0 is on. In the robot its roll drive moves
  to bus 2. The CAN numbers 1 to 12 stay.
- **One M12 plug per leg** for CAN, and **one power plug** that locks and stands 20 A. A leg comes off with two plugs,
  one hose of cables and four screws.
- With a leg taken off, its line has lost an end. Plug a terminating plug into the M12 socket before you test the other
  leg.
- Each bus has its own transceiver and its own controller in the Teensy.

## Head, neck, jaw, tail, light and sound

The robot has to be expressive. [docs/expression.md](../docs/expression.md) plans head, neck, jaw, eyes, tail, sound,
light and touch: their room and what they need. The electrics keep this for them, and nothing of the legs may use it up.
The numbers come from [`robot/expression.yaml`](../robot/expression.yaml):

<!-- table: robot-rails -->
| Port | `SERVO_12V`, goes at a stop | `ON_5V`, stays on | `ON_12V`, stays on |
| --- | --- | --- | --- |
| neck | 5.5 A, fuse 7.5 A | 2 A, fuse 4 A | none |
| tail | 2.25 A, fuse 4 A | 0.5 A, fuse 2 A | none |
| back | 1.25 A, fuse 2 A | 1.5 A, fuse 3 A | 1.5 A, fuse 2 A |
| voice | none | 2 A, fuse 3 A | none |
| All ports together | 9 A | 6 A | 1.5 A |
| What the converter gives | 9 A | 6 A | 9 A, computer included |
<!-- end -->

Every number is the most that all parts at one port may draw together.

- **Everything that moves hangs on `SERVO_12V`,** behind the contactors. Its converter takes up to 2.9 A at 42 V
  (calculated). A pin of the Teensy keeps it off until both contactors are closed.
- **What glows, sounds, feels or computes hangs on `ON_5V`.** Its converter takes up to 0.8 A at 42 V (calculated). Its
  maker asks for an electrolytic capacitor of 33 µF or more at the input: take one for at least 63 V.
- **The Teensy has 5 V of its own.** A short circuit in the head must not stop the controller of the legs.
- **Two return wires,** one for the servos and one for everything that stays on. They meet at one place, beside the
  converters, and are joined to the star point only there.
- **Neck, tail and back have the same port:** a plug with 12 contacts and one USB cable beside it. [The three
  ports](../docs/expression.md#the-three-ports) lists the contacts. The voice box hangs on a USB cable alone.
- **Data over USB from the computer,** through a hub with four outputs: neck, tail, back and voice. The computer has
  four sockets itself: camera, Teensy, hub, and one free. The hub takes its 5 V from `ON_5V`. Its output for the voice
  has to pass 1.5 A. Whether a hub does that is not verified. If not, the voice gets a supply wire of its own.
- **No servo on the CAN lines of the legs,** and nothing of the expression in the Teensy's motor loop.
- **Fuses, both converters and the hub** share one box of 66 × 90 × 26 mm in the trunk, `supply` in [the plan of the
  room](../docs/expression.md#the-room-that-is-kept).

**Free Teensy pins.** The box of the leg leaves all of them unused. On the circuit board they stand on one header, with
3.3 V, 5 V and 0 V beside them:

<!-- table: pins-free -->
| Free Teensy pin | Also usable as | Expression plans it for |
| --- | --- | --- |
| 16 | I²C 2 (clock), analog | touch sensors, clock |
| 17 | I²C 2 (data), analog | touch sensors, data |
| 20 | serial 5 (send), analog |  |
| 21 | serial 5 (receive), analog |  |
| 28 | serial 7 (receive) |  |
| 29 | serial 7 (send) | light 1 |
| 32 | input or output | keeps the servo converter off |
| 33 | input or output |  |
| 34 | serial 8 (receive) |  |
| 35 | serial 8 (send) | light 2 |
| 36 | input or output |  |
| 37 | input or output |  |
| 38 | analog |  |
| 39 | analog |  |
| 40 | analog |  |
| 41 | analog |  |
<!-- end -->

## To see the current that a braking motor gives back

Whoever wants to compare a real drive with the simulation needs the current in its supply wire, in both directions. The
sensor U1 in the box of the leg does not show that. It sits in front of the clamp, and the clamp lets nothing flow back
to the supply. U1 shows what the supply gives. What a braking motor gives back goes into the capacitors, into the other
motors, and at last into the brake resistor.

**The right place is behind the clamp, in the plus wire of one leg,** next to its fuse. In the box of the leg that is
wire 133, between F2 and the socket X1. There the sensor sees all three motors of the leg together: let two of them hang
limp, and it shows the third. The same small board as U1 does it, because it measures 31 A in both directions.

<!-- table: robot-sense -->
One more board like U1 costs $4.85, so one for each leg and one for the four roll drives cost about $24 together,
before tax and shipping.
<!-- end -->

Each sensor takes two solder joints in the power wire, 3.3 V, 0 V, and one of the free pins that can read a voltage
("analog" in the table above). No program reads such a pin yet. The box of the leg goes without it: the leg needs none
of it for its tests, and two more joints in the power wire are two more places that can come loose.

## What has to be settled before anyone buys

| Open | Why it matters |
| --- | --- |
| Contactor type with two feedback contacts, for 60 V DC in both directions | the type in the record has a 12 V coil and one auxiliary contact. A 24 V coil would keep the circuit of the box |
| Over-speed trip that does not depend on the Teensy | the hole [after a stop](#a-stop) |
| Clamp at 60 A, and how warm it gets in the trunk | the box tests it with 15 A only |
| Whether the servo converter really waits | while the bus fills through 22 Ω, at most 48² / (4 × 22) = 26 W get through. If the servos want more, the bus never fills and K2 stays open. So a Teensy pin keeps the converter off until both contactors are closed. The voltage at which its enable input switches is not verified |
| How the battery management joins the stop chain | its outputs are logic signals of at most 175 mA and need a relay (maker, from the parts record) |
| How much the battery can deliver into a short circuit | the main fuse must be able to break it |
| Type of radio stop | must open two separate contacts, and must open them without a signal |
| Room, cooling and weight in the trunk | nothing is placed yet. Head, neck and tail have the first claim on their room |
| Charging | outside the robot, by a person who stays with it. The place and the charger are not chosen |
