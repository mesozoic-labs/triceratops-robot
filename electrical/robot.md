# The whole robot: a plan

This page plans the electrics of the complete robot. It is **not a wiring instruction**, and nothing in it is approved
for purchase. The leg comes first: whatever its tests change will change this plan too. Parts with prices stand in the
list `robot` of [`bill.yaml`](bill.yaml), mostly taken from the [parts
record](../hardware/triceratops_kickoff/PARTS_PREMIUM.md).

![Block diagram of the robot](../docs/guide/images/wiring/blocks-robot.svg)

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

All rows are calculated, except the walking power, which the design record assumes. The battery of 146.5 Wh lasts 25
to 45 minutes of walking, if four fifths of it are used (calculated from 280 and 150 W).

## The parts and why

| Part | Plan | Why |
| --- | --- | --- |
| Battery | two packs with 6 cells each in series, 3.3 Ah | small enough for the trunk, two packs charge with ordinary chargers |
| Battery management | watches every cell. Its "discharge allowed" output becomes one more condition for the supervisor | a flat or hot battery makes the robot sit, and then takes the power. Decided in the record: D47 |
| Tether | a 48 V supply on the ground for work on a cable | the battery stays full, and the robot can stand for hours |
| Ideal diodes | one behind the battery, one behind the tether | neither feeds the other. Braking current cannot reach a battery that has switched itself off |
| Main fuse | 50 to 60 A, for at least 58 V DC | protects a trunk line of 10 AWG. The 100 A fuse in the record would let that wire burn |
| Contactors | two in series, each with a feedback contact, with the same precharge as in the electronics box | one welded contactor must not keep the drives alive |
| Clamp | active, 10.5 A or more at 52.5 V | see below |
| Leg fuses | 15 to 20 A for each leg, and one for the roll drives | a leg can fail and the others can still sit down. 14 AWG to each leg |
| Stop relay and supervisor board | the same as in the box, with 1.5 s delay | already tested on the leg |
| Stop button | on the robot's back, two contacts | for the person beside it |
| Radio stop | a receiver that opens two contacts when its signal is lost | for the person at a distance. Decided in the record: D15 |
| Converters in front of the contactors | 24 V isolated for the stop circuit and the Teensy, 12 V for the computer, 5 V for sound and light | these must live through a stop: to record why it happened, and to show it |
| A fuse for each converter in front of the contactors | 3 A for the one that makes 24 V, 5 A at most for the others. Made for at least 58 V DC, at the battery's end of the wire | if 48 V ever touch the 24 V side, the supervisor board shorts it so that every coil drops, and only this fuse ends that current. [Why](boards.md#when-48-v-touch-the-24-v-side) |
| Converters behind the contactors | servos of head, neck, jaw and tail | a stop must also take the power of everything that can pinch |

## Never above 55 V

A full battery stands at 49.2 V and the drives allow 55 V. Between them lie only 5.8 V. The design record estimates
that a push which knocks the robot over sends 3 to 4 J back, at up to 550 W.

- **Capacitors alone are not enough.** 13,000 µF at 49.2 V would climb to 55.1 V with 4 J (calculated).
- **An active clamp is needed.** To burn 550 W at 52.5 V it must carry 10.5 A, so its resistor may have at most 5 Ω.
- **First candidate:** the ODrive Regen Clamp of the electronics box. It compares its two sides, and with a full
  battery in front of it it would start at 51.7 V. What has to be tested: 60 A through it, and its cooling in a closed
  trunk.

## A stop

1. Stop button, radio stop, a lost heartbeat, too much voltage, or a word from the battery management opens the stop
   chain. The servos of head and tail lose their power at once.
2. The Teensy sits the robot down in the time that `robot.yaml` gives, then withdraws its permit.
3. The contactors open. If the Teensy does nothing, the stop relay opens them after its fixed delay.
4. Computer, sound and light stay on. All drives are off, and so are the servos.
5. Nothing starts again before somebody has pressed START on the robot.

One hole stays: **a controller that has gone wrong keeps power for up to 1.5 s after a stop.** So the robot needs an
over-speed trip that does not run on the Teensy: a second small controller that listens on the three CAN lines, and
whose contact cuts K3 at once when a joint moves too fast. It is not designed yet.

## CAN

Three lines with four drives each. This is decided (A7 in the [decision
log](../hardware/triceratops_build/DECISION_LOG.md)).

| Bus | Drives | Shape |
| --- | --- | --- |
| 0 | pitch and flexion of both front legs | left leg, trunk, right leg |
| 1 | pitch and flexion of both hind legs | the same |
| 2 | the four roll drives | one line through the trunk |

- **The transceiver sits in the middle** of buses 0 and 1, so its own 120 Ω resistor is off. The two ends are in the
  plugs of the two flexion drives, exactly as on the single leg.
- **One M12 plug per leg** for CAN, and **one power plug** that locks and stands 20 A. A leg comes off with two plugs,
  one hose of cables and four screws.
- With a leg taken off, its line has lost an end. Plug a terminating plug into the M12 socket before you test the
  other leg.
- Each bus has its own transceiver and its own controller in the Teensy.

## Head, neck, jaw, tail, light and sound

The robot has to be expressive. [docs/expression.md](../docs/expression.md) plans head, neck, jaw, eyes, tail, sound,
light and touch: their room, their plugs and [what each port may draw](../docs/expression.md#power-and-the-stop). The
electrics give them this:

- **Servo power that a stop takes in two ways:** at once, because the servo converter's enable pin hangs on the
  instant contact of the stop relay, and at the latest with the contactors, because the converter sits behind them.
- **Power that stays on** for eyes, light and sound, from a converter of its own. The Teensy's 5 V stays out of it.
- **Two return wires,** one for the servos and one for everything that stays on. They meet at one place, beside the
  converters, and are joined to the star point only there.
- **Data over USB from the computer.** Nothing of the expression may hang on the CAN lines of the legs, or run in the
  Teensy's motor loop.
- **Free Teensy pins.** The box for bench and leg leaves all of them unused:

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

## What has to be settled before anyone buys

| Open | Why it matters |
| --- | --- |
| Contactor type with two feedback contacts, for 60 V DC in both directions | the type in the record has a 12 V coil and one auxiliary contact. A 24 V coil would keep the circuit of the box |
| Over-speed trip that does not depend on the Teensy | the hole above |
| Clamp at 60 A, and how warm it gets in the trunk | the box tests it with 15 A only |
| Whether the servo converter really waits | while the bus fills through 22 Ω, at most 48² / (4 × 22) = 26 W get through. If the servos want more, the bus never fills and K2 stays open. So a Teensy pin keeps the converter off until both contactors are closed. The voltage at which its enable pin switches is not verified |
| How the battery management joins the stop chain | its outputs are logic signals of at most 175 mA and need a relay (maker, from the parts record) |
| How much the battery can deliver into a short circuit | the main fuse must be able to break it |
| Type of radio stop | must open two separate contacts, and must open them without a signal |
| Room, cooling and weight in the trunk | nothing is placed yet. Head, neck and tail have the first claim on their room |
| Charging | outside the robot, by a person who stays with it. The place and the charger are not chosen |
