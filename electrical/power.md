# Power

How 48 V gets from the supply to the drives of the leg, and why each part is there. The numbers come from `python -m
electrical.calc`, the simulations from the netlists in [`spice/`](spice/). Nothing is measured yet.

![Circuit of the 48 V side: supply, fuse F1, the contactors K1 and K2 in series with the precharge path around K2, current sensor, clamp, bus with capacitor and voltmeter, fuse F2 and the socket for the leg](../docs/guide/images/wiring/circuit-48v.svg)

## The way of the current

1. **Supply PS1**, set to 48 V, current limit 15 A, over-voltage protection 52 V. It is the one of the motor rig.
2. **Fuse F1** right where the lead enters the box.
3. **Contactors K1 and K2.** Two, because one alone could weld and then nothing would cut the power. Each has its three
   contacts in series, because three short arcs go out much sooner than one long one.
4. **Precharge:** relay K5 and the 22 Ω resistor R1 lead around K2.
5. **Current sensor U1.**
6. **Regen clamp U2** with its brake resistor R2. Current passes it only toward the drives.
7. **BUS + block XD1** with the capacitor C1, the bleeder R4 and the voltmeter BUS LIVE.
8. **Fuse F2**, then the socket X1 for the leg. XD1 and XD0 have free terminals for one more output. It would need a
   fuse of its own.

## What the drives take

The current in a motor's windings is not the current from the bus. A drive works like a step-down converter: at
standstill the bus pays only for the heat in the windings. An X4 at stall carries 21 A in its windings and takes about 7
A from the bus.

<!-- table: loads -->
| Load | Power from the bus | At 48 V | At 42 V | Lasts |
| --- | --- | --- | --- | --- |
| One X4 holds 8.5 N·m | 17 W | 0.3 A | 0.4 A | as long as you like |
| One X4 at its rated 10.5 N·m and 83 rpm (maker's efficiency) | 141 W | 2.9 A | 3.4 A | 600 s |
| One X4 at a leg's torque limit, 21 N·m, standing still, hot | 107 W | 2.2 A | 2.6 A | 34 s |
| Four X4 at this limit at the same time, the most that fits on one CAN line | 429 W | 8.9 A | 10.2 A | 34 s |
| One X4 at its stall torque, 36 N·m, hot | 354 W | 7.4 A | 8.4 A | 5 s |
| One X6 at its rated 20 N·m and 153 rpm (maker's efficiency) | 441 W | 9.2 A | 10.5 A | 600 s |
| One X6 at 30 N·m, standing still, hot | 165 W | 3.4 A | 3.9 A | 15 s |
| One X6 at 60 N·m, standing still, winding at 20 °C | 521 W | 10.8 A | 12.4 A | 5 s |
| One X6 at 60 N·m, standing still, winding at 100 °C | 685 W | 14.3 A | 16.3 A | 5 s |
| The leg: all three X4 at their torque limits, hot, each at 2 rad/s | 423 W | 8.8 A | 10.1 A | 10 s |
| A leg with an X6 in its knee: two X4 and the X6 at their torque limits, hot, each at 2 rad/s | 636 W | 13.3 A | 15.1 A | 10 s |
<!-- end -->

A hind leg with three X4 needs 8.8 A at the most. The hardest case for this box is a leg with an X6 in its knee, as the
front legs have it: 13.3 A. [This table](README.md#a-leg-with-an-x6-in-its-knee) compares it with every rating of the
box.

## Never above 55 V

A drive that brakes sends energy back. A bench supply cannot take it, so the voltage climbs. One X4 that brakes as hard
as it can gives back 182 W, three of them 546 W, a leg with an X6 in its knee 967 W (calculated). Without a clamp the
bus would pass 55 V after about 4 ms, with the X6 after 2 ms.

<!-- table: levels -->
| Bus voltage | What happens | Source |
| --- | --- | --- |
| 40 V | Lowest voltage at which the firmware arms the drives | `robot.yaml` |
| 42 to 49.2 V | Range of the robot's 12S battery | `robot.yaml` |
| 48 V | Setting of the supply PS1 | chosen |
| 50.5 V | The clamp brakes with the supply at 48 V | maker, supply + 2.5 V at most |
| 51.7 V | The clamp brakes with the supply at 49.2 V | maker, supply + 2.5 V at most |
| 52 V | The supply's own over-voltage protection | setting |
| 52.9 to 53.9 V | The comparators on TR-E-102 cut the power | calculated from the parts' tolerances |
| 54 V | The Teensy withdraws its permit | `robot.yaml` |
| 55 V | Limit of the drives. Never above it | maker |
<!-- end -->

**Why a bought clamp.** The ODrive Regen Clamp works without a signal and without the Teensy. It blocks the way back to
the supply with an ideal diode and burns the surplus in a 2 Ω resistor as soon as the bus is 2.5 V above the supply
side. That is not a fixed 52.5 V: it follows the supply. Its highest value, with the supply at 49.2 V, is still below
the 52.5 V of `robot.yaml`.

**What the clamp cannot do.** If the supply itself is turned up, both sides rise together and the clamp does nothing.
Therefore the supply's own protection is set to 52 V, and two comparators on the supervisor watch the supply side and
the bus and cut the power. The Teensy watches the bus too.

**How long it can brake.** The resistor stands 50 W on average. When the standing leg falls once with the extra weight
of the stand's setup C, that brings 8 to 9 J, which the clamp burns in less than 10 ms (calculated). If braking goes on
for long, the thermal switch TH1 on the aluminium plate opens at 85 °C and the power goes off.

**How you see that it works.** At every stop it has to burn what is left in the capacitors: without drives, BUS LIVE
then shows less than 10 V after 2 seconds, with a broken clamp still more than 20 V (simulated). [Chapter
12](../docs/guide/12-wire-the-leg.md#f3-the-first-braking-with-this-box) also tries it with a motor that brakes.

**The search for other clamps** ended without a better one. The RobotDigg look-alike brakes at a fixed 26.5 V, others
were too large, too expensive or made for 24 V. The SureStep STP-DRVA-RC-050A burns 250 W at 50 V: enough for one motor,
not for a leg. [What a clamp for the leg must be able to do](README.md#what-a-substitute-must-be-able-to-do) stands with
the prices.

## Precharge

An empty capacitor of 4,700 µF on a closing contact is a short circuit for a moment, and it welds contacts. So START
closes K1 and K5 first. The bus fills through R1. The supervisor lets K2 close only when the bus has reached 80 % of the
supply voltage. In simulation that takes 0.4 s, and K2 then closes over a gap of about 7 V.

If the bus has a short circuit, it never gets to 80 %: K2 stays open and R1 limits the current to 2.2 A. You hear one
click instead of two. Press a stop button. If nobody does, TH1 cuts the power once the plate is hot.

This is why the order on the leg is OUTPUT first, then START. The other way round works too: K2 waits until the 48 V
have come and the bus is full.

## Fuses and wire

A fuse protects the wire behind it, not the drive. Every wire in the box can carry more than its fuse lets through for
minutes. **With the supply at 15 A a short circuit blows no fuse:** the supply holds the current at 15 A, its voltage
falls to almost nothing, and the drives stop. The fuses are for a wrong setting, a stronger supply, or later a battery.

<!-- table: gauges -->
| Wire | Copper | Resistance | Steady current for 40 K rise, bundled | Protected by | Temperature with 135 % of the fuse's rating |
| --- | --- | --- | --- | --- | --- |
| 14 AWG | 2.08 mm² | 8.4 mΩ/m | 21 A | F1, F2: 15 A | 67 °C |
| 16 AWG | 1.31 mm² | 13.4 mΩ/m | 16 A | F2: 15 A | 94 °C |
| 18 AWG | 0.82 mm² | 21.3 mΩ/m | 11 A | F4: 3 A | 36 °C |
| 20 AWG | 0.52 mm² | 33.7 mΩ/m | 8 A | F4: 3 A | 40 °C |
| 24 AWG | 0.2 mm² | 87.5 mΩ/m | 5 A | F4: 3 A, or a resistor at the source | 56 °C |
<!-- end -->

The thin sense wires start with a resistor of 100 kΩ whose own leg sits in the terminal. Behind it less than 1 mA can
flow, so they need no fuse.

<!-- table: drops -->
| Drive | Supply to drive and back | Lost in the hardest use | With an X6 in the knee |
| --- | --- | --- | --- |
| Roll drive (M7) | 122 mΩ | 1.1 V | 1.6 V |
| Pitch drive (M8) | 120 mΩ | 1.1 V | 1.6 V |
| Flexion drive (M9) | 127 mΩ | 1.1 V | 1.7 V |
<!-- end -->

"There and back" counts wire, contacts, fuses, contactors, sensor and clamp. Those shares are estimated from data
sheets.

## A swapped supply lead

The clamp and the drives do not survive swapped polarity. If plus and minus are swapped, −48 V stand at F1 and at the
first terminal of K1, and go no further: K1 is open until START. The first measurement of the 48 V (V21) shows it. If
somebody presses START all the same, the bridge rectifier D1 behind K1 carries the supply's current, the supply goes
into its current limit at about 2 V, and nothing else sees a wrong voltage. This works only if the current limit is set
to 15 A or less.

## The two wires that have 48 V before START

**Only 101, from the supply to F1, and 106, from F1 to K1.** Nothing in the box ends a contact between one of them and a
24 V wire: the supply holds its limit of 15 A, and F1 does not open at 15 A
([more](boards.md#when-48-v-touch-the-24-v-side)). And if one of them touches the bus behind K2, no red button can
switch the leg off. So D1 and the sense wire of the supply hang behind K1, and these two wires get a second insulation:
106 over its whole length, 101 from the gland to F1.

How else could they meet a 24 V wire? We went along both of them:

| Place | What lies near | What keeps them apart |
| --- | --- | --- |
| K1, upper row | 106 ends at terminal 1. Beside it stand A1, 13 and 21 with 215, 322 and 316 | Each of the three is held by a cable tie of its own 20 mm before the contactor, none tied to 106 or to another. A ferrule on every end, so no strand sticks out |
| F1 and the stop relay below it | the lower end of F1 and the upper terminals of KS, 28 mm apart | both kinds of terminals lie deep in their housing |
| Between F1 and K1 | 106 goes up here | only 107 of the same contactor runs beside it |
| From gland A to F1 | 215 on its way to K1: A1. The voltmeter's 138 and 139, which are part of the bus | these three cannot avoid 101. They lie flat on the plate, and 101 passes over them with at least 20 mm of air |
| Through the box | the other bundles | no other wire comes near 101 or 106 in the drawings. A test looks after that. Keep it like that in the box |
| Left wall | gland A for the supply lead, gland C for the 24 V adapter, 100 mm apart | glands that hold the cables |
| Outside | the supply lead and the adapter's lead on the floor | a crushed cable could join them: lay them where nobody steps, apart from each other |

## Where 0 V and earth meet

At one point: the star block XD0. Four 0 V sides meet there: the 48 V side, the 24 V side, the logic, and the earth of
the box.

- **Drive currents stay out of the logic.** The return current of the drives flows from the plugs straight to XD0 and
  never through the 0 V of the Teensy. The 0 V of a drive differs from that of the CAN transceiver by less than 1 V. CAN
  stands 2 V.
- **Earth joins 0 V once,** through wire 104. If a 48 V wire touches metal, the frame stays at 0 V, the supply runs into
  its current limit and the drives stop. Without wire 104 the frame would be live, and nobody would notice. A second
  joint would let drive current flow through the frame.
- **Each half of the circuit board has two 0 V wires** that end on different blocks. With only one, a broken wire could
  let current find another way through the electronics and keep a relay on.
- **The computer is separate.** The USB isolator keeps its earth, and a mistake in the box, away from it.

## Heat in the box

<!-- table: heat -->
| Heat in the box | W |
| --- | --- |
| coils of K1 and K2 | 10.8 |
| stop relay KS | 4.0 |
| coils of K3 and K5 | 2.0 |
| both bleeders | 4.6 |
| contacts, fuses, clamp at 15 A | 7.0 |
| 5 V converter, Teensy, boards | 3.5 |
| Sum | 32 |
<!-- end -->

The closed steel box gives this off with a rise of about 10 K (estimated). It needs no openings. The fan stirs the air
and blows along the plate with the resistors.

## Simulations

`python -m electrical.simulate` runs these cases with ngspice. The supervisor in them is written from `boards.yaml`, the
same file that describes the board to its maker.

<!-- table: simulations -->
| Netlist | Case | Result (simulated) | Within limits |
| --- | --- | --- | --- |
| watchdog | heartbeat 250 Hz, then stuck low | 12.1 V at the coil of K3, K3 lets go after 42 ms | yes |
| watchdog | heartbeat 250 Hz, then stuck high | 12.1 V at the coil of K3, K3 lets go after 152 ms | yes |
| watchdog | heartbeat 125 Hz, then stuck high | 11.4 V at the coil of K3, K3 lets go after 151 ms | yes |
| watchdog | all tolerances against it: weak capacitors, low supply, high drops, warm coil | 10.7 V at the coil of K3 | yes |
| watchdog | all tolerances the other way: is the coil overloaded, does it let go in time? | 12.7 V at the coil of K3, K3 lets go after 181 ms | yes |
| watchdog | no heartbeat at all, pin held at 5 V | K3 stays off: one pulse of 33 mA when the permit comes, 69 mA are needed | yes |
| watchdog | permit withdrawn while the heartbeat runs | K3 lets go after 42 ms | yes |
| watchdog | bus at 54.0 V | K3 stays off, at most 0.0 mA in its coil | yes |
| watchdog | supply at 54.0 V | K3 stays off, at most 0.0 mA in its coil | yes |
| start | normal start | K2 closes 0.37 s after START with 7.4 V across it, 82 A for a moment, R1 takes 7 J | yes |
| start | supply limited to 1 A, as in the first tests | K2 closes 0.42 s after START with 7.4 V across it, 76 A for a moment, R1 takes 6 J | yes |
| start | lowest supply voltage | K2 closes 0.37 s after START with 6.6 V across it, 74 A for a moment, R1 takes 5 J | yes |
| start | supply far too low: K2 stays open | R1 takes 57 W at most and 4 J in the first second | yes |
| start | short circuit on the bus: K2 stays open | R1 takes 107 W at most and 97 J in the first second | yes |
| brake | three X4 push back 546 W for 0.3 s, supply at 48 V | at most 50.9 V at the drive, the brake resistor takes 160 J | yes |
| brake | three X4 push back 546 W for 0.3 s, supply at 49.2 V | at most 52.1 V at the drive, the brake resistor takes 159 J | yes |
| brake | two X4 and an X6 push back 967 W for 0.3 s, supply at 48 V | at most 51.1 V at the drive, the brake resistor takes 283 J | yes |
| overvoltage | supply turned up at 10 V per second | trip at 53.4 V, the bus reaches 54.1 V | yes |
| stop | clamp works, no drives connected | 6 V after 2 s, dark (below 6 V) after 1.9 s | yes |
| stop | clamp works, its capacitors all at the input | 8 V after 2 s, dark (below 6 V) after 2.5 s | yes |
| stop | clamp works, its capacitors all at the output | 4 V after 2 s, dark (below 6 V) after 1.2 s | yes |
| stop | clamp works, capacitors all at the output, a voltmeter that takes nothing | 7 V after 2 s, dark (below 6 V) after 2.7 s | yes |
| stop | clamp broken, no drives connected | 29 V after 2 s, dark (below 6 V) after 6.6 s | yes |
| stop | clamp broken, a voltmeter that takes 20 mA | 26 V after 2 s, dark (below 6 V) after 4.9 s | yes |
<!-- end -->

**The supply's own over-voltage protection at 52 V is the first line. Set it.** The comparators need up to 0.21 s until
the contactors are open. In the worst case they keep the bus below 55 V only if the supply climbs by less than 5 V per
second (calculated), and a hand on a coarse knob can be faster. With average parts the limit is about 20 V per second
(simulated).

## Not certain

- The contactors may switch 20 A at 48 to 75 V DC with a resistive load (maker's catalog, from a search summary). How
  long their contacts last with drives behind them is not known.
- The currents of the drives are calculated from the maker's winding resistance and test tables, for windings at 20 and
  100 °C.
- The clamp's behavior is taken from its data sheet. How it shares its 800 µF between input and output is unknown, so
  the simulation tries both extremes.
- Current sensor: ±31 A, 45 mV per ampere, zero at half the 3.3 V supply (maker, from a search summary).
