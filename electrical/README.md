# Electrics

Power, stop circuit, CAN and wiring for one leg, in full detail. For the whole robot there is a plan. Everything here
was calculated or simulated. **Nothing has been bought, built or measured yet, and nothing here is approved for
purchase.**

**To build it,** follow [chapter 12, wire the leg](../docs/guide/12-wire-the-leg.md). This folder says why it is built
that way.

The project starts with something smaller, the motor rig with one X4 and one X6. It has its own, simpler circuit. Many
of its parts move into the electronics box described here when the leg is built.

| Read | To learn |
| --- | --- |
| [`power.md`](power.md) | how 48 V reaches the drives, and what keeps it below their limit |
| [`stop_circuit.md`](stop_circuit.md) | what a stop does, every single failure, which tests to repeat and when |
| [`can.md`](can.md) | the CAN line, its two ends, the plug on the drives |
| [`boards.md`](boards.md) | the circuit board with controller and supervisor: how it works, terminals, what it survives. [`pcb/README.md`](pcb/README.md) says how to order and test it |
| [`robot.md`](robot.md) | the plan for the whole robot |
| [`wiring.yaml`](wiring.yaml) | every device, terminal, cable and wire. All drawings and tables come from it |
| [`boards.yaml`](boards.yaml) | circuit and terminals of the board as data |
| [`tests.yaml`](tests.yaml) | every measurement of the guide with its limits |
| [`bill.yaml`](bill.yaml) | what to buy, what a substitute must meet, price and source |

## Three levels

**Leg.** One electronics box feeds the three drives of a hind leg. A stop first lets the Teensy sit the leg down. The
stop relay opens the contactors after a fixed delay, whatever the Teensy does.

![Block diagram of the leg](../docs/guide/images/wiring/blocks-leg.svg)

**Bench.** The same box can feed the full motor bench with one or two drives. There a stop cuts the power at once, and
the second stop switch is the guard switch of the hood. [Chapter 5](../docs/guide/05-wire-the-bench.md) says what is
different.

![Block diagram of the bench](../docs/guide/images/wiring/blocks-bench.svg)

**Robot.** A plan with ratings and open points, not a wiring instruction.

![Block diagram of the robot](../docs/guide/images/wiring/blocks-robot.svg)

## Ratings of the box

<!-- table: ratings -->
| What | Rating | Source |
| --- | --- | --- |
| Supply | 42 to 49.2 V DC, set to 48 V, limited to 15 A | chosen |
| Never above | 55 V at the drives | maker of the drives |
| Main fuse F1 | 15 A, for at least 60 V DC | chosen |
| Outputs OUT-A and OUT-B | 15 A fuse each. Together no more than F1 | chosen |
| Plug on the drive, XT30(2+2) | 15 A for as long as you like | maker, from a search summary |
| Contactors K1, K2 | 20 A at 48 to 75 V DC, resistive load. Each has its three contacts in series | maker's catalog, from a search summary |
| Regen clamp | takes 1.3 kW while it brakes, 50 W on average | calculated, maker's resistor |
| 24 V side | 3 A fuse, takes about 1.2 A | estimated |
| Energy in the capacitors | 6.3 J at 48 V | calculated |
| Surroundings | dry room, 10 to 35 °C. Not for outdoors | chosen |
<!-- end -->

## Rules for everyone who works on it

48 V DC does not go through dry skin in a dangerous way, but it welds rings to wires and starts fires. The drives
behind it break fingers. The mains side of the two supplies, the voltage of the wall outlet, can kill: **never open
them, and use only their own mains plugs.**

1. **Who:** an adult who can solder and crimp and has read this page. Nobody works on the leg alone in the house.
2. **Off means:** stop button pressed, supply switched off, both mains plugs pulled, BUS LIVE lamp dark, and then less
   than 5 V measured between XD1 and XD0. With a broken clamp the capacitors need about 12 seconds to get there.
3. **One hand** when you measure with power on. Clip the black probe to XD0, use the red one with one hand. No rings,
   no watch, no necklace.
4. **Polarity:** measure every new plug before a drive sees it. A drive with swapped polarity is lost.
5. **Never plug or unplug a drive under power.**
6. **A blown fuse** gets replaced once by the same type, rated for at least 60 V DC. If it blows again, look for the
   cause. A common 32 V car fuse can keep burning at 48 V.
7. **Never bridge a switch of the stop circuit,** not even for one test.
8. **Do not go on after a stop that nobody can explain.**
9. **Two clicks after START. After every stop, BUS LIVE almost dark 2 seconds after the click of the contactors.** If
   either is missing, find out why before the next run.

## Teensy pins

The pin numbers come from [`robot/robot.yaml`](../robot/robot.yaml). A wire with more than 3.3 V destroys the Teensy,
so the two 24 V inputs pass optocouplers and the 48 V input passes a divider.

<!-- table: pins -->
| Teensy pin | Name in `robot.yaml` | Lead of TR-E-101 | Goes to |
| --- | --- | --- | --- |
| 2 | `stop_request_n` | STOP | KS: 14 |
| 3 | `contactor_feedback_n` | FB | K2: 14 |
| 4 | `supervisor_heartbeat` | HB | SUP: HB |
| 5 | `contactor_permit` | PERMIT | SUP: PERMIT |
| 6 | `fan_pwm` | FAN | FAN1: PWM |
| 7 | `status_red` | LAMP_R | H1: X2 |
| 8 | `status_green` | LAMP_G | H2: X2 |
| 9 | `loadcell_drdy_n` | DRDY | U5: DRDY |
| 10 | `loadcell_cs` | CS | U5: CS |
| 11 | `loadcell_mosi` | MOSI | U5: MOSI |
| 12 | `loadcell_miso` | MISO | U5: MISO |
| 13 | `loadcell_sck` | SCK | U5: SCLK |
| 14 | `bus_voltage` | VBUS | R6: 2 |
| 15 | `bus_current` | IBUS | U1: OUT |
| 22 | `can0_tx` | CAN0_H, CAN0_L | X3: 4, X3: 5 |
| 23 | `can0_rx` | CAN0_H, CAN0_L | X3: 4, X3: 5 |
| 24 | `thermistor_1` | T1 | XM: 1 |
| 25 | `thermistor_2` | T2 | XM: 2 |
| 26 | `thermistor_3` | T3 | XM: 3 |
| 27 | `thermistor_4` | T4 | XM: 4 |
<!-- end -->

## Cost

<!-- table: cost -->
| List | For | Lines with a price add up to | Lines | Without a price |
| --- | --- | --- | --- | --- |
| `box` | electronics box | USD 1,876 + EUR 143 + GBP 15 | 79 | 39 |
| `leg` | leg, on top of the box | USD 91 + EUR 1 | 13 | 7 |
| `bench` | full bench, on top of the box | USD 97 + GBP 11 + EUR 2 | 8 | 4 |
<!-- end -->

The leg needs `box` and `leg`. The circuit board with its parts is one line of `box`, and
[`pcb/README.md`](pcb/README.md#price) says how its price comes about. The prices were read in search results, mostly
without opening the shop's page. The lines without a price are mostly resistors, wire, screws and other things that any
electronics shop sells. Tax and shipping are not included.

## Change something

1. Change `wiring.yaml`, `boards.yaml`, `tests.yaml` or `calc.py`. Never change a drawing or a table by hand.
2. From the root of the repository:

   ```
   python -m electrical.check                # every check, the failure model and the simulations, about 2 minutes
   python -m electrical.generate --full      # draw all pictures, write all tables
   python -m pytest electrical               # tests, under a minute
   ```

The checks need Python with `pyyaml`. Drawing and the tests also need `numpy`. The simulations need ngspice (`apt-get
install ngspice`). Without it `check` leaves them out and says so.

What `check` looks at: every terminal exists and has the wires it can take, both boards match their circuit, each
signal reaches the Teensy pin of `robot.yaml`, no more than 3.3 V reaches the Teensy, every wire is protected by a
fuse and stays cool, voltage drop, 0 V and earth, CAN ends, colors, places in the box, quantities in the bill, the
values in the test tables.

## What is still open

| Open | Why it matters | How it gets settled |
| --- | --- | --- |
| The circuit board TR-E-101-102 | without it the box cannot be finished | designed, not ordered and never tried. [`pcb/README.md`](pcb/README.md) says how to order it and how to test it before it goes into the box |
| Type and contacts of the plug on the drives | it was read from the maker's 3D models only | the first drive on the motor rig shows it. [`can.md`](can.md#the-plug-on-the-drives) says what to measure |
| Whether a drive joins its two connectors inside | one of them stays open and is live if they are joined | measure on the first drive, always cover the free one |
| How long the contactors last | their maker allows 20 A at 48 V DC for a resistive load. Drives are not one, and nobody has tried | look at the contacts after the first hundred stops |
| Terminal numbers and the three small switches of the stop relay, terminal numbers of the relay sockets, print on the load-cell amplifier | written from memory or from search summaries, because the makers' own pages could not be opened | compare with the leaflet and the part in your hand before you wire it |
| How warm the box and the resistors get | estimated only | measure in the first long test |
| What the clamp does when it gets too hot | not found in its data sheet | the over-voltage trip works without it |
| How often the harness may bend at the joints | silicone wire stands it for long, but nobody has counted for this leg | look at it after the first hour, then every ten hours |
