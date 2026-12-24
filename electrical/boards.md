# The two boards

Two small boards sit in the electronics box. The **controller board TR-E-101** carries the Teensy and makes its pins
safe. The **supervisor board TR-E-102** decides, without any program, whether the drives may have power.

A board maker will build both as printed circuit boards and fit their parts. **Those boards are not designed yet.**
This page and [`boards.yaml`](boards.yaml) say what they must do. Both circuits exist in the computer only: the
supervisor board was simulated, neither was built.

What a printed board must keep:

1. The circuit: the nets below, and every value.
2. One screw terminal for each terminal below, with its name printed beside it. Each takes a wire of 24 to 20 AWG with
   a ferrule.
3. The Teensy sits in sockets, so that it can be taken out for the first test with power and replaced.
4. **Both 0 V terminals.** They go to two different blocks. With only one, a broken wire could let current find
   another way and hold a relay on.
5. No 48 V on the board. The 100 kΩ resistors of the voltage inputs stay at the other end of their wires, right at the
   48 V terminals, so that these thin wires can never carry much current.
6. Four holes for M3 and at most 176 × 54 mm, or `wiring.yaml` gets a new place for it. The box has room for a little
   more.
7. **HB stands 5 V.** One test of [chapter 12](../docs/guide/12-wire-the-leg.md#e5-three-more-tests) joins it to
   terminal 5V, to prove that a steady voltage does not hold K3.

What a printed board should have in addition:

- **Test points with names** on the nets VREF, REF40, BUS80, SUP80, EN34 and RES. Chapter 12 measures VREF and REF40.
  With the circuit below, the only place for the probe is the leg of a chip.
- **What head, neck and tail ask for:** a socket for touch sensors, two light outputs, a terminal that holds the servo
  converter off, and a header with the free pins. The list is in
  [`docs/expression.md`](../docs/expression.md#for-the-circuit-boards-and-the-wiring). None of it is in the circuit
  below.
- **A part that shorts the 24 V side when 48 V touches it.** The stop relay is made for 24 V + 20 %. A suppressor
  diode of about 28 V between 24V and 0V could protect it, if it stands the 15 A of the 48 V supply or fails as a
  short. Not calculated, and not in the circuit below.

## Controller board TR-E-101

![Circuit of the controller board](../docs/guide/images/wiring/circuit-controller.svg)

| Part of the circuit | Why |
| --- | --- |
| Optocouplers U102 and U103 | The stop request and the contactor feedback are 24 V. Light carries them to the 3.3 V side |
| R105, D101, C101 | R105 and the 100 kΩ at the bus divide the bus voltage by 20.6. D101 leads anything above 3.3 V away |
| R106, C102 | Smooth the reading of the current sensor. R106 limits the current if the sensor fails |
| R111 to R124, C111 to C114, D111 to D114 | Four thermistor inputs. They stand a touch of 24 V |
| U104 | Switches the two lamps and the fan's speed input. The fan signal passes it twice, so that high means fast |

<!-- table: board-101-terminals -->
| Terminal | Carries | Goes to | Wire | Type |
| --- | --- | --- | --- | --- |
| **5V** | in: 5 V, 0.3 A, for the Teensy and everything on 3.3 V | XV: 2 | 402 | 24 AWG orange |
| **CAN_RX** | in: 3.3 V, from the CAN module | U3: RX | 416 | 24 AWG green |
| **CAN_TX** | out: 3.3 V, to the CAN module | U3: TX | 415 | 24 AWG green |
| **SCK** | out: 3.3 V, to the load-cell amplifier | U5: SCLK | 446 | 24 AWG green |
| **3V3_CAN** | out: 3.3 V, 0.1 A, feeds the CAN module | U3: VCC | 413 | 24 AWG pink |
| **0V_CAN** | 0 V of the CAN module | U3: GND | 414 | 24 AWG grey |
| **3V3_CUR** | out: 3.3 V, 20 mA, feeds the current sensor | U1: VCC | 421 | 24 AWG pink |
| **0V_CUR** | 0 V of the current sensor | U1: GND | 422 | 24 AWG grey |
| **IBUS** | in: 0 to 3.3 V from the current sensor, 1.65 V at 0 A | U1: OUT | 423 | 24 AWG green |
| **VBUS** | in: bus voltage behind 100 kΩ that sit at the bus, 2.3 V at 48 V | R6: 2 | 432 | 24 AWG green |
| **LAMP_R** | out: joins the red lamp's minus with 0 V, 24 V, 20 mA | H1: X2 | 225 | 24 AWG green |
| **LAMP_G** | out: joins the green lamp's minus with 0 V, 24 V, 20 mA | H2: X2 | 226 | 24 AWG green |
| **FAN** | out: fan speed, 25 kHz, joins the fan's input with 0 V. The fan itself pulls it up to 5 V | FAN1: PWM | 412 | 24 AWG green |
| **T1** | in: thermistor 1 against 0 V | XM: 1 | 451 | 24 AWG green |
| **T2** | in: thermistor 2 against 0 V | XM: 2 | 452 | 24 AWG green |
| **T3** | in: thermistor 3 against 0 V | XM: 3 | 453 | 24 AWG green |
| **T4** | in: thermistor 4 against 0 V | XM: 4 | 454 | 24 AWG green |
| **0V** | 0 V, first wire | XD4: 2 | 407 | 20 AWG grey |
| **HB** | out: 3.3 V, changes in every pass of the control loop | SUP: HB | 410 | 24 AWG green |
| **PERMIT** | out: 3.3 V means power allowed | SUP: PERMIT | 411 | 24 AWG green |
| **DRDY** | in: 3.3 V, from the load-cell amplifier | U5: DRDY | 447 | 24 AWG green |
| **CS** | out: 3.3 V, to the load-cell amplifier | U5: CS | 443 | 24 AWG green |
| **MOSI** | out: 3.3 V, to the load-cell amplifier | U5: MOSI | 444 | 24 AWG green |
| **MISO** | in: 3.3 V, from the load-cell amplifier | U5: MISO | 445 | 24 AWG green |
| **3V3_ADC** | out: 3.3 V, 20 mA, feeds amplifier and load cell | U5: VDD | 441 | 24 AWG pink |
| **0V_ADC** | 0 V of amplifier and load cell | U5: GND | 442 | 24 AWG grey |
| **STOP** | in: 24 V while nobody asks for a stop, 13 mA | KS: 14 | 321 | 24 AWG green |
| **FB** | in: 24 V while both contactors are closed, 13 mA | K2: 14 | 324 | 24 AWG green |
| **0V2** | 0 V, second wire, from the other side of the box | XD4: 12 | 427 | 20 AWG grey |
<!-- end -->

<!-- table: board-101-parts -->
| Part | What | Must be |
| --- | --- | --- |
| U101 | Teensy 4.1 microcontroller board | Teensy 4.1, no other type |
| U102, U103 | Optocoupler, DIP-4 | PC817, LTV-817 or EL817 |
| R101, R102 | Resistor 1.8 kΩ, 0.6 W | 0.6 W metal film |
| R103, R104, R111, R112, R113, R114 | Resistor 10 kΩ, 1 % | 1 %, 0.25 W. An assortment has all plain values |
| R105 | Resistor 5.1 kΩ, 0.1 % | 0.1 % |
| C101, C102, C111, C112, C113, C114 | Capacitor 100 nF, ceramic | 100 nF, 50 V |
| D101, D111, D112, D113, D114 | Small Schottky diode | Schottky, 30 V, 200 mA |
| R106, R107 | Resistor 1 kΩ, 1 % | 1 %, 0.25 W |
| U104 | Eight drivers, DIP-18 | ULN2803 |
| R121, R122, R123, R124 | Resistor 22 kΩ, 1 % | 1 %, 0.25 W |
<!-- end -->

<details><summary>Nets: which pins belong together</summary>

<!-- table: board-101-nets -->
| Net | Joins |
| --- | --- |
| 5V | U101 pin VIN, terminal **5V** |
| 0V | U101 pin GND1, U101 pin GND2, U101 pin GND3, U102 pin 2, U102 pin 3, U103 pin 2, U103 pin 3, R105 pin 2, C101 pin 1, C102 pin 2, U104 pin 9, C111 pin 2, C112 pin 2, C113 pin 2, C114 pin 2, terminal **0V**, terminal **0V2**, terminal **0V_CAN**, terminal **0V_ADC**, terminal **0V_CUR** |
| 3V3 | U101 pin 3V3a, U101 pin 3V3b, R103 pin 2, R104 pin 2, D101 pin 2, R107 pin 2, R111 pin 2, R112 pin 2, R113 pin 2, R114 pin 2, D111 pin 2, D112 pin 2, D113 pin 2, D114 pin 2, terminal **3V3_CAN**, terminal **3V3_ADC**, terminal **3V3_CUR** |
| STOP | terminal **STOP**, R101 pin 2 |
| LED_STOP | R101 pin 1, U102 pin 1 |
| P2 | U102 pin 4, R103 pin 1, U101 pin 2 |
| FB | terminal **FB**, R102 pin 2 |
| LED_FB | R102 pin 1, U103 pin 1 |
| P3 | U103 pin 4, R104 pin 1, U101 pin 3 |
| VBUS | terminal **VBUS**, R105 pin 1, C101 pin 2, D101 pin 1, U101 pin 14 |
| IBUS | terminal **IBUS**, R106 pin 1 |
| P15 | R106 pin 2, C102 pin 1, U101 pin 15 |
| P7 | U101 pin 7, U104 pin 1 |
| P8 | U101 pin 8, U104 pin 3 |
| P6 | U101 pin 6, U104 pin 7 |
| FAN_N | U104 pin 12, U104 pin 5, R107 pin 1 |
| LAMP_R | U104 pin 18, terminal **LAMP_R** |
| LAMP_G | U104 pin 16, terminal **LAMP_G** |
| FAN | U104 pin 14, terminal **FAN** |
| T1 | terminal **T1**, R111 pin 1, R121 pin 1 |
| T2 | terminal **T2**, R112 pin 1, R122 pin 1 |
| T3 | terminal **T3**, R113 pin 1, R123 pin 1 |
| T4 | terminal **T4**, R114 pin 1, R124 pin 1 |
| P24 | R121 pin 2, C111 pin 1, D111 pin 1, U101 pin 24 |
| P25 | R122 pin 2, C112 pin 1, D112 pin 1, U101 pin 25 |
| P26 | R123 pin 2, C113 pin 1, D113 pin 1, U101 pin 26 |
| P27 | R124 pin 2, C114 pin 1, D114 pin 1, U101 pin 27 |
| HB | U101 pin 4, terminal **HB** |
| PERMIT | U101 pin 5, terminal **PERMIT** |
| CAN_TX | U101 pin 22, terminal **CAN_TX** |
| CAN_RX | U101 pin 23, terminal **CAN_RX** |
| DRDY | U101 pin 9, terminal **DRDY** |
| CS | U101 pin 10, terminal **CS** |
| MOSI | U101 pin 11, terminal **MOSI** |
| MISO | U101 pin 12, terminal **MISO** |
| SCK | U101 pin 13, terminal **SCK** |
<!-- end -->

Diodes: pin 1 is the anode, pin 2 the cathode, the end with the ring. Capacitors with polarity: pin 1 is plus.

</details>

## Supervisor board TR-E-102

![Circuit of the supervisor board](../docs/guide/images/wiring/circuit-supervisor.svg)

[`stop_circuit.md`](stop_circuit.md#the-supervisor-board) explains how it works.

<!-- table: board-102-terminals -->
| Terminal | Carries | Goes to | Wire | Type |
| --- | --- | --- | --- | --- |
| **5V** | in: 5 V, 0.1 A, for driver and comparators | XV: 3 | 403 | 24 AWG orange |
| **K2-** | out: joins the minus of K2's coil with 0 V, 24 V, 0.23 A | K2: A2 | 222 | 20 AWG violet |
| **K3+** | out: about 12 V, 0.1 A, for the coil of K3 through the thermal switch | TH1: 1 | 210 | 20 AWG violet |
| **VSUP** | in: supply voltage before the contactors, behind 100 kΩ, 2.2 V at 48 V | R8: 2 | 436 | 24 AWG green |
| **0V** | 0 V, first wire, 0.4 A | XD4: 3 | 408 | 20 AWG grey |
| **24V** | in: 24 V, 0.4 A, for the coils | XD2: 3 | 209 | 20 AWG brown |
| **PERMIT** | in: permit, 3.3 V | IO: PERMIT | 411 | 24 AWG green |
| **HB** | in: heartbeat, 3.3 V, must stand 5 V | IO: HB | 410 | 24 AWG green |
| **VBUS** | in: bus voltage behind 100 kΩ, 2.2 V at 48 V | R7: 2 | 434 | 24 AWG green |
| **0V2** | 0 V, second wire, from the other side of the box | XD3: 7 | 426 | 20 AWG blue |
<!-- end -->

<!-- table: board-102-parts -->
| Part | What | Must be |
| --- | --- | --- |
| U201 | Driver chip L293D, DIP-16 | L293D with diodes inside, not L293 |
| C204, C205, C207, C210, C209, C208 | Capacitor 100 nF, ceramic | 100 nF, 50 V |
| C203, C202 | Capacitor 100 µF, 63 V | 100 µF ±20 %, 50 V or more, at most 10 mm across, 105 °C |
| R201 | Resistor 1 kΩ, 1 % | 1 %, 0.25 W |
| R202, R209 | Resistor 10 kΩ, 1 % | 1 %, 0.25 W. An assortment has all plain values |
| R203 | Resistor 2.2 kΩ, 1 % | 1 %, 0.25 W |
| R204 | Resistor 22 kΩ, 1 % | 1 %, 0.25 W |
| R205, R206 | Resistor 18 Ω, 1 W | 1 W, 5 %, fits 4 holes |
| C201 | Capacitor 220 µF, 63 V | 220 µF ±20 %, 50 V or more, at most 10 mm across, 105 °C |
| D201, D202 | Schottky diode 1 A, 40 V | Schottky, 1 A, 40 V |
| R207 | Resistor 68 Ω, 2 W | 2 W, 5 % |
| D203 | Diode 1 A | 1N4001 to 1N4007 |
| U203 | Voltage reference 2.495 V, 0.5 %, TO-92 | 0.5 % or better: it sets the over-voltage trip |
| R208 | Resistor 1.5 kΩ, 1 % | 1 %, 0.25 W |
| R210 | Resistor 27 kΩ, 1 % | 1 %, 0.25 W |
| R211 | Resistor 16 kΩ, 1 % | 1 %, 0.25 W |
| R212 | Resistor 240 kΩ, 1 % | 1 %, 0.25 W |
| C206 | Capacitor 1 µF, ceramic | 1 µF, 25 V or more, 5 mm between the legs |
| U202 | Four comparators, DIP-14 | LM339, open-collector outputs |
| R213, R215 | Resistor 1 kΩ, 0.1 % | 0.1 % |
| R214, R216 | Resistor 3.9 kΩ, 0.1 % | 0.1 % |
<!-- end -->

<details><summary>Nets: which pins belong together</summary>

<!-- table: board-102-nets -->
| Net | Joins |
| --- | --- |
| 24V | terminal **24V**, U201 pin 8, C203 pin 1, C205 pin 2 |
| 5V | terminal **5V**, U201 pin 16, C204 pin 1, R208 pin 2, R209 pin 2, U202 pin 3, C207 pin 1 |
| 0V | terminal **0V**, terminal **0V2**, U201 pin 4, U201 pin 5, U201 pin 12, U201 pin 13, U201 pin 10, U201 pin 15, C203 pin 2, C204 pin 2, C205 pin 1, R202 pin 2, R204 pin 2, D201 pin 1, C202 pin 2, D203 pin 1, U203 pin A, R211 pin 2, C206 pin 2, U202 pin 12, C207 pin 2, C210 pin 1, R214 pin 2, C209 pin 1, R216 pin 2, C208 pin 1 |
| HB | terminal **HB**, R201 pin 1 |
| 1A | R201 pin 2, R202 pin 1, U201 pin 2, U201 pin 7 |
| PERMIT | terminal **PERMIT**, R203 pin 1 |
| EN12 | R203 pin 2, R204 pin 1, U201 pin 1, U202 pin 1, U202 pin 2 |
| 1Y | U201 pin 3, R205 pin 1 |
| 2Y | U201 pin 6, R206 pin 1 |
| PUMP_IN | R205 pin 2, R206 pin 2, C201 pin 1 |
| PUMP | C201 pin 2, D201 pin 2, D202 pin 1 |
| RES | D202 pin 2, C202 pin 1, R207 pin 1 |
| K3+ | R207 pin 2, D203 pin 2, terminal **K3+** |
| K2- | U201 pin 11, terminal **K2-**, R212 pin 2 |
| EN34 | U201 pin 9, R209 pin 1, C206 pin 1, U202 pin 13, U202 pin 14 |
| VREF | U203 pin REF, U203 pin K, R208 pin 1, R210 pin 1, U202 pin 5, U202 pin 7 |
| REF40 | R210 pin 2, R211 pin 1, R212 pin 1, U202 pin 10, C210 pin 2 |
| SUP | terminal **VSUP**, R213 pin 1, C209 pin 2, U202 pin 6, U202 pin 11 |
| SUP80 | R213 pin 2, R214 pin 1, U202 pin 8 |
| BUS | terminal **VBUS**, R215 pin 1, C208 pin 2, U202 pin 4, U202 pin 9 |
| BUS80 | R215 pin 2, R216 pin 1 |
<!-- end -->

</details>

**Values that must not change without a new simulation:** C201, C202, R205 to R207 and the coil of K3 make the
watchdog. R213 to R216 and U203 set the trip voltage. U201 must be an L293D: the diodes inside are part of the pump,
and the voltage it loses is counted in.

## Layout for boards wired by hand

Before the decision for printed boards, both circuits were laid out on solderable breadboards. The layout stays here,
because `python -m electrical.boards` proves on it that every pin meets the right net, and the netlist of the
simulations comes from it. Nobody needs to build it.

| | Parts and terminals | Wires on the board |
| --- | --- | --- |
| TR-E-101 | [picture](../docs/guide/images/wiring/board-101-parts.svg) | [picture](../docs/guide/images/wiring/board-101-wires.svg) |
| TR-E-102 | [picture](../docs/guide/images/wiring/board-102-parts.svg) | [picture](../docs/guide/images/wiring/board-102-wires.svg) |
