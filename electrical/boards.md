# The circuit board: controller and supervisor

Two circuits sit between the computer and the power of the robot. The **controller TR-E-101** carries the Teensy, the
small computer that runs the control program, and makes its pins safe. The **supervisor TR-E-102** has no program. It
decides whether the drives may have power.

Both are on one printed circuit board, TR-E-101-102. A board maker makes it and solders its parts. This page says how
it works and why it is built this way. [`pcb/README.md`](pcb/README.md) says how to order and test it.

**Status, 24 December 2026: designed, simulated and checked on the computer. Nothing is approved for purchase, nothing
has been built or measured.** Every number on this page is a maker's value, calculated or simulated.

![Terminals, test points and lamps of the board](../docs/guide/images/boards/map.svg)

The source is [`boards.yaml`](boards.yaml). Schematic, board, parts list, simulation and the tables below are made from
it. `python -m electrical.boards FAN` tells you where a terminal or a net leads.

## One board with two halves

The board is 176 × 104 mm. The supervisor takes the left 50 mm, the controller the right 122 mm. Between them lies a
strip of 4 mm without copper. Each half has its own 0 V plane, its own supply terminals and its own four screws. The
halves meet only in the wires of the box. Heartbeat and permit are such wires too.

| | One board with two halves, chosen | Two boards |
| --- | --- | --- |
| Price of two fitted boards of each kind, or five | about $173, or $247, see [the table](pcb/README.md#price) | $30 to $60 more for either number (estimated): a second setup and stencil for $10, six types of parts loaded twice for $9 to $18, and five more bare boards |
| Orders, files, revisions | one of each | two that can be mixed up |
| Wires in the box | the same | the same |
| Room on the mounting plate | 176 × 104 mm | 176 × 124 mm with the gap for wires between them |
| Short between the two circuits | not possible on the board, the strip has no copper | not possible |
| One circuit breaks | you replace both, about $90 | you replace one |

The last row is the price of this choice.

**Why heartbeat and permit do not cross the strip as tracks:** each half can be tested alone on the table, a test in the
box can still take the heartbeat's wire off, and 24 V that gets onto one half does not reach the other one.

**What a fault on the board does to the emergency stop:** it cannot hold it up. The stop relay takes the plus away from
the coils of both contactors. That plus never comes onto this board. The board only joins the minus of K2's coil with
0 V, and feeds the relay K3. [`stop_model.py`](stop_model.py) tried it: every terminal of both halves on 24 V, 5 V or
0 V, every pair of terminals joined, and every output stuck on at the same time. Both stop switches cut the power each
time (`python -m electrical.pcb.shorts --stop`). What a short does to the other guards stands
[below](#when-something-breaks-on-the-board).

## What the board keeps

| It must | It does |
| --- | --- |
| keep the circuit | yes, with the changes in [this table](#what-changed) |
| have one screw terminal for each wire, with its name beside it | 61 terminals on ten plugs. The name is printed on the board behind each pole |
| take wires of 24 to 20 AWG with a ferrule | the makers name 24 to 12 AWG for the plugs of 5.08 mm, 28 to 16 AWG for those of 3.81 mm with screws at the side, and 22 to 16 AWG for the three without. Put a ferrule on 24 AWG there and tug at it. The wires at 24V, 0V and 0V2 of J201 must be 18 AWG or thicker: up to 20 A flow there when Q201 fires |
| let no plug do harm in a wrong place | each size, pitch and number of poles, exists once. A short plug would also go into a longer socket of its pitch, but the screws at the side keep seven of the ten from it. The three without screws, J102, J103 and J108, carry only the wires of sensors and spare wires. No supply gets into a wrong socket through them |
| hold the Teensy in sockets | two strips of 24, J111 and J112, and a cable tie through two slots |
| have both 0 V terminals on each half | 0V and 0V2. They go to two different blocks. With only one, a broken wire could let current find another way and hold a relay on |
| keep the terminals of the load-cell amplifier | seven, on J103. The resistors that make them stand 24 V slow the signals down. With 0.5 m of wire a bit comes back 0.18 µs after the clock has asked for it. At the 2 MHz of the firmware it has 0.25 µs (simulated). So keep these wires under 0.5 m |
| keep 48 V away | the 100 kΩ of the voltage inputs stay at the other end of their wires, at the 48 V terminals. Only the CAN lines sit beside 48 V, in the plugs of the drives |
| have holes for M3 | eight, four in each half. Copper begins 3.3 mm from their centers: use nylon standoffs 10 mm high, and no washers |
| stand 5 V on HB | it stands 24 V |

## What the board can do in addition

| What | How |
| --- | --- |
| Three CAN lines | can0 on pins 22 and 23, can1 on 1 and 0, can2 on 31 and 30. The chips TCAN1042HV stand 70 V on the bus pins. No part on the lines conducts at 55 V: the usual protection diodes start at 24 V and would burn. S101 switches on 120 Ω for each line that ends at this board: the digit beside a switch is the number of its line |
| Two sockets for I2C sensors | IMU on pins 18 and 19, TOUCH on 17 and 16, 3.3 V. The plug is the one of Qwiic and STEMMA QT: four poles, cannot go in the wrong way round, most sensor boards have it, and cables cost about a dollar. Its spring is weak, so a cable tie through the two slots behind the sockets holds the cables |
| A stop takes the power of neck, jaw and tail | terminal SERVO_EN, see [servo power](#servo-power) |
| Two lights | pins 29 and 35 at 5 V behind 330 Ω, with their own 5 V from the terminal LIGHT_5V and a fuse each that resets itself |
| Free pins | every free pin of the Teensy on J125, with 3.3 V, 5 V and 0 V |
| Spare wires | neck, tail and back have three each. They end at J126. A plug-in wire joins them with any pin of J125 |
| Lamps | 24 V, 5 V, both 3.3 V, heartbeat, permit, K3 and K2 |
| Protection of the box | when 48 V touch the 24 V side, Q201 shorts it, so that every coil drops |

**Reserved for expression,** as
[`docs/expression.md`](../docs/expression.md#for-the-circuit-boards-and-the-wiring) asks: TOUCH, both lights, SERVO_EN,
the spare wires, and pins 20, 21, 28, 33, 34 and 36 to 41. No current of a servo passes this board.

## The controller TR-E-101

![Circuit of the controller](../docs/guide/images/boards/circuit-controller.svg)

<!-- made: terminals-101 -->

| Pole | Terminal | Carries | Teensy pin |
| --- | --- | --- | --- |
| J101.1 | **5V** | in: 5 V, up to 1 A, for the whole controller half |  |
| J101.2 | **0V** | 0 V, first wire |  |
| J101.3 | **STOP** | in: 24 V while nobody asks for a stop, 13 mA | 2 |
| J101.4 | **0V2** | 0 V, second wire, from the other side of the box |  |
| J101.5 | **FB** | in: 24 V while both contactors are closed, 12 mA | 3 |
| J102.1 | **3V3_CUR** | out: 3.3 V, 20 mA, feeds the current sensor |  |
| J102.2 | **0V_CUR** | 0 V of the current sensor |  |
| J102.3 | **IBUS** | in: 0 to 3.3 V from the current sensor, 1.65 V at 0 A | 15 |
| J102.4 | **0V_VBUS** | 0 V between two measured signals. Stays empty |  |
| J102.5 | **VBUS** | in: bus voltage behind 100 kΩ that sit at the bus, 2.3 V at 48 V | 14 |
| J103.1 | **3V3_ADC** | out: 3.3 V, 20 mA, feeds amplifier and load cell |  |
| J103.2 | **0V_ADC** | 0 V of amplifier and load cell |  |
| J103.3 | **CS** | out: 3.3 V, to the load-cell amplifier | 10 |
| J103.4 | **MOSI** | out: 3.3 V, to the load-cell amplifier | 11 |
| J103.5 | **MISO** | in: 3.3 V, from the load-cell amplifier | 12 |
| J103.6 | **SCK** | out: 3.3 V, to the load-cell amplifier | 13 |
| J103.7 | **DRDY** | in: 3.3 V, from the load-cell amplifier | 9 |
| J104.1 | **CAN2_0V** | 0 V and screen of CAN cable 2 |  |
| J104.2 | **CAN2_L** | CAN line 2, low | 30, 31 |
| J104.3 | **CAN2_H** | CAN line 2, high | 30, 31 |
| J104.4 | **CAN1_0V** | 0 V and screen of CAN cable 1 |  |
| J104.5 | **CAN1_L** | CAN line 1, low | 0, 1 |
| J104.6 | **CAN1_H** | CAN line 1, high | 0, 1 |
| J104.7 | **CAN0_0V** | 0 V and screen of CAN cable 0 |  |
| J104.8 | **CAN0_L** | CAN line 0, low | 22, 23 |
| J104.9 | **CAN0_H** | CAN line 0, high | 22, 23 |
| J105.1 | **HB** | out: 3.3 V, changes in every pass of the control loop | 4 |
| J105.2 | **0V_HB** | 0 V between heartbeat and permit. Stays empty |  |
| J105.3 | **PERMIT** | out: 3.3 V means power allowed | 5 |
| J106.1 | **LAMP_R** | out: joins the red lamp's minus with 0 V, 24 V, 20 mA | 7 |
| J106.2 | **LAMP_G** | out: joins the green lamp's minus with 0 V, 24 V, 20 mA | 8 |
| J106.3 | **FAN** | out: fan speed, 25 kHz, joins the fan's input with 0 V. The fan itself pulls it up to 5 V | 6 |
| J106.4 | **0V_T** | 0 V for the thermistors |  |
| J106.5 | **T1** | in: thermistor 1 against 0 V | 24 |
| J106.6 | **T2** | in: thermistor 2 against 0 V | 25 |
| J106.7 | **T3** | in: thermistor 3 against 0 V | 26 |
| J106.8 | **T4** | in: thermistor 4 against 0 V | 27 |
| J107.1 | **SERVO_EN** | out: about 4 V at the servo converter while it may run | 32 |
| J107.2 | **0V_EN** | 0 V for SERVO_EN only, to the 0 V of the converter. The return of the servos never comes here |  |
| J107.3 | **LIGHT_5V** | in: 5 V, up to 1 A, for the lights only |  |
| J107.4 | **0V_LIGHT** | 0 V of the lights |  |
| J108.1 | **NECK_1** | spare wire of the neck, ends at pin 1 of J126 |  |
| J108.2 | **NECK_2** | spare wire of the neck, ends at pin 2 of J126 |  |
| J108.3 | **NECK_3** | spare wire of the neck, ends at pin 3 of J126 |  |
| J108.4 | **TAIL_1** | spare wire of the tail, ends at pin 4 of J126 |  |
| J108.5 | **TAIL_2** | spare wire of the tail, ends at pin 5 of J126 |  |
| J108.6 | **TAIL_3** | spare wire of the tail, ends at pin 6 of J126 |  |
| J108.7 | **BACK_1** | spare wire of the back, ends at pin 7 of J126 |  |
| J108.8 | **BACK_2** | spare wire of the back, ends at pin 8 of J126 |  |
| J108.9 | **BACK_3** | spare wire of the back, ends at pin 9 of J126 |  |
| J108.10 | **0V_SPARE** | 0 V for the spare wires |  |

<!-- made end -->

<!-- made: blocks-101 -->

| Group | Parts | How it works |
| --- | --- | --- |
| Teensy 4.1 in two socket strips | C143, C144, U101 | The program runs here. VIN gets 5 V behind D132, so that a USB cable cannot feed the box. The module makes its own 3.3 V (net 3V3T). Only pull-ups, chip logic and one lamp take from it. The names of its pins are the numbers printed on the module. |
| 5 V input with guard | C130, C131, C132, C133, C134, D130, D132, Q101, Q102, Q103, R130, R131, R132, R133, R134, R139, U104 | Q101 blocks a reversed supply. U104 opens Q102 and Q101 above 5.76 V, so 24 V on this terminal does no harm. D130 catches the peak of either sign when a long wire touches 24 V, and R139 with C130 calms the ringing. C131 lets the voltage rise slowly. |
| 3.3 V for IMU, touch and header | C135, C136, C137, C138, F101, F102, U105 | A regulator of its own: a short circuit in the neck or at the header does not stop the Teensy. F101 and F102 reset themselves when the short is gone. The regulator needs the tantalum capacitor C136 to stay stable. |
| 3.3 V for current sensor and load-cell amplifier | C139, C140, U106 | U106 copies the Teensy's own 3.3 V, so sensors and converter share one reference. It gives 50 mA and is made for wires that leave the board: it stands a short circuit, and 24 V on its output. |
| Clamp rail | C142, R136, R137, R138, U107 | U107 holds VCL at 2.8 V and swallows what the diode pairs lead away when 24 V touches a signal terminal. So the Teensy's pins stay below 3.7 V. A signal of 3.3 V loses less than 0.1 mA to it. |
| Stop request and contactor feedback | D102, D103, R101, R102, R103, R104, R107, R108, U102, U103 | 24 V on STOP: nobody asks for a stop. 24 V on FB: both contactors are closed. Light carries both to the 3.3 V side. A lit lamp pulls the pin low, a broken wire reads "stop" and "open". |
| Bus voltage and bus current | C101, C102, D141, D142, R105, R106, R109 | R105 and the 100 kΩ that sit at the 48 V terminals divide the bus voltage by 20.6. No 48 V comes onto the board. |
| Thermistors | C111, C112, C113, C114, D143, D144, D145, D146, R111, R112, R113, R114, R121, R122, R123, R124, R125, R126, R127, R128 | Each thermistor (10 kΩ at 25 °C) sits between its terminal and 0 V. Its diode pair leads to the Teensy's 3.3 V, not to VCL, so that an open wire still reads 3.3 V. |
| Heartbeat, permit and load-cell amplifier | D147, D148, D149, D150, D151, D152, D153, R141, R142, R143, R144, R145, R146, R147, R151, R152, R153, R154, R155, R156, R157, R160 | Seven signals of 3.3 V. With 24 V on a terminal, the 1 kΩ takes 0.4 W and the diode pair leads 20 mA into the clamp rail. |
| Lamps in the lid and fan speed | Q111, Q112, Q113, Q114, Q115, R163, R164, R165, R166, R167 | Q111 and Q112 limit their own current and switch off when they get too hot: 24 V straight on the terminal does them no harm. The fan pulls its speed input up itself. FAN joins it with 0 V, 25 kHz, at most 7 mA. Pin 6 high or open means fast. |
| Lights, and the gates of the lamps | C145, C161, F121, F122, J123, J124, Q121, R161, R162, R191, R192, R193, R194, R195, U108 | U108 lifts 3.3 V to 5 V. The two light signals only come out while LIGHT_5V is there (Q121), so they cannot feed a strip without supply. F121 and F122 protect the wires of each light. |
| Servo power | D171, Q131, R174, R175, R176, R177 | SERVO_EN tells the 12 V converter of neck, jaw and tail to run. Its only source is STOP, so a stop takes it away. Q131 holds it at 0 V until a program pulls pin 32 (servo_hold) low. 4.7 kΩ at the converter complete the divider: that one resistor is changed if the converter wants another voltage. |
| Three CAN lines | C151, C152, C153, C154, C155, C156, C157, F111, F112, F113, F114, R171, R172, R173, S101, U111, U112, U113 | In a drive's plug CAN sits beside 48 V. The bus pins of U111 to U113 stand 70 V, and nothing else on the lines conducts. S101 switches on 120 Ω for a line that ends at this board. F114 lets the 0 V of the cables pass, but not 48 V. |
| I2C sockets | J121, J122, R181, R182, R183, R184, R185, R186, R187, R188 | IMU (pins 18 and 19) and TOUCH (pins 17 and 16). The plug is the small four-pole one of Qwiic and STEMMA QT: most sensor boards take it, and it cannot go in the wrong way round. MP: the two feet that hold the socket. |
| Free pins and spare wires | J125, J126, R320, R321, R328, R333, R334, R336, R337, R338, R339, R340, R341 | J125 carries every free pin of the Teensy, J126 the spare wires of neck, tail and back, both with 3.3 V, 5 V and 0 V. A short plug-in wire joins any two pins. Nothing is joined when the board arrives. R320 to R341: the last two digits are the pin. The free pins are made for 3.3 V. 5 V drive 1 mA into a pin, 24 V break it. |
| Lamps on the board | C171, D133, D134, D135, D136, D137, R168, R169, R170, R178 | HEARTBEAT lights only while pin 4 changes: a pin that stands still passes nothing through C171. |

<!-- made end -->

**While the Teensy starts, restarts or gets a new program,** its pins let go. Then resistors on the board decide: neck,
jaw and tail have no power (R177), the light signals stay low (R161, R162), both lamps are off (R163, R164), the fan
runs at full speed (R165), and the load-cell amplifier does not listen (R160). Without heartbeat and permit the
supervisor lets go of the drives.

A thermistor input without a wire reads 3.3 V (R111 to R114), and the program then knows that nothing is there.

### Pins and spare wires

<!-- made: headers -->

| Pin | J125, free pins | J126, spare wires |
| --- | --- | --- |
| 1 | 5V_EXT | NECK_1 |
| 2 | 0V | NECK_2 |
| 3 | pin 20 | NECK_3 |
| 4 | pin 21 | TAIL_1 |
| 5 | pin 28 | TAIL_2 |
| 6 | pin 33 | TAIL_3 |
| 7 | pin 34 | BACK_1 |
| 8 | pin 36 | BACK_2 |
| 9 | pin 37 | BACK_3 |
| 10 | pin 38 | 0V |
| 11 | pin 39 | 0V |
| 12 | pin 40 | 0V |
| 13 | pin 41 | 3V3_EXT |
| 14 | 0V | 3V3_EXT |
| 15 | 3V3_EXT | 0V |
| 16 | 3V3_EXT | 5V_EXT |

<!-- made end -->

3V3_EXT and 5V_EXT come through F101 and F102. Together with the socket TOUCH they give 0.5 A before a fuse opens.
Plan with 0.1 A for each, as `docs/expression.md` does.

### Servo power

The 12 V converter of neck, jaw and tail (Pololu D42V110F12) runs while its input EN is high. This is how EN gets its
voltage:

1. The only source is the terminal STOP. It carries 24 V while nobody asks for a stop. A stop takes it away, whatever
   the program does.
2. D171, R174 (12 kΩ) and R175 (10 kΩ) lead it to SERVO_EN. 4.7 kΩ at the converter, between EN and 0 V, complete the
   divider: 3.9 to 4.3 V when the 24 V are up to 5 % off.
3. Q131 holds the middle of the divider at 0 V until the program pulls pin 32 (`servo_hold`) low.
4. The second wire goes from `0V_EN` to the 0 V of the converter. It belongs to this signal only. The current of the
   servos comes back on a way of its own, `0V_SERVO` [at the ports](../docs/expression.md#the-three-ports). Never join
   that one with this board.

**Not verified: from which voltage on the converter runs.** Its maker publishes no number. Measure it before the
converter goes into the robot. If it wants another voltage, change **only the 4.7 kΩ at the converter:** more ohms give
more volts, 10 kΩ about 7 V, 2.2 kΩ about 2 V. Nothing on the board changes.

## The supervisor TR-E-102

![Circuit of the supervisor](../docs/guide/images/boards/circuit-supervisor.svg)

[`stop_circuit.md`](stop_circuit.md#the-supervisor-board) explains what it is for.

<!-- made: terminals-102 -->

| Pole | Terminal | Carries |
| --- | --- | --- |
| J201.1 | **5V** | in: 5 V, 0.1 A, for driver and comparators |
| J201.2 | **0V2** | 0 V, second wire, from the other side of the box |
| J201.3 | **K3+** | out: about 12 V, 0.1 A, for the coil of K3 through the thermal switch |
| J201.4 | **0V** | 0 V, first wire, 0.4 A |
| J201.5 | **24V** | in: 24 V, 0.2 A, for the pump. Carries the short circuit when Q201 fires |
| J201.6 | **K2-** | out: joins the minus of K2's coil with 0 V, 24 V, 0.23 A |
| J202.1 | **VSUP** | in: supply voltage before the contactors, behind 100 kΩ, 2.2 V at 48 V |
| J202.2 | **PERMIT** | in: permit, 3.3 V |
| J202.3 | **VBUS** | in: bus voltage behind 100 kΩ, 2.2 V at 48 V |
| J202.4 | **HB** | in: heartbeat, 3.3 V, stands 5 V for ever |

<!-- made end -->

<!-- made: blocks-102 -->

| Group | Parts | How it works |
| --- | --- | --- |
| 24 V input | C203, C211, C213, D206, D207, F201, Q201, Q206, R221, R222, R231, R232, R233, R234, U204 | Q201 shorts the 24 V of the whole box when they pass 27.5 V, for example because 48 V touch them. Every coil then drops. The stop relay is made for 28.8 V at most. Switch off at once: Q201 gets hot. F201 resets itself. D206 blocks a reversed supply. |
| 5 V input | C212, D208, Q203, R223, R235 | Q203 blocks a reversed supply. Everything behind it stands 24 V. R235 calms the voltage when a long wire touches 24 V: without it, V5 would jump to 50 V. |
| Watchdog | C201, C202, C204, C205, D201, D202, D203, D209, D210, R201, R202, R203, R204, R205, R206, R207, R217, U201 | Every change of the heartbeat pushes a little charge through C201 into C202, and that charge holds K3. A heartbeat that stands still, high or low, passes nothing. K3 then lets go within 0.2 s. The permit switches the pump on. R207 and R217 share the heat. |
| Limits | C207, C208, C209, C210, R208, R210, R211, R212, R213, R214, R215, R216, U202, U203 | U203 gives 2.495 V. Two comparators take the permit away when supply or bus pass the trip voltage. Two more let K2 close only when the bus has 80 % of the supply and the supply is high enough. |
| Release of K2 | C206, D204, D211, Q202, R209 | Q202 joins the minus of K2's coil with 0 V while EN34 is high. It limits its own current and switches off when it gets too hot. D204 takes the energy of the coil. |
| Lamps on the board | D221, D222, D223, D224, D225, Q204, Q205, R224, R225, R226, R227, R228, R229, R230 | K3 lights while the pump runs, K2 while the supervisor lets K2 close. |

<!-- made end -->

## Test points

Each is a hole for the tip of a meter, with its name beside it. The ones called 0V are for the black tip.

<!-- made: test-points -->

| Test point | Net | Test point | Net |
| --- | --- | --- | --- |
| TP101 | 5V_IO | TP115 | SERVO_N |
| TP102 | VIN | TP116 | 0V |
| TP103 | 3V3T | TP117 | 0V |
| TP104 | 3V3X | TP201 | VREF |
| TP105 | 3V3S | TP202 | REF40 |
| TP106 | VCL | TP203 | BUS80 |
| TP107 | P2 | TP204 | SUP80 |
| TP108 | P3 | TP205 | EN34 |
| TP109 | P14 | TP206 | RES |
| TP110 | P15 | TP207 | EN12 |
| TP111 | P24 | TP208 | V24 |
| TP112 | P25 | TP209 | V5 |
| TP113 | P26 | TP210 | 0V |
| TP114 | P27 | TP211 | 0V |

<!-- made end -->

[Which voltage is right](pcb/README.md#step-3-the-supervisor-on-its-own) stands with the tests.

## What changed

The first circuit was drawn for parts with legs, soldered by hand. These are the changes, each with its reason.

**Supervisor:**

| Before | Now | Why |
| --- | --- | --- |
| U201 L293D with legs | L293DD | the same chip in a case for the machine |
| the second half of U201 switched K2 | Q202, NCV8402A | it limits its own current and switches off when it gets hot, so a shorted coil or 24 V on the terminal do not break it. A fault in the pump's driver no longer reaches K2 |
| R207 68 Ω, 2 W | R207 and R217, 120 Ω, 2 W each, side by side | F201 and D206 take half a volt from the pump. Less resistance gives it back, and two parts share 1 W of heat |
| 24 V straight to the driver | F201, D206, D207 | reversed supply, and a short inside the pump |
| nothing against 48 V | U204, Q206, Q201 | above 27.5 V the thyristor Q201 shorts the 24 V side. The stop relay is made for 28.8 V at most |
| 5 V straight to the chips | R235, Q203, D208 | 5 V or 24 V the wrong way round, and 24 V instead of 5 V |
| R202 10 kΩ, R203 2.2 kΩ, R204 22 kΩ | R202 22 kΩ, R203 1 kΩ, R204 10 kΩ, and D209, D210 | the outputs of the controller now have 1.3 kΩ of their own. The Zener diodes hold 24 V on HB or PERMIT away from the chips |
| R208 1.5 kΩ | 2 kΩ, larger case | stands 24 V on the 5 V terminal |
| no lamps, two measuring places on legs of chips | five lamps, eleven test points | faults can be found with a meter |

**Controller:**

| Before | Now | Why |
| --- | --- | --- |
| a CAN module beside the board, on CAN_TX, CAN_RX, 3V3_CAN, 0V_CAN | three TCAN1042HV on the board. These four terminals are gone. Each line has three new ones | the robot needs three lines. One module and five wires less in the box |
| ULN2803 for lamps and fan | Q111 and Q112 (NCV8402A), Q113 to Q115 | 24 V straight on a lamp's terminal does no harm |
| R101 and R102, 1.8 kΩ | two of 1 kΩ in series for each | the heat goes into two small parts |
| sensors on the Teensy's own 3.3 V | U106, a voltage follower for cars | a short or 24 V on that wire no longer reaches the Teensy. It copies the Teensy's 3.3 V, so the readings still fit |
| 5 V straight to the Teensy | Q101, Q102, U104, D130, D132 | wrong voltage, reversed voltage, and a USB cable that would feed the whole box |
| signals straight from pin to terminal | 1 kΩ, a pair of diodes to the clamp rail, 330 Ω | 24 V on such a terminal for a minute |
| Schottky diodes at the measuring inputs | pairs of silicon diodes, 4.7 kΩ or 10 kΩ in front | silicon leaks far less when it is hot, so the readings stay right |

The watchdog was simulated again with these parts and with the loss in F201 and D206, over all tolerances, with the
decks in [`spice/`](spice/): K3's coil gets 10.7 V in the worst case and needs 9.6 V. It lets go 0.18 s after the
heartbeat has ended, at the latest. The trip voltage did not change.

## Layout

| Layer | Holds |
| --- | --- |
| F.Cu, on top | all parts, short tracks, 0 V in every free place |
| In1.Cu | 0 V in one piece for each half, no track at all |
| In2.Cu | 5 V under the controller, 24 V and 5 V under the supervisor, 0 V elsewhere |
| B.Cu, below | tracks, 0 V in every free place |

**Why four layers:** with two, the 0 V plane would be cut by a few hundred tracks, and the way back of a fast signal
would go around the cuts. The two layers more cost about $5 to $8 for each board (estimated).

**Distances:**

- At least 0.5 mm between the 24 V nets of the supervisor and anything else, 1 mm around K2- and the CAN lines, because
  they can carry more than 30 V.
- At the pins of the parts on these nets it is 0.6 mm, because the pins themselves are no farther apart. The common
  design table IPC-2221 asks for 0.5 mm between bare pins at 51 to 100 V
  ([excerpt](https://philipmcgaw.com/creepage-and-clearance/), second-hand).
- 0 V fills the space between the tracks. So most shorts end on 0 V, and that is the safe side for every guard.
- 0.8 mm around the heartbeat and around the switch of the servos, 0.4 mm around the permit. 1 mm between heartbeat or
  permit and the signals that go on when the program hangs, such as the fan's.

**Heat:** the four resistors that get warm stand apart from each other and from the electrolytic capacitors, on copper
that spreads their heat. Q201 sits between the two terminals that carry its current.

**Shaking:** the robot walks. The heavy parts are the Teensy, held by a cable tie, the plugs, held by their pins and by
screws at the side, and the cans C201 to C203. They get a drop of silicone at the foot.

**Height:** the Teensy on its sockets is the highest part, about 17 mm above the board (estimated). C201 is 15 mm high.
The box is 200 mm deep. In the robot leave 30 mm above the board, so that a hand can reach the plugs.

**Edges:** supply, stop circuit, load-cell amplifier and current sensor leave at the upper edge, CAN and servo power at
the right one, thermistors, lamps, fan and spare wires at the lower one. Keep 25 mm free beside these three edges, for
the plugs and the bend of the wires (estimated). The USB socket of the Teensy looks over the upper edge: keep 20 mm free
there for its plug.

**In the trunk of the robot the board has no place yet.** The body is [a placeholder](../cad/body/README.md) so far. Its
list of parts keeps 90 × 60 mm and 50 × 60 mm for these circuits, from the time before this board was drawn. Whoever
designs the trunk makes room for 176 × 104 mm and the wires around it. If that is not possible, the two halves can
become two boards, because nothing crosses the strip between them.

<!-- made: tracks -->

| Way | Current | Warmer than the board | Allowed |
| --- | ---: | ---: | ---: |
| 24 V, Q201 has fired | 20 A | 35 K | 120 K |
| 0 V, Q201 has fired | 20 A | 10 K | 120 K |
| green lamp | 0.5 A | 1 K | 20 K |
| red lamp | 0.5 A | 1 K | 20 K |
| 5 V from the terminal | 1.5 A | 1 K | 20 K |
| 5 V for the lights | 1 A | 0 K | 20 K |
| 5 V behind the guard | 1.5 A | 0 K | 20 K |
| 5 V between Q101 and Q102 | 1.5 A | 0 K | 20 K |

<!-- made end -->

A way counts as warm enough to matter when it gets 20 K warmer than the board. The two ways through Q201 may get hotter:
they carry a short circuit for the seconds until you switch off.

## Loads

<!-- made: loads -->

| Half | Part | At work | Limit of its maker | Share |
| --- | --- | --- | --- | ---: |
| TR-E-101 | U101 | 4.88 V | 5.5 | 89% |
| TR-E-101 | U113 | 5.15 V | 7 | 74% |
| TR-E-101 | U112 | 5.15 V | 7 | 74% |
| TR-E-101 | U111 | 5.15 V | 7 | 74% |
| TR-E-101 | U108 | 5.15 V | 7 | 74% |
| TR-E-101 | R108 | 0.141 W | 0.25 | 56% |
| TR-E-102 | D207 | 25 V backward | 26 | 96% |
| TR-E-102 | U201 | 25 V | 36 | 69% |
| TR-E-102 | Q206 | 25.2 V | 40 | 63% |
| TR-E-102 | U204 | 22.9 V | 37 | 62% |
| TR-E-102 | C203 | 25 V | 63 | 40% |
| TR-E-102 | C201 | 23.7 V | 63 | 38% |

<!-- made end -->

These are the parts that come closest to the limit of their maker while everything works, with 5 V and 24 V 5 % too
high. The check allows 80 %. There are two exceptions: a suppressor diode may be used up to its last volt, that is what
its number means, and the Teensy is made for 3.6 to 5.5 V at VIN. All other parts stand in
[`pcb/results.yaml`](pcb/results.yaml).

## When something breaks on the board

`python -m electrical.pcb.shorts` joins every pair of nets that lie within 1 mm of each other on any layer, joins 0 V
with every net, joins the pins of each part, and opens every pin. It does one of these at a time, and simulates what
the guards still do. For the controller it takes the nets that carry a guard. The other ones can only stop the program
or a supply, and then the heartbeat ends.

<!-- made: faults -->

| Half | Faults tried | Power goes off | Teensy breaks, power goes off | Nothing is lost | A guard is lost |
| --- | ---: | ---: | ---: | ---: | ---: |
| supervisor | 250 | 94 | 0 | 130 | 26 |
| controller | 125 | 52 | 10 | 54 | 9 |

<!-- made end -->

These take a guard away and leave the power on:

<!-- made: lost -->

| Half | Guard that is lost | By any one of these |
| --- | --- | --- |
| controller | permit | 3V3T touches P5; 3V3X touches P5; PERMIT touches VCL; PERMIT_C touches VCL |
| controller | stop request | 0V touches P2; P2 touches P9 |
| controller | feedback | 0V touches P3 |
| controller | servo power | D135_A touches SERVO_N |
| controller | stop request, feedback | P2 touches P3 |
| supervisor | precharge | 0V touches K2-; 24V touches EN34; BUS touches VREF; BUS80 touches SUP; EN34 touches K2-; EN34 touches RES; EN34 touches V5; U202.8 open; U202.9 open; U202.14 open |
| supervisor | over-voltage | BUS touches BUS80; BUS touches REF40; BUS80 touches SUP80; V5 touches VREF; U203.K open; U203.REF open; U203.A open; U202.2 open; U202.4 open; U202.5 open |
| supervisor | over-voltage, precharge | BUS touches SUP; U202.3 open |
| supervisor | permit, over-voltage | EN12 touches V5; U201.EN12 open |
| supervisor | heartbeat high | PUMP touches PUMP_IN |
| supervisor | heartbeat low, heartbeat high, permit, over-voltage | RES touches V24 |

<!-- made end -->

**None of them touches the emergency stop.** Both stop switches still cut the power. This is what remains, and how you
notice:

| Guard | When it is lost | You notice |
| --- | --- | --- |
| K3 lets go when the heartbeat stands still | the drives still stop by themselves 0.05 s after the last command, and both stop switches cut the power | monthly test with 5 V on HB: K3 must stay off. A steady heartbeat also shows in the lamp HEARTBEAT |
| K3 lets go when the permit goes | the program ends its heartbeat when the contactors are still closed 0.3 s after it has withdrawn the permit | test before each session: START before the profile is chosen must do nothing |
| All guards of K3 at once. Of all faults tried, only RES touching V24 does this | K3 is on for good. Drives and stop switches work as above | the same test before each session |
| K3 lets go when the voltage is too high | the program watches the same limit, and the clamp and the supply's own limit hold the voltage | half-yearly test: turn the supply up without drives |
| K2 waits until the bus is charged | K2 closes at once onto the empty bus. The peak of current can weld its contacts, and then the stop relay refuses the next start | next start: one click instead of two |
| The program sees the stop switch | the stop relay opens the contactors all the same, once its delay is over. The leg is not sat down before | next stop: the program reports the fault `CONTACTOR_OPEN` instead of a stop |
| The program sees the contactors | nothing changes in a stop | after the next stop or the next start of the Teensy the program reports the fault `CONTACTOR_STUCK`, and gives no permit any more |
| A stop takes the servo power | the program can still take it away with pin 32 | a test before each session, once neck, jaw and tail exist: press stop, the neck must get limp |

## Values that must not change without a new simulation

C201, C202, R205 to R207, R217, F201, D206 and the coil of K3 make the watchdog. R213 to R216 and U203 set the trip
voltage. U201 must be an L293DD: the diodes inside are part of the pump, and the voltage it loses is counted in. After
a change run `python -m electrical.simulate`.

## What nobody has verified

- **The board itself.** It has not been built.
- The voltage from which the servo converter runs, see [servo power](#servo-power).
- Whether a Teensy 4.1 works behind the USB isolator of the box. The isolator is not on this board.
  [Try it first](pcb/README.md#before-you-order).
- The rotation of the parts in the placement file against JLCPCB's own library.
  [The preview shows it](pcb/README.md#check-the-preview).
- The price of the bare boards, see [the table](pcb/README.md#price).
- Which capacitor U106 accepts at its output. Texas Instruments allows 1 to 50 µF with 0.001 to 20 Ω at its own version
  ([TPS7B4250](https://ti.com/lit/pdf/slvsca0)). For Infineon's part a limit of 3 Ω was found only in a forum. C140, a
  ceramic capacitor of 10 µF, fits both.
- Some makers' data sheets could not be opened. [`pcb/pins.yaml`](pcb/pins.yaml) and
  [`pcb/parts.yaml`](pcb/parts.yaml) name the source of every pin and limit, and say where it is a second-hand one.
