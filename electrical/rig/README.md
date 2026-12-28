# Electrics of the motor rig

**Status, December 2026: designed, calculated and simulated. The owner has approved the order list (D83). Nothing is
bought or built yet.**

A steel box gives one motor 48 V and talks to it. A red button cuts this power without any program. Everything in the
box is a bought module or part with terminals or plugs, and nothing has to be soldered.

**To build it,** follow [chapter 5](../../docs/guide/05-wire-the-rig.md). This page says why it is built that way,
what happens when something fails, what it costs, and what moves into the box of the leg. The mechanical half of the
rig is in [`cad/rig/`](../../cad/rig/README.md).

![What is joined with what](../../docs/guide/images/rig-wiring/blocks.svg)

- [How the power is cut](#how-the-power-is-cut)
- [One contactor, and what that means](#one-contactor-and-what-that-means)
- [48 V, and never above 55 V](#48-v-and-never-above-55-v)
- [The Teensy and what is joined with it](#the-teensy-and-what-is-joined-with-it)
- [What the leg has and the rig does not](#what-the-leg-has-and-the-rig-does-not)
- [Every single failure](#every-single-failure)
- [Wrong wires, wrong orders](#wrong-wires-wrong-orders)
- [Parts and prices](#parts-and-prices)
- [Room for a servo of the head or the tail](#room-for-a-servo-of-the-head-or-the-tail)
- [What moves into the box of the leg](#what-moves-into-the-box-of-the-leg)
- [What nobody has checked yet](#what-nobody-has-checked-yet)
- [Change something](#change-something)

## How the power is cut

![Circuit of the stop](../../docs/guide/images/rig-wiring/circuit-stop.svg)

The contactor K1 is closed only while current flows through its coil. This current passes six places, one after the
other. Each of them alone opens K1:

| Place | Opens when | Program or chip in the way? |
| --- | --- | --- |
| S0: 11-12 | somebody presses the red button. The button forces this contact open, even if it sticks | no |
| TH1 | the brake resistor is hotter than 85 °C | no |
| Relay 3, contact A | the Teensy does not give its permit | yes, this is the Teensy's own vote |
| K1: 13-14, with START beside it | K1 has opened once. From then on only START closes the line | no |
| Relay 1, contact B | somebody presses the red button: its second contact 21-22 switches relay 1 off | no program, only the relay module |
| Relay 3, contact B | the Teensy does not give its permit | yes |

- **Both ends of the coil are switched.** The first four places are on its plus side, the last two on its minus side.
  So a wire that touches 24 V or the frame cannot keep K1 closed.
- **Nothing starts by itself.** After a stop, a power cut or a restart of the Teensy the contact 13-14 is open.
- **The Teensy learns of the stop** through relay 1 as well: contact A joins pin 2 with 0 V while the button is
  released. A broken wire reads as a stop.
- **The Teensy sees whether K1 is really open.** Contact 21-22 of K1 is a mirror contact: it cannot close while one of
  the three main contacts is welded (maker). Relay 2 passes this on to pin 3. A wire that breaks before relay 2 reads as
  "closed". One that breaks behind it reads as "open", and then the board refuses to let a motor work.
- **A silent computer gets no permit.** Every program for the rig says something to the board twice a second. If the
  computer freezes or the program is killed, the board takes the permit back: after 2 s while no motor works, after
  about 1 s while one works. The 2 s are what `watch.py` asks for. A program that asks for nothing gets 10 s. When the
  computer is back, so is the permit, but K1 waits for START. A program that asks you something begins by
  taking back the permit that a killed one has left. So START does nothing before the program tells you to press it.
- **Only START brings the power back.** After a fault or a silence the board gives its permit again only when it has
  seen K1 open. So no program can go on because a relay was too slow to notice a short break.
- **A motor that falls silent loses its 48 V.** It is the only one at work here, and nobody else could brake it. The
  board takes its permit back as soon as the motor has not answered for 0.02 s.
- **R18, 4.7 kΩ, stands before these two watching contacts.** If one of their wires touches the coil's line, it brings
  about 5 mA. The coil needs 224 mA.
- **These two contacts carry little current:** 1.1 to 1.5 mA (calculated). For contact 21-22 of K1 the maker names 5 mA
  at 17 V as the least. So a film on it can one day keep it from conducting. That reads as "closed" or as a stop, never
  as "open": the rig then does not start. Chapter 5, part F3, says how to rub the film off.
- **R11, 1 kΩ, keeps relay 3 off** while the Teensy is not there or restarts.
- **K1's coil needs no extra part.** It has its own suppressor (maker). A contactor without one needs a P6KE30CA diode
  across A1 and A2, or the coil's voltage spike wears out the small relay contacts.

**This is not a certified safety function.** The button and the contactor are made for this job, the relay module is
not, and nobody has worked out a performance level.

## One contactor, and what that means

The rig has a single contactor. If its contacts weld together, the red button no longer cuts the 48 V. Four things
stand against that:

1. **It is unlikely.** K1 may switch 20 A at 48 to 75 V DC (maker's catalog, resistive load) with its three contacts
   in series. The supply gives 10 A at most. START comes before OUTPUT, so K1 closes without current.
2. **The motor still stops.** The red button also tells the Teensy, which takes the torque away. If the Teensy hangs,
   the motor hears nothing and lets go after 0.05 s. The second half is a promise of the maker until chapter 9 has
   tested it.
3. **You see it.** The voltmeter in the door stays lit. The mirror contact reports it as well: 2 s after the stop the
   board shows the fault `CONTACTOR_STUCK` and lets no motor work any more. After a restart it gives no permit before it
   has seen K1 open, so contacts that welded in the last session show at once. The test of the day does not get past its
   first step.
4. **Your hand.** OUTPUT and the switch of the strip cut the power in front of K1.

So the operator must always look at the voltmeter after a stop, and must never go on with a rig whose voltmeter stays
lit. [Chapter 5](../../docs/guide/05-wire-the-rig.md#if-the-power-does-not-go) says what to do then.

**Why this is enough here:** one motor, screwed to a frame, behind a clear sheet, with one adult in front who starts
each run and has the button in reach. If the power stays on for a while, nobody gets hurt as long as no hand is inside.

**Why it is not enough for the leg:** a leg can fall on somebody or trap a hand, and then the power must go, every
time. Three motors work at once. People have to reach in between runs. A welded contactor must not wait for somebody
to notice. The box of the leg therefore gets a second contactor, a safety relay that tests both before every start, a
second red button, and a board that cuts the power when the Teensy hangs.

**What still has 48 V after a stop:** the supply's terminals, its lead, fuse F1, terminal 1 of K1 and the diode D1. The
24 V side stays on too. All of it is below 60 V DC, which counts as safe to touch in a dry room, and all but the
supply's own terminals is inside the closed box.

## 48 V, and never above 55 V

![Circuit of the 48 V side](../../docs/guide/images/rig-wiring/circuit-48v.svg)

<!-- table: levels -->
| Voltage | What happens there | From |
| --- | --- | --- |
| 40 V | The board stops: too little | `robot.yaml` |
| 48 V | The supply is set to this | chosen |
| 50.5 V | The clamp burns braking energy from here on, at the latest | maker, supply + 2.5 V |
| 52 V | The supply switches itself off | its setting |
| 54 V | The board takes its permit back, the contactor opens | `robot.yaml` |
| 55 V | The most that the motors stand | maker |
| 60 V | The most that the supply can give. Up to here DC counts as safe to touch in a dry room | maker, IEC 60364-4-41 |
<!-- end -->

- **Clamp U2.** A motor that brakes sends energy back, and a bench supply cannot take it. The clamp keeps it from
  flowing back to the supply and burns it in the resistor R2. It works without a program. It sits behind K1, because a
  motor can still brake for a moment after K1 has opened. The clamp must then work without the supply. A user in the
  maker's forum says that it does (seen only as a search result), and [the first braking](#the-first-braking) shows it.
- **The clamp's own temperature switch is off.** The clamp can read a sensor on its resistor and stops working when that
  gets hot. The rig has no such sensor, so the small switch `OTP EN` stands on OFF, and TH1 does this job: it opens K1.
  The clamp's green lamp means "powered", the red one "switched off because of heat", the blue one "burning energy now"
  (maker). A user in the maker's forum had a board without that print whose red lamp stayed on. Nobody has answered why.
- **Whether the clamp is dead** shows only when a motor brakes: see [the first braking](#the-first-braking).
- **Diode D1.** If somebody swaps plus and minus at the supply, the current flows through D1. The supply shows less
  than 2 V, and nothing else gets power.
- **The supply's own protection** is set to 52 V. It is the only thing that stops somebody who turns its knob too far
  before the Teensy does at 54 V.
- **No precharge.** Capacitors that are connected to 48 V all at once take about 350 A for less than 0.1 ms, and that
  burns contacts. The order START, then OUTPUT avoids it: K1 closes without voltage, and the supply fills the capacitors
  with its own current limit. The other order does no harm at once, but wears K1.
- **No extra capacitor.** The maker of the motors wants one at the supply, because the voltage can jump when a motor is
  plugged in or switched on hard. Here no motor is ever plugged in under power, and a switched-on supply rises slowly.
  The clamp also has capacitors of its own: 0.8 mF in the records of this project, while its maker only says "large".

### The first braking

No test without a motor shows whether the clamp really burns energy, and a dead one kills the motor. With the clamp
dead, 0.3 J lift the bus from 48 V to 55 V. The Teensy opens K1 at 54 V and lets the motor go, but a motor that gives
back 100 W lifts the bus by 2.5 V within a millisecond, faster than any of this. (All calculated.)

So let the energy grow in small steps, with every new motor and after every change at the clamp:

1. Read the bus voltage while the motor stands still.
2. Let the motor turn at **5 rpm** and brake it with **2 N·m**. Look at the highest bus voltage.
3. Each time a quarter faster, up to the highest speed that the tests need. Always with 2 N·m: hard braking burns more
   in the windings and hides a dead clamp at first.
4. **If the bus rises by more than 3 V, stop.** The clamp is dead. In these steps the bus is then still below 55 V.
5. A bus that never rises proves nothing yet. The clamp has passed when the bus has risen by 2 to 3 V and no more.
6. **Then the same row of speeds with the red button.** Let the motor turn at 5 rpm, press the button, and look at the
   highest bus voltage. Each time a quarter faster. The board brakes a turning motor for some hundredths of a second
   after a stop, and K1 opens meanwhile (estimated). So this shows whether the clamp works without the supply. **If the
   bus rises by more than 3 V here, it does not.** The red button still protects you, but a stop at high speed can then
   destroy the motor. Ask the maker of the clamp before you go on.

Both rows together take about half an hour (estimated). [`sizing.py`](sizing.py) works them out for both motors, with
any load up to the disc, and for what nobody knows yet: the inertia of the rotors, how warm the windings are, and the
capacitors in the motor.

### Current

<!-- table: sizes -->
| Test | Power at the motor | Current at 48 V | Within the 10 A limit |
| --- | --- | --- | --- |
| X4, 21 N·m against the locked arm, winding at 100 °C | 107 W | 2.2 A | yes |
| X6, 37.8 N·m against the locked arm, winding at 100 °C | 262 W | 5.5 A | yes |
| X4, 8 N·m against the brake at 30 rpm, 80 °C | 46 W | 1.0 A | yes |
| X6, 12 N·m against the brake at 30 rpm, 80 °C | 70 W | 1.5 A | yes |
| X4, 21 N·m on the disc at 83 rpm, 20 °C | 280 W | 5.8 A | yes |
| X6, 37.8 N·m on the disc at 107.8 rpm, 20 °C | 652 W | 13.6 A | **no** |
<!-- end -->

All numbers are calculated from the maker's data. **The supply can give 15 A, but the rig limits it to 10 A.** The
motor lead would get about 85 °C warm with 13.5 A, and F1 protects it with 10 A. Only the X6 with the disc asks for
more, above 67 rpm at full torque. Then the supply lowers its voltage and the motor gets weaker. Below 40 V the board
stops it. Nothing breaks, but the measurement is worthless from there on. The leg needs the 15 A, so a smaller supply
would have to be bought twice.

The Teensy does not measure the current. Read it from the supply.

## The Teensy and what is joined with it

![Circuit of the Teensy](../../docs/guide/images/rig-wiring/circuit-teensy.svg)

The program and the pins are the same as in the leg. [`robot/robot.yaml`](../../robot/robot.yaml) names the pins. The
profile is `bench`.

<!-- table: pins -->
| Pin | Name in `robot.yaml` | Joined with | On the rig |
| --- | --- | --- | --- |
| 2 | `stop_request_n` | KR: 1A-NO | relay 1 joins it with 0 V while the button is released |
| 3 | `contactor_feedback_n` | KR: 2A-NC | relay 2 joins it with 0 V unless the mirror contact proves that K1 is open |
| 4 | `supervisor_heartbeat` | nothing |  |
| 5 | `contactor_permit` | KR: IN3 | relay 3 |
| 6 | `fan_pwm` | nothing |  |
| 7 | `status_red` | nothing |  |
| 8 | `status_green` | nothing |  |
| 9 | `loadcell_drdy_n` | U5: DRDY |  |
| 10 | `loadcell_cs` | U5: CS |  |
| 11 | `loadcell_mosi` | U5: MOSI |  |
| 12 | `loadcell_miso` | U5: MISO |  |
| 13 | `loadcell_sck` | U5: SCLK |  |
| 14 | `bus_voltage` | WV: 1 | R6 and R14 divide the bus voltage |
| 15 | `bus_current` | XD4: F | 0 V: there is no sensor. The board reports "none" |
| 22 | `can0_tx` | U3: TX |  |
| 23 | `can0_rx` | U3: RX |  |
| 24 | `thermistor_1` | RT1: 1 |  |
| 25 | `thermistor_2` | RT2: 1 |  |
| 26 | `thermistor_3` | RT3: 1 |  |
| 27 | `thermistor_4` | TA: 3V3a | 3.3 V: there is no sensor. The board reports "none" |
<!-- end -->

- **Power comes only over USB,** through the isolator U6. It keeps a fault on the 48 V side away from the computer, and
  the motor's current out of the USB cable. The Teensy and its modules need about 0.17 A. The
  converter on such an isolator is made for 0.2 A (shop listings), and test V12 shows whether that is enough. Never
  connect a second 5 V supply.
- **CAN module U3** runs on 5 V, but gives the Teensy only 3.3 V (maker's circuit diagram). Its CAN side is isolated.
  The terminal G is the screen of the cable: inside the module 1 MΩ joins it with the isolated 0 V. Wire 777 ties it to
  0 V, so that the motor and the module speak of the same voltages.
- **Both end resistors** of 120 Ω sit in the box, 3 m away from the motor. The module has none (maker). An echo on this
  short line is over after 0.21 µs, and one bit lasts 1 µs (calculated). If a motor brings its own resistor, one of the
  two comes out.
- **Bus voltage:** R6 and R14 divide it by 20.6. The Teensy's 3.3 V are its yardstick, so the reading is right to
  about 1 %. If wire 431, 764 or 765 breaks, or R6, or R14 has a short, the board reads 0 V or nonsense and no longer
  sees 54 V. A motor that works then stops: 0 V is too little, and nonsense does not agree with what the motor measures
  itself. Without a motor at work nothing happens, until step 7 of the test of the day finds it. The supply's own limit
  of 52 V goes on protecting.
- **Load cell:** the amplifier has the chip ADS1220, which the firmware already speaks. It sends 2,000 readings per
  second.
- **Three ground wires** lead from the Teensy to 0 V, so that no broken wire leaves it without one.

## What the leg has and the rig does not

The firmware is the same, so what is missing was looked up in its sources.

| Missing | What the firmware does without it | What the rig has instead |
| --- | --- | --- |
| Supervisor board (heartbeat, pin 4) | Nothing notices. A program that hangs keeps its permit until the chip's watchdog restarts it after 1 s ([firmware, "If a signal is not wired"](../../firmware/README.md#if-a-signal-is-not-wired)) | The motor lets go after 0.05 s without a message. The red button works all the time |
| Current sensor (pin 15) | The pin is at 0 V, and the board reports "none". No decision depends on it | The supply shows the current |
| Fourth thermistor (pin 27) | The pin is at 3.3 V, and the board reports "none" | nothing |
| Lamps and fan (pins 6, 7, 8) | They go on and off, and nobody sees it | `watch.py` shows the state |
| Safety relay with a delay for sitting down | The board tries to sit down for up to 1 s, but the power is gone at once | nothing has to sit down |

**No signal is faked.** Pins without a partner stay open, or go where the firmware reads "none".

**Power that does not go** is a fault for the firmware, with or without a supervisor board. If K1 still reads as closed
2 s after a stop, or 0.3 s after the permit is gone, and there is voltage behind it, the board reports
`CONTACTOR_STUCK`. It lets no motor work until it has seen K1 open. It cannot open a welded contactor: only your hand at
OUTPUT or at the strip can cut the power then. If a strand of wire leads around K1, K1 itself opens as always and the
board reports no fault. But it starts no motor before it has seen the bus go dark behind an open K1.

## Every single failure

[`failures.py`](failures.py) breaks every wire, contact, relay, fuse, resistor and module of the rig, one at a time. It
lets every two cores of a cable touch, every core and the frame, and every two neighboring terminals on K1, the
relay module, the Teensy's adapter and the two rows of terminals. Each time it works out all voltages and asks four
questions: is the power still on, does the red button cut it, does it stay off after that, and does the Teensy get more
than it stands?

**The red button works with every one of these failures but two:**

- **K1 is welded or jammed.** One welded contact is enough for that. It holds the slide on which the other two sit, and
  nobody promises that these then open. See [above](#one-contactor-and-what-that-means).
- **The red button turns, but its contacts do not follow.** Both contacts hang on the same button. That is why chapter
  5 tests the button every day.

**When the red button is turned back, the power comes back by itself** in these two cases and in three more: START is
stuck, the contact 13-14 of K1 is stuck, or the terminals 1 and A1 of K1 touch. The test of the day finds them in steps
3 and 4. Until then only the order helps: after a stop first OUTPUT off, then the red button back.

Where a failure shows first:

<!-- table: found -->
| First shown by | Failures |
| --- | --- |
| Test of the day, step 1: switch on | 114 |
| Test of the day, step 2: START without permit | 3 |
| Test of the day, step 3: permit | 16 |
| Test of the day, step 4: START | 38 |
| Test of the day, step 7: OUTPUT on | 55 |
| Test of the day, step 8: emergency stop | 13 |
| Only the tests without power | 82 |
| No test | 10 |
| **All** | **331** |
<!-- end -->

**What the test of the day cannot see,** but your safety needs, is in the monthly list of
[chapter 5](../../docs/guide/05-wire-the-rig.md#every-day): contacts that have a second one behind them, the clamp's
diode, its resistor, the earth. A broken core of the load cell is not in it. Before you measure with the cell, pull at
it by hand and see whether its number changes.

**The ten that no test shows:** three wires that a second one covers for (114, 116 and the screen 475), five pairs of
cores that are joined anyway, TH1 when it sticks, and a clamp that burns nothing. TH1 goes into boiling water once a
year. A dead clamp shows in [the first braking](#the-first-braking).

### Broken wires

<!-- table: broken-wires -->
| While a motor works | Broken wire | Shown by |
| --- | --- | --- |
| power goes off | 101, 102, 106 to 108, 115, 201, 202, 204, 302, 303, 309, 310, 406, 431, 701, 711 to 714, 720 to 726, 729 to 734, 743, 744, 751 to 755, 764 to 767, 771 to 776 | the test of the day |
| nothing, it goes on working | 114, 116, 475 | no test |
| nothing, it goes on working | 103 to 105, 117, 118, 130, 137, 471 to 474, 704, 705, 715, 756, 757, 761 to 763, 768, 777 to 781, 794, 797, 803 to 805, 821 | only the tests before power |
| nothing, it goes on working | 461 to 466, 702, 703, 727, 728, 741, 742, 791 to 793, 795, 796, 798 to 802, 811 to 820 | the test of the day |
<!-- end -->

When 713, 714 or one of 771 to 776 breaks, the bus messages do not get through, and the board switches off. 114 and 116
are joined inside the clamp, so each one covers for the other. They carry only the braking current. 475 is the screen of
the load cell's cable.

### Broken parts and contacts

<!-- table: broken-parts -->
| What fails | While a motor works | Emergency stop | Comes back by itself | Found by |
| --- | --- | --- | --- | --- |
| USB cable pulled, or the computer is off | power goes off | works |  | test of the day, step 1 |
| The computer freezes, or its program is killed | power goes off | works |  | test of the day, step 1 |
| K1 1 to 2 does not close | power goes off | works |  | test of the day, step 7 |
| K1 3 to 4 does not close | power goes off | works |  | test of the day, step 7 |
| K1 5 to 6 does not close | power goes off | works |  | test of the day, step 7 |
| K1 13 to 14 stays open | power goes off | works |  | test of the day, step 4 |
| K1 13 to 14 stays closed | nothing, it goes on working | works | **after release, without START** | test of the day, step 3 |
| K1 21 to 22 stays open | nothing, it goes on working | works |  | test of the day, step 1 |
| K1 21 to 22 stays closed | power goes off | works |  | test of the day, step 4 |
| KR 1A-C to 1A-NO stays open | power goes off | works |  | test of the day, step 1 |
| KR 1A-C to 1A-NO stays closed | nothing, it goes on working | works |  | test of the day, step 8 |
| KR 1B-C to 1B-NO stays open | power goes off | works |  | test of the day, step 4 |
| KR 1B-C to 1B-NO stays closed | nothing, it goes on working | works |  | before power: T31 |
| KR 2A-C to 2A-NC stays open | power goes off | works |  | test of the day, step 4 |
| KR 2A-C to 2A-NC stays closed | nothing, it goes on working | works |  | test of the day, step 1 |
| KR 3A-C to 3A-NO stays open | power goes off | works |  | test of the day, step 4 |
| KR 3A-C to 3A-NO stays closed | nothing, it goes on working | works |  | before power: T24, T35 |
| KR 3B-C to 3B-NO stays open | power goes off | works |  | test of the day, step 4 |
| KR 3B-C to 3B-NO stays closed | nothing, it goes on working | works |  | before power: T33 |
| TH1 1 to 2 stays open | power goes off | works |  | test of the day, step 4 |
| TH1 1 to 2 stays closed | nothing, it goes on working | works |  | no test: boiling water, once a year |
| S0 11 to 12 stays open | power goes off | works |  | test of the day, step 4 |
| S0 11 to 12 stays closed | nothing, it goes on working | works |  | before power: T22, T41 |
| S0 21 to 22 stays open | power goes off | works |  | test of the day, step 1 |
| S0 21 to 22 stays closed | nothing, it goes on working | works |  | test of the day, step 8 |
| S2 3 to 4 stays open | nothing, it goes on working | works |  | test of the day, step 4 |
| S2 3 to 4 stays closed | nothing, it goes on working | works | **after release, without START** | test of the day, step 3 |
| K1 stays closed: welded or jammed | nothing, it goes on working | **does not work** | **after release, without START** | test of the day, step 1 |
| K1 does not close any more | power goes off | works |  | test of the day, step 4 |
| The button of S0 turns, but its two contacts do not follow | nothing, it goes on working | **does not work** | **after release, without START** | test of the day, step 8 |
| Relay 1 (stop request) stays on | nothing, it goes on working | works |  | test of the day, step 8 |
| Relay 1 (stop request) stays off | power goes off | works |  | test of the day, step 1 |
| Relay 2 (feedback) stays on | power goes off | works |  | test of the day, step 4 |
| Relay 2 (feedback) stays off | nothing, it goes on working | works |  | test of the day, step 1 |
| Relay 3 (permit) stays on | nothing, it goes on working | works |  | test of the day, step 2 |
| Relay 3 (permit) stays off | power goes off | works |  | test of the day, step 4 |
| F1 blows | power goes off | works |  | test of the day, step 7 |
| R2 is broken | nothing, it goes on working | works |  | before power: T17 |
| R2 has a short | nothing, it goes on working | works |  | before power: T17 |
| F4 blows | power goes off | works |  | test of the day, step 1 |
| R18 is broken | power goes off | works |  | test of the day, step 1 |
| R18 has a short | nothing, it goes on working | works |  | before power: T36 |
| R11 is broken | nothing, it goes on working | works |  | before power: T46 |
| R11 has a short | power goes off | works |  | test of the day, step 4 |
| R6 is broken | power goes off | works |  | test of the day, step 7 |
| R6 has a short | power goes off | works |  | test of the day, step 7 |
| R12 is broken | nothing, it goes on working | works |  | before power: T52 |
| R12 has a short | power goes off | works |  | test of the day, step 7 |
| R13 is broken | nothing, it goes on working | works |  | before power: T52 |
| R13 has a short | power goes off | works |  | test of the day, step 7 |
| R14 is broken | power goes off | works |  | test of the day, step 7 |
| R14 has a short | power goes off | works |  | test of the day, step 7 |
| R15 is broken | nothing, it goes on working | works |  | test of the day, step 1 |
| R15 has a short | nothing, it goes on working | works |  | test of the day, step 1 |
| R16 is broken | nothing, it goes on working | works |  | test of the day, step 1 |
| R16 has a short | nothing, it goes on working | works |  | test of the day, step 1 |
| R17 is broken | nothing, it goes on working | works |  | test of the day, step 1 |
| R17 has a short | nothing, it goes on working | works |  | test of the day, step 1 |
| D1 is broken | nothing, it goes on working | works |  | before power: T8 |
| D1 has a short | power goes off | works |  | test of the day, step 7 |
| The voltmeter H3 stays dark | nothing, it goes on working | works |  | test of the day, step 7 |
| The 24 V adapter gives nothing | power goes off | works |  | test of the day, step 1 |
| The 48 V supply gives nothing | power goes off | works |  | test of the day, step 7 |
| Somebody turns the supply up to 60 V, and its own limit of 52 V fails | power goes off | works |  | test of the day, step 7 |
| The Teensy hangs, its permit stays on | motor stops, power goes off after 1 s | works |  | test of the day, step 2 |
| The Teensy hangs, its permit is off | power goes off | works |  | test of the day, step 4 |
| The clamp's switch has a short: the brake resistor is always on | power goes off | works |  | test of the day, step 7 |
| The clamp's diode has a short | nothing, it goes on working | works |  | before power: T13 |
| The clamp lets nothing through | power goes off | works |  | test of the day, step 7 |
| The clamp burns nothing: broken, or switched off by its own temperature switch | nothing, it goes on working | works |  | no test: the first braking, see above |
<!-- end -->

### What touches

<!-- table: touching -->
| What touches | Cases | Emergency stop works | Stays off after it | Found by the test of the day | Found only before power | Found by no test |
| --- | --- | --- | --- | --- | --- | --- |
| two cores of a cable outside the box, or a core and the frame | 61 | 61 | 61 | 41 | 15 | 5: C21: 712 touches 715, C09: 472 touches 475, C10: 462 touches 464, C10: 462 touches 466, C10: 464 touches 466 |
| two neighboring terminals of K1, XS, XM, TA or KR | 84 | 84 | 83 | 60 | 24 | 0 |
<!-- end -->

The five cases that no test finds do nothing: the cores are joined anyway, at XD0 or at XD4.

### Danger for the Teensy

More than 3.3 V at one of its pins can kill it, unless a resistor in front keeps the current small. These single
failures bring more, and part D of chapter 5 finds each of them before the Teensy goes into its adapter:

<!-- table: harm -->
| What fails | What reaches the Teensy | Into the pin | Found before it goes in, by |
| --- | --- | --- | --- |
| KR: 3A-NO touches 1A-NO | up to 24 V at TA: 2 | more than 1 A | T34 |
| KR: 3A-C touches 1A-NO | up to 24 V at TA: 2 | more than 1 A | T43, T50 |
| KR: 3A-C touches 2A-NC | up to 24 V at TA: 3 | more than 1 A | T20, T50 |
| KR: 3A-NO touches 2A-NC | up to 24 V at TA: 3 | more than 1 A | T34 |
| KR: V+ touches IN3 | up to 24 V at TA: 5, 24 to 27, 3V3a, 3V3b | more than 1 A | T20, T50 |
| R6 has a short | up to 48 V at TA: 14 | more than 1 A | T48 |
| KR: 1B-C touches 1A-NO | up to 24 V at TA: 2 | 188 mA | T43 |
| KR: 1B-C touches 2A-NC | up to 24 V at TA: 3 | 188 mA | T31 |
| Wire 744 is broken | up to 4 V at TA: 5 | 6 mA | T19, T46 |
| Wire 766 is broken; Wire 767 is broken; R14 is broken | up to 48 V at TA: 14 | less than 1 mA | T47 |
<!-- end -->

- **R6** hardly ever fails as a short. What T48 really finds is a wrong resistor, or a strand that goes around it.
- **Relay module:** some of its contacts carry 24 V for the coil, others lead to the pins 2 and 3. If a strand joins
  two of them, 24 V reach the pin until a relay joins it with 0 V and fuse F4 blows. That takes a few milliseconds,
  which is too long.
- **Wire 744** is the relay module's way to 0 V. Without it the current of the relays goes through R11 into pin 5, for
  the few milliseconds until they have dropped.
- **R14 and its two wires:** the 100 kΩ of R6 let less than half a milliampere through, and the Teensy opens K1 at once.
  A chip like this leads that much away by itself. This is usual practice, the chip's maker gives no figure.

## Wrong wires, wrong orders

What happens when somebody mixes something up, and which test shows it. [`check.py`](check.py) also swaps every two
wires that end at the same part, and looks whether a test notices.

**Every order of switching:** [`orders.py`](orders.py) does with the healthy rig whatever hands can do, in every order:
strip, USB plug, 24 V, OUTPUT, permit, START, red button, the motor's plug. The rig then never gets into a state in
which the motor has power while the red button is pressed, without the permit, or before somebody has pressed START.

### Wrong wires

<!-- table: wrong-wires -->
| Mistake | What it leads to if nobody notices | Shown by | What to do |
| --- | --- | --- | --- |
| Plus and minus of the 48 V supply swapped | The diode D1 carries the current: the supply shows under 2 V and its lamp for current limit. Nothing else gets power | V24 | OUTPUT off, change the two wires |
| The supply lead at the small terminals in front of the supply, not at the big ones at its back | The front ones are for 5 A (maker's manual). They get hot, or the supply switches off | a look | Use the terminals at the back |
| The two fuses swapped, or a car fuse for 32 V in F1 | Swapped: the 1 A in F1 blows as soon as a motor works. 32 V: it may keep burning when it should cut 48 V | a look, before part D | F1 holds the one marked 10 A and 80 V, F4 the one marked 1 A |
| Plus and minus of the 24 V adapter swapped | −24 V at the relay module, which may destroy it | V2, V3 | V1 comes before the adapter is connected: do it |
| Two cores of the emergency-stop cable swapped | The contactor does not close. No damage | T21, T37 | Go by the numbers on the contacts: 11 and 12, 21 and 22 |
| Plus and minus of the motor lead swapped | −48 V at the motor, which destroys its electronics | T14, T15 | T14, T15 and V27, before any motor is plugged in |
| A power core of the motor lead at a CAN connector | 48 V at the CAN side of the motor or at the CAN module: both may die | T14, T15, T52, T54 | T52 to T54 and V28, before any motor is plugged in |
| CAN high and CAN low swapped | The motor does not answer. No damage | T53 | Change them at WH and WL |
| Send and receive of the CAN module swapped. Some cables have other colors | The motor does not answer. No damage | T55 | Go by the place in the plug, not by the color |
| 5 V and 0 V of the CAN module swapped | The CAN module may die | T55 | T55, before the Teensy goes in |
| The jumper wires at the amplifier shifted by one pin | 3.3 V the wrong way round at the amplifier, which may destroy it | T59, T60, T62 | T59 to T62, before the Teensy goes in |
| Cores of the load cell in the wrong places | The load cell shows nonsense. No damage | T57, T58 | Measure the cores: T57 and T58 show about the same, all other pairs less |
| The permit wire at another input of the relay module | The relays change their jobs: the contactor does not close, or the board takes its own missing permit for a stop | T46 | T46 and T50, before the Teensy goes in |
| A wire on NC instead of NO at the relay module, or the other way round | The contactor does not close, or the board sees the opposite of what is true | T24, T31, T33, T43, T45 | Find each contact with the meter and mark it, as in step 05 and step 07 |
| The Teensy the wrong way round in its adapter | It gets no 0 V and nothing works. Its supply pins meet only free terminals, so nothing breaks | V12 | USB out, turn it: its USB socket points to the USB isolator |
| The Teensy one hole too far along its adapter | Its 5 V or 3.3 V meet 0 V: the board stays dead. The CAN module may get its supply the wrong way round | V12, V13 | Look along both sides before USB goes in: no pin stands beside its hole |
| The speed switch of the USB isolator on 1.5 Mbit/s, if yours has one | The computer does not see the Teensy. No damage | `watch.py` finds no board | Set it to 12 Mbit/s, full speed |
| The computer's USB cable straight into the Teensy, around the isolator U6 | Everything works. But a fault on the 48 V side can now reach the computer, and the motor's current gets a second way through it | nothing | The cable from the computer only fits into U6. Leave the inner cable in |
| A second motor on the free plug of the first one | Both have the CAN number 1 and answer at the same time. Both may move | nothing | One motor at a time. Tape over the free plug |
| The motor plugged in or pulled out while the voltmeter is lit | A spark burns the contacts. The motor's CAN side may die if 0 V makes contact last | nothing | Only when the voltmeter was lit, went dark, and OUTPUT is off |
<!-- end -->

### Wrong orders

<!-- table: wrong-orders -->
| Mistake | What it leads to if nobody notices | What to do |
| --- | --- | --- |
| START before the board has given its permit | Nothing happens | `watch.py permit`, or the test program, gives the permit |
| OUTPUT on, then START | It works, but the contacts of K1 close on empty capacitors: about 350 A for less than 0.1 ms, each time (calculated) | START first, then OUTPUT on. After a stop: OUTPUT off first |
| START held down while the emergency stop is turned back | The contactor closes at once | Let go of START as soon as the contactor clicks. Nothing may lie on the button |
| START while the emergency stop is pressed | Nothing happens | Turn the red button back first |
| The emergency stop turned back, OUTPUT still on | Nothing starts. 48 V wait in front of the contactor | OUTPUT off, then START, then OUTPUT on |
| The USB plug pulled, or the computer asleep, while a motor works | The contactor opens. The motor runs out by itself | Switch off the computer's sleep. Then begin again with OUTPUT off |
| The computer freezes, or the program is killed, while no motor works | For 2 s nothing. Then the board takes its permit back, and the contactor opens | OUTPUT off. Start the program again, then START, then OUTPUT on |
| The 24 V adapter pulled while a motor works | The contactor opens. It stays open when 24 V come back | OUTPUT off, then begin again |
| The power strip off and on again, or a power cut | Nothing starts. But a supply in its mode OPN comes back with OUTPUT on | OUTPUT off before START. Part F shows how to leave that mode |
| The program gives the permit while the strip is still off | Nothing starts. The board waits with its permit until it has seen the contactor open. For that it needs the 24 V | Strip on first. Then START |
| OUTPUT off while a motor works | The board sees less than 40 V and stops. The contactor opens | Allowed at any time: it is your third way to stop |
| Somebody turns the supply above 52 V while a motor works | The supply's own limit switches it off at 52 V. If that fails, the board opens the contactor at 54 V | Lock the supply's buttons. Set its limit as in part F |
<!-- end -->

## Parts and prices

US dollars, before tax and shipping. Nothing is ordered.

<!-- table: sums -->
| What | US dollars |
| --- | --- |
| Low, likely, high | $819.24 / $1,078.84 / $1,852.08 |
| Of the likely sum: read in a shop's offer on the day in the table | $902.59 |
| from the project's records, read the same way | $99.94 |
| estimated | $76.31 |
| Of the likely sum: parts that the leg uses again, and wire and connectors left over | $976.04 |
| only for the rig | $102.80 |
<!-- end -->

- **read** means: seen in a shop's offer in a search result on that day. The shops' own pages could not be opened from
  where this was written. Check price, stock and data before you order.
- **records** are prices from [`../bill.yaml`](../bill.yaml), the list of the leg and the robot, read the same way.
- **estimated** means that no price was seen.
- **Low** and **high** are the cheapest and the dearest offers seen, or a guess where only one was seen.

<!-- table: prices -->
| ID | Pieces | What | Low | Likely | High | Price from | Used again |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `PSU-60V-15A` | 1 | Bench supply 0 to 60 V, 0 to 15 A, 900 W. Jesverty or KEHIPI SPS-6015H | $155.00 | $200.00 | $280.00 | [read 2026-12-23](https://www.amazon.com/dp/B0DMVPJCZ8) | yes |
| `FUSE-FKS-10A` | 3 | Blade fuse 10 A, 80 V DC. Littelfuse 166.7000.5102 (FKS 80 V) | $5.55 | $10.05 | $23.64 | [read 2026-12-24](https://www.lcsc.com/product-detail/automotive-fuses_littelfuse-166-7000-5102_C3661992.html) |  |
| `KBPC3510` | 1 | Bridge rectifier 35 A with blade terminals. EVVO or Comchip KBPC3510 | $3.49 | $3.49 | $12.47 | [read 2026-12-23](https://www.digikey.com/en/products/detail/evvo/KBPC3510/27691888) | yes |
| `LC1D09BD` | 1 | Contactor, 3 poles, 24 V DC coil, 1 NO + 1 NC. Schneider Electric LC1D09BD | $68.02 | $97.65 | $157.50 | [read 2026-12-24](https://livewiresupply.com/product/lc1d09bd/) | yes |
| `ODRIVE-REGEN-CLAMP` | 1 | Regen clamp with screw terminals and its 2 Ω 50 W resistor. ODrive PWR-CLMP1-ST | $89.00 | $93.00 | $232.45 | [read 2026-12-24](https://shop.odriverobotics.com/products/odrive-regeneration-clamp) | yes |
| `VOLTMETER-22` | 1 | Voltmeter for DC, for the door of the box. Jacobsparts DC 5 to 120 V, two wires, for a hole of 46 × 27 mm | $4.99 | $6.29 | $9.99 | [read 2026-12-27](https://www.newegg.com/jacobsparts-voltmeter-a-grn/p/2A7-00EB-00004) | yes |
| `PTFIX-RD` | 2 | Distribution block, red, 1 feed and 12 outlets, DIN rail. Phoenix Contact 3273092 (PTFIX 6/12X2,5-NS35 RD) | $8.78 | $8.78 | $32.00 | [read 2026-12-24](https://www.digikey.com/en/products/detail/phoenix-contact/3273092/7596956) | yes |
| `PTFIX-BU` | 3 | Distribution block, blue, 1 feed and 12 outlets, DIN rail. Phoenix Contact 3273090 (PTFIX 6/12X2,5-NS35 BU) | $15.18 | $15.18 | $48.00 | [read 2026-12-24](https://www.digikey.com/product-detail/en/phoenix-contact/3273090/277-16124-ND/7596953) | yes |
| `FUSE-HOLDER-ST4` | 2 | Fuse terminal for blade fuses, DIN rail. Phoenix Contact 3036372 (ST 4-FSI/C) | $13.52 | $17.78 | $26.00 | [read 2026-12-24](https://www.electricautomationnetwork.com/en/phoenixcontact/fuse-modular-terminal-block-phoenix-contact-st-4-fsi-c-3036372) | yes |
| `ADAPTER-24V-60W` | 1 | Desktop adapter 24 V DC, 2.5 A. Mean Well GST60A24-P1J | $13.74 | $18.60 | $28.00 | [records](https://www.jameco.com/z/GST60A24-P1J-MEAN-WELL-MEAN-WELL-GST60A24-P1J-60W-24V-AC-to-DC-Desktop-Switching-Power-Supply_2224411.html) | yes |
| `MAINS-CORD-C13` | 2 | Mains cord with a C13 plug and earth | $6.00 | $12.00 | $20.00 | estimated | yes |
| `POWER-STRIP-SWITCH` | 1 | Power strip with one switch for all outlets, surge protection and earth. Tripp Lite TLP606 | $10.00 | $20.01 | $36.00 | [read 2026-12-24](https://www.markertek.com/product/tlp606/tripp-lite-6-outlet-6-ft-cord-790-joule-surge-suppressor) | yes |
| `FUSE-ATO-1A` | 3 | Blade fuse 1 A, 32 V. Littelfuse 0287001.PXCN | $1.05 | $1.50 | $3.00 | [read 2026-12-23](https://www.zoro.com/littelfuse-automotivefuse-blade-black-1a-32vdc-0287001pxcn/i/G021830843) |  |
| `RELAY-4DPDT-24V` | 1 | Relay module, 4 relays with 2 changeover contacts each, 24 V DC, inputs from 2.5 V, DIN rail. CZH-LABS (Electronics-Salon) D-256T, 24 V version | $29.00 | $29.00 | $40.00 | [read 2026-12-23](https://www.czh-labs.com/products/electronics-salon-din-rail-mount-4-dpdt-signal-relay-interface-module-dc-24v-version-504) |  |
| `KSD301-85C` | 1 | Thermal switch KSD301, opens at 85 °C, blade terminals, bag of 5 | $3.00 | $8.15 | $10.00 | [read 2026-12-23](https://www.neweggbusiness.com/p/9B-30D-007Z-00101) | yes |
| `XALK178F` | 1 | Emergency-stop button in a yellow box, turn to release, 2 NC. Schneider Electric XALK178F | $36.00 | $42.79 | $143.33 | [records](https://www.kempstoncontrols.com/XALK178F/Schneider/sku/167934) | yes |
| `XB5AA31` | 1 | Push button, green, 22 mm, 1 NO. Schneider Electric XB5AA31 | $7.15 | $22.34 | $33.11 | [read 2026-12-24](https://www.standardelectricsupply.com/Schneider-Electric-XB5AA31-Non-Illuminated-Pushbutton) | yes |
| `PT-2.5` | 14 | Terminal, one wire on each side, DIN rail. Phoenix Contact 3209510 (PT 2,5) | $4.34 | $14.00 | $22.40 | [read 2026-12-23](https://lcsc.com/product-detail/Industrial-terminal-blocks_Phoenix-Contact-PT-2-5-3209510_C85523.html) | yes |
| `END-STOPS` | 1 | 8 end stops for DIN rail and 2 end covers for the terminals PT-2.5 | $5.00 | $9.00 | $15.00 | estimated | yes |
| `TEENSY-4.1` | 1 | Teensy 4.1 with pins fitted. PJRC TEENSY41_PINS | $35.50 | $35.50 | $45.00 | [read 2026-12-23](https://www.pjrc.com/store/teensy41_pins.html) | yes |
| `TEENSY-TERMINALS` | 1 | Screw-terminal adapter for Teensy 4.1. CZH-LABS (Electronics-Salon) terminal block breakout for Teensy 4.1, screw-mount version | $16.72 | $20.90 | $28.00 | [read 2026-12-23](https://www.czh-labs.com/products/terminal-block-breakout-board-module-for-teensy-41-screw-mount-version) |  |
| `CAN-UNIT-U085` | 1 | CAN module, isolated, 1 Mbit/s, with plug and screw terminals. M5Stack U085 (Unit CAN) | $11.95 | $11.95 | $18.00 | [read 2026-12-23](https://www.digikey.com/en/products/detail/m5stack-technology-co-ltd/U085/16370091) |  |
| `M5-GROVE-PINS` | 1 | Cable from the CAN module's plug to single pins, 20 cm, 5 with pins and 5 with sockets. M5Stack A096 (Grove2Dupont) | $4.50 | $4.50 | $7.00 | [read 2026-12-23](https://shop.m5stack.com/products/grove2dupont-conversion-cable-20cm-5pairs) |  |
| `ADS1220-MODULE` | 1 | Load-cell amplifier board, 24 bit, pins fitted. ShillehTek ADS1220, pre-soldered | $10.99 | $10.99 | $23.00 | [read 2026-12-23](https://shillehtek.com/products/ads1220-24-bit-adc-module-pre-soldered) | yes |
| `JUMPER-F-M-300` | 1 | Jumper wires, socket to pin, 40 pieces, 30 cm. Adafruit 824 | $5.00 | $7.95 | $9.00 | [read 2026-12-23](https://www.adafruit.com/product/824) | yes |
| `USB-ISOLATOR` | 1 | USB isolator, full speed. ShillehTek board with ADuM3160 | $12.99 | $12.99 | $69.99 | [read 2026-12-23](https://shillehtek.com/products/adum3160-single-channel-usb-isolator-module) | yes |
| `USB-A-MICROB` | 1 | USB cable A to Micro-B, 0.3 m | $3.00 | $5.00 | $8.00 | estimated | yes |
| `USB-A-EXTENSION` | 1 | USB extension, A plug to A socket, 1.8 m. Monoprice 13751 | $5.00 | $6.79 | $8.00 | [read 2026-12-23](https://www.monoprice.com/product?p_id=13751) | yes |
| `NTC-10K-LUG` | 4 | Thermistor 10 kΩ on a ring lug M4, 2 m of lead. Amphenol RTS103C1R5M4L202 | $1.20 | $8.00 | $20.00 | [read 2026-12-23](https://www.digikey.at/en/products/detail/amphenol-advanced-sensors/RTS103C1R5M4L202/21724717) | yes |
| `R-100K-0.1%` | 1 | Resistor 100 kΩ, 0.1 %. TE Connectivity YR1B100KCC | $0.60 | $1.01 | $2.00 | [records](https://www.digikey.com/en/products/detail/te-connectivity-passive-product/YR1B100KCC/2387513) | yes |
| `R-5K1-0.1%` | 1 | Resistor 5.1 kΩ, 0.1 %. Yageo MFP50SBRD52-5K1 | $0.60 | $1.01 | $2.00 | estimated |  |
| `R-120R` | 4 | Resistor 120 Ω, 1 %, 0.25 W | $0.40 | $0.40 | $2.00 | estimated | yes |
| `R-10K` | 5 | Resistor 10 kΩ, 1 %, 0.25 W | $0.50 | $0.50 | $2.50 | estimated |  |
| `R-1K` | 2 | Resistor 1 kΩ, 1 %, 0.25 W | $0.20 | $0.20 | $1.00 | estimated |  |
| `R-4K7` | 2 | Resistor 4.7 kΩ, 1 %, 0.25 W | $0.20 | $0.20 | $1.00 | estimated |  |
| `BOX-500X400X200` | 1 | Steel wall box 500 × 400 × 200 mm (20 × 16 × 8 in) with mounting plate. VEVOR 20 × 16 × 8 in, carbon steel, IP65 | $84.90 | $95.00 | $124.90 | [read 2026-12-23](https://www.vevor.com/electrical-enclosure-c_10751/vevor-20x16x8-carbon-steel-electrical-enclosure-wall-mount-junction-box-ip65-p_010399775149) | yes |
| `DIN-RAIL-35` | 1 | DIN rail 35 × 7.5 mm, slotted, 1 m. L-com DIN-35-1 | $5.00 | $12.14 | $15.00 | [read 2026-12-23](https://www.digikey.ca/en/products/detail/l-com/DIN-35-1/21289271) | yes |
| `WAGO-221-415` | 16 | Lever connector for 5 wires. Wago 221-415 | $11.20 | $23.84 | $28.80 | [records](https://zoro.com/wago-splicing-connector-5-conductor-221-415/i/G510607598) | yes |
| `EARTH-STUD-M6` | 1 | Two screws M6 × 25 with 6 nuts and 14 toothed washers | $2.00 | $4.00 | $6.00 | estimated | yes |
| `GLAND-SET` | 1 | Cable glands: 3 × M20, 3 × M16, 2 × M12, with nuts, and a rubber grommet for a 20 mm hole | $7.00 | $11.00 | $18.00 | estimated | yes |
| `STANDOFF-M3` | 1 | Set of nylon standoffs M3 with screws and nuts, at least 16 of 10 mm | $5.00 | $8.00 | $12.00 | estimated | yes |
| `SCREWS-BOX` | 1 | Screws with nuts and washers: 12 × M4 × 12, 2 × M4 × 20, 1 × M5 × 25 | $4.00 | $7.00 | $12.00 | estimated | yes |
| `MOTOR-LEAD-3M` | 1 | Lead for one motor, 3 m, XT30(2+2) plug with sockets at one end, open at the other. Mellow CAN cable 3 m, XT30(2+2) female | $22.99 | $22.99 | $32.00 | [read 2026-12-23](https://west3d.com/products/can-cable-3-meters-with-xt30-2-2) |  |
| `XT30-CAP` | 2 | Cover for the free connector of a motor: cap for an XT30(2+2) plug with male contacts, or self-fusing silicone tape | $1.00 | $4.00 | $8.00 | estimated | yes |
| `CABLE-4X0.75` | 1 | Cable with 4 cores, 18 AWG or 0.75 mm² | $7.00 | $15.00 | $18.00 | [read 2026-12-23](https://www.superbrightleds.com/pvc-jacketed-18-gauge-wire-four-conductor-power-wire-18-awg-4-wire) | yes |
| `WIRE-14AWG-RED` | 1 | Silicone wire 14 AWG, red, 25 ft (7.6 m). Powerwerx Wire-SIL-14-02-25 | $11.00 | $13.70 | $16.00 | [records](https://powerwerx.com/silicone-wire-14-25-red) | yes |
| `WIRE-14AWG-BLACK` | 1 | Silicone wire 14 AWG, black, 25 ft (7.6 m). Powerwerx | $11.00 | $11.23 | $16.00 | [read 2026-12-24](https://powerwerx.com/silicone-wire-14-25-red) | yes |
| `WIRE-14AWG-GREEN-YELLOW` | 1 | Wire 14 AWG, green or green and yellow, 25 ft (7.6 m). Cerrowire 14 AWG stranded THHN, green | $10.00 | $16.83 | $20.00 | [read 2026-12-23](https://www.homedepot.com/p/Cerrowire-25-ft-14-Gauge-Green-Stranded-Copper-THHN-Wire-112-3405A/202564778) | yes |
| `WIRE-20AWG-SET` | 1 | Wire 20 AWG, six colors with 7 m each: black, red, yellow, green, blue, white. Plusivo 20 AWG hook-up wire kit | $15.00 | $23.93 | $28.00 | [read 2026-12-23](https://www.robotshop.com/products/plusivo-20awg-hook-up-wire-kit-6-colors-7m-each) | yes |
| `FERRULE-KIT` | 1 | Wire-end ferrules 0.25 to 2.5 mm² with their crimping tool | $19.99 | $28.13 | $41.00 | [read 2026-12-24](https://www.ebay.com/itm/156927997960) | yes |
| `LUG-KIT` | 1 | Crimp terminals: ring lugs for 14 AWG, 6 × M6, 4 × M8, 3 × M5 and 2 × M3, and insulated blade receptacles 6.3 mm, 4 for 14 AWG and 4 for 20 AWG | $6.00 | $10.55 | $15.00 | [read 2026-12-23](https://www.ebay.com/itm/385522778073) | yes |
| `SMALL-SET` | 1 | Cable ties, adhesive tie mounts, wire numbers 0 to 9, thin tube for bare resistor legs, double-sided foam tape, insulating tape, masking tape | $8.00 | $14.00 | $22.00 | estimated | yes |
| **Sum** |  |  | **$819.24** | **$1,078.84** | **$1,852.08** |  |  |
<!-- end -->

[`bill.yaml`](bill.yaml) also says for each part what a substitute must be able to do, and lists the tools. The motors
and the load cell are in the list of [`cad/rig/`](../../cad/rig/README.md#prices).

## Room for a servo of the head or the tail

The robot is meant to show a mood, with a head and a tail on small servos
([plan for expression](../../docs/expression.md)). The mechanics of the rig take such a servo with one new plate
([other motors](../../cad/rig/README.md#other-motors-on-this-rig)). The box has room for its supply, until it becomes
the box of the leg:

<!-- table: room -->
| Where | Free |
| --- | --- |
| XD1, 48 V behind K1 | 9 outlets |
| XD0, 0 V | 2 outlets |
| Mounting plate, left of U2 | 125 × 120 mm |
| Mounting plate, right of XM | 105 × 110 mm |
| 48 V supply, while an X6 holds its torque limit | 4.5 A |
<!-- end -->

**None of this is drawn, bought or checked.** What to keep to:

- **A converter from 48 to 12 V, wired to XD1 and XD0.** Behind K1 the red button stops the servo too. The robot gets
  such a converter anyway: `DCDC-12V` in [`../bill.yaml`](../bill.yaml), for 12 to 60 V at its input. At full load it
  takes 2.5 A from the supply (calculated, 90 % efficiency). Servos for 5 V need a second converter behind the first.
- **14 AWG up to the converter, and a fuse behind it.** The plan has 7.5 A for the neck and 4 A for the tail
  ([`expression.yaml`](../../robot/expression.yaml), `power`).
- **After a stop the servo lives on for one or two seconds,** until the capacitors behind K1 have fallen to about 12 V
  (calculated).
- **The servo's controller hangs on the computer's USB.** Give this cable an isolator of its own, like U6. Without one
  it joins the computer with the 0 V of the rig.

## What moves into the box of the leg

The box, its rails and its holes are those of the leg. The parts sit where the leg wants them, and every wire with a
number below 700 has the same number and the same two ends there.

<!-- table: wires-that-stay -->
Wires 101 to 108, 114 to 118, 130, 137, 201, 202, 204, 302, 303, 309, 310, 406, 425, 431, 461 to 466, 471 to 475: 36
of 118. Another 8 stay and get a new number: [chapter 12,
A1](../../docs/guide/12-wire-the-leg.md#a1-take-the-rigs-box-apart). The others go.
<!-- end -->

<!-- table: moves -->
| Part | What it is | In the list | When the leg is wired |
| --- | --- | --- | --- |
| **PS1** | 48 V supply | `PSU-60V-15A` | is used again |
| **F1** | Fuse 1 (48 V) | `FUSE-FKS-10A` | stays with the rig. The leg has `FUSE-80V-15A` there |
| **D1** | Diode against a swapped supply | `KBPC3510` | moves onto the small plate TR-E-103 |
| **K1** | Contactor | `LC1D09BD` | stays where it is |
| **U2** | Regen clamp | `ODRIVE-REGEN-CLAMP` | stays where it is |
| **R2** | Brake resistor 2 Ω | `ODRIVE-REGEN-CLAMP` | moves onto the small plate TR-E-103 |
| **XD0** | 0 V star point | `PTFIX-BU` | stays where it is |
| **XD1** | BUS + block | `PTFIX-RD` | stays where it is |
| **H3** | Voltmeter | `VOLTMETER-22` | is used again |
| **PE** | Earth stud of the box | `EARTH-STUD-M6` | stays where it is |
| **PS2** | 24 V adapter | `ADAPTER-24V-60W` | is used again |
| **F4** | Fuse 4 (24 V) | `FUSE-ATO-1A` | stays with the rig. The leg has `FUSE-ATO-3A` there |
| **XD2** | 24 V + block | `PTFIX-RD` | stays where it is |
| **XD3** | 24 V − block | `PTFIX-BU` | stays where it is |
| **KR** | Relay module | `RELAY-4DPDT-24V` | stays with the rig |
| **TH1** | Thermal switch 85 °C | `KSD301-85C` | moves onto the small plate TR-E-103 |
| **S0** | Emergency stop | `XALK178F` | is used again |
| **S2** | START button | `XB5AA31` | stays where it is |
| **XS** | Terminals of the stop cable | `PT-2.5` | stays where it is |
| **XR** | Lever connector, watching contacts | `WAGO-221-415` | spare |
| **TA** | Teensy 4.1 on its terminal adapter | `TEENSY-TERMINALS` | stays with the rig |
| **XD4** | 0 V block of the logic | `PTFIX-BU` | stays where it is |
| **U3** | CAN module | `CAN-UNIT-U085` | stays with the rig |
| **U5** | Load-cell amplifier | `ADS1220-MODULE` | moves to another place on the plate |
| **U6** | USB isolator | `USB-ISOLATOR` | moves to another place on the plate |
| **XM** | Terminals of the measuring cables | `PT-2.5` | stays where it is |
| **WH** | Lever connector, CAN high | `WAGO-221-415` | spare |
| **WL** | Lever connector, CAN low | `WAGO-221-415` | spare |
| **WV** | Lever connector, bus voltage | `WAGO-221-415` | spare |
| **XP** | Lever connector, 3.3 V | `WAGO-221-415` | spare |
| **XA** | Lever connector, 3.3 V | `WAGO-221-415` | moves to another place on the plate |
| **RT1** | Thermistor 1 | `NTC-10K-LUG` | is used again |
| **RT2** | Thermistor 2 | `NTC-10K-LUG` | is used again |
| **RT3** | Thermistor 3 | `NTC-10K-LUG` | is used again |
<!-- end -->

**The Teensy itself goes on to the leg.** Only its adapter TA stays behind. Leave the program on it: chapter 12 cuts a
trace on it, and from then on a USB cable alone no longer feeds it.

This table compares [`wiring.yaml`](wiring.yaml) with the list of the leg, [`../wiring.yaml`](../wiring.yaml). When the
leg's list changes, `generate.py` brings this one up to date. What is new in the leg's box is in
[chapter 12](../../docs/guide/12-wire-the-leg.md).

**In this order:** both mains plugs out. Take out the wires as [A1 of
chapter 12](../../docs/guide/12-wire-the-leg.md#a1-take-the-rigs-box-apart) says, then the parts that stay with the rig.
Then go on with chapter 12. Do all tests again from the start: the rig's tests say nothing about the leg's box.

## What nobody has checked yet

These came from search results, or could not be found at all. Chapter 5 says where to measure or compare.

| Part | Not known | What happens if it is different |
| --- | --- | --- |
| PS1, 48 V supply | How high its over-voltage protection can be set, its earth terminal and mains cord. Its manual describes a mode OPN: OUTPUT comes on with the mains | Part F tests the protection and OPN. Without a protection that can be set to 52 V, take another supply |
| KR, relay module | Order of its terminals. The maker's sheet names them VCC, GND, IN, C, NO and NC, each with a number | You find them with the meter in A5 |
| K1 and S0, contacts 21-22 | Whether 1.1 mA is enough for them for years. The maker names 5 mA as the least for K1. He has tested a contact for such buttons with 1 mA | The rig does not start: F3 |
| F1, fuse 10 A for 80 V | How long the shops still have it. Its maker has ended the series (digikey.com) | OptiFuse ANR80-UL-10A has the same size, stands 80 V DC and breaks 1,000 A ([data sheet](https://www.optifuse.com/optifuse_ecommerce_tools/datasheets/ANR80.pdf), seen only as a search result). [jameco.com](https://www.jameco.com/z/ANR80-UL-10A-OptiFuse-Circuit-Protection-Fuse-Regular-Blade-UL-80V-10A_2697671.html) sells it in fives. Its price was not seen |
| TA, Teensy adapter | Its size, the print of its terminals | The plate has room for 172 × 80 mm |
| U5, U6 | Their size and screw holes | Foam tape instead of screws |
| U6, USB isolator | Whether a Teensy 4.1 works behind it. Its chip passes only 12 Mbit/s and slower. That is enough: the board's messages need about a quarter of it (calculated). [One builder](https://forum.pjrc.com/index.php?threads/usb-isolator-solution-for-teensy-4-0-vs-t3-6.71267/) loads programs and talks through such a chip with a Teensy 4.0, which has the same processor. [A collection of hints](https://gist.github.com/somebox/d969f8a97e5a4362af5049ed554a9e69) says that a Teensy 4.1 needs an isolator for 480 Mbit/s | `watch.py` finds no board although V12 is right. Then take the Hifime Hi-Speed USB Isolator v2, $59.99 to $69.99 at [hifimediy.com](https://hifimediy.com/product/hifime-high-speed-usb-isolator-v2/). It also gives 0.4 A |
| U2, clamp | When you can buy it again at its maker's | [Other sources](#if-the-clamp-cannot-be-bought) |
| U2, clamp | How big its capacitors are, and whether it works while K1 is open | [The first braking](#the-first-braking) shows both. Its rule holds from 0.1 to 1.6 mF |
| R2, its resistor | How its leads end | Lever connectors or ring lugs, step 03 |
| C21, motor lead | Colors of its cores, whether the shield reaches the plug | A5 measures the cores |
| H3, voltmeter | The thickest wire that fits | A lever connector, step 03 |
| Box | The usable size of its mounting plate | The rig needs 440 × 350 mm |
| Motors | Whether they bring their own 120 Ω, whether their housing is joined with 0 V, how their two connectors are joined | V31 and part G measure it |
| K1 | How fast it opens in this circuit. Alone it takes 16 to 24 ms (maker), and the relays add a few | Part F: the voltmeter goes dark, and that counts |
| 0.05 s until the motor lets go | Never seen on a real motor | Chapter 9 tests it |

### If the clamp cannot be bought

On 24 December 2026 the maker's shops in the US and in Europe showed the clamp as sold out, alone and in the kit with a
48 V supply. **Ask for it before you order anything else.** Never let a motor brake without a clamp. These were on offer
that day (search results, none of them tried):

| Source | Price | What to know |
| --- | --- | --- |
| [dhm-online.com](https://www.dhm-online.com/en/research-robotics-and-advanced-systems/13865-odrive-regen-clamp-screw-terminals-odrive.html), Germany | EUR 217.16 | The same clamp with screw terminals and its resistor, "immediate availability" |
| [STP-DRVA-RC-050A](https://www.automationdirect.com/adc/shopping/catalog/motion_control/stepper_systems/power_supplies_and_regen/stp-drva-rc-050a), a clamp of another make | $93, in stock | For one motor only, too small for the leg, which then needs its own. See below |
| The maker's shops, [US](https://shop.odriverobotics.com/products/odrive-regeneration-clamp) and [EU](https://eu.odriverobotics.com/shop/odrive-regen-clamp) | $89, EUR 89 | Sold out |

**With the STP-DRVA-RC-050A** the resistor R2, the wires 117 and 118 and test T17 fall away, and TH1 goes onto its case.
Its terminals Vin+ and Vin− take the wires of IN+ and IN−, Vout+ and Vout− those of OUT+ and OUT−. It works from 10 to
80 V DC. Its built-in resistor of 10 Ω stands 50 W all the time and 800 W for a moment (maker). At 50 V it burns 250 W,
enough for the 230 W that an X6 gives back for a moment (calculated). The green lamp means that the supply is there, the
red one that it burns energy (maker). Its sheet does not say from which voltage it works. A sheet of Applied Motion for
such clamps says: about 1.2 V above the supply. The first braking shows it: with a rise of more than 3 V it does not
fit.

## Change something

[`wiring.yaml`](wiring.yaml) holds every device, terminal, cable and wire. All drawings and tables come from it. You
need Python 3.12 or later with the packages `numpy`, `PyYAML` and `pytest`. Run everything from the root of the
repository:

```bash
python3 -m electrical.rig.check          # all checks, half a minute. With --fast: three seconds
python3 -m electrical.rig.generate       # writes the pictures and tables again, half a minute
python3 -m electrical.rig.failures       # every single failure and what it does
python3 -m electrical.rig.orders         # every order of switching. With --failures: with each failure, 10 minutes
python3 -m electrical.rig.meter          # what the meter has to show in each test
python3 -m electrical.rig.sizing         # currents, voltages and times
python3 -m pytest electrical/rig         # tests, under a minute
```

| File | What it holds |
| --- | --- |
| [`wiring.yaml`](wiring.yaml) | devices, places, holes, cables, wires, working steps |
| [`tests.yaml`](tests.yaml) | every test with its limits, and the monthly list |
| [`mistakes.yaml`](mistakes.yaml) | wrong wires and wrong orders |
| [`bill.yaml`](bill.yaml) | parts, prices, tools |
| [`net.py`](net.py), [`solve.py`](solve.py) | what is joined with what, and the voltage at every terminal |
| [`machine.py`](machine.py) | the rig in operation: relays, contactor, firmware, person |
| [`check.py`](check.py), [`failures.py`](failures.py), [`orders.py`](orders.py), [`meter.py`](meter.py), [`sizing.py`](sizing.py) | the checks |
| [`pictures.py`](pictures.py), [`circuits.py`](circuits.py), [`overview.py`](overview.py), [`tables.py`](tables.py), [`generate.py`](generate.py) | the drawings and tables |
| [`watch.py`](watch.py) | shows what the board sees and leads through the test of the day. It needs no packages |

**After a change in `../wiring.yaml`, in `robot/robot.yaml` or in the firmware** run check, generate and the tests
again.

## Sources

| What | From |
| --- | --- |
| Contactor: DC rating, coil, mirror contact, opening time, least current | [catalog](https://docs.rs-online.com/2004/0900766b8147761e.pdf), [maker's answer FA126437](https://www.se.com/us/en/faqs/FA126437/), [data sheet](https://assets.alliedelec.com/v1584649223/Datasheets/653d6650390e7b02db52f004245d1b1a.pdf) |
| A contact for such buttons, ZBE102 | [data sheet](https://www.se.com/in/en/product/ZBE102) |
| Relay module: levels, currents, contacts | [data sheet](https://www.czh-labs.com/u_file/1812/file/24993e0189.pdf) |
| Regen clamp: levels, lamps, temperature switch, order of the terminals | [maker's data sheet](https://docs.odriverobotics.com/v/latest/hardware/regen-clamp-datasheet.html), seen only as search results. The red lamp that stays on: [forum](https://discourse.odriverobotics.com/t/cant-disable-regen-clamp-overtemperature-protection-led/14790) |
| Motor: plug, 15 A, 55 V, end resistor, capacitor | maker's manual V1.1 and data sheets, read with [`fetch_maker_files.py`](../../cad/common/fetch_maker_files.py) |
| CAN module | [maker's shop](https://shop.m5stack.com/products/canbus-unitca-is3050g), [maker's circuit diagram](https://github.com/m5stack/m5-docs/blob/master/docs/en/unit/can.md) |
| 48 V supply: terminals, its protection, the mode OPN | [a copy of its manual](https://manuals.plus/asin/B0DHFYBYVT) and [the maker's manual for a sister model](https://wsimg.jesverty.com/Upfile/438/Annex/2025/02/21/1740121456.pdf), seen only as search results |
| Clamp of the other make | [data sheet](https://cdn.automationdirect.com/static/specs/cutsheet/STP-DRVA-RC-050A_cutsheet.pdf) and [Applied Motion's](https://www.electromate.com/media/assets/catalog-library/pdfs/applied-motion-products/AMP_Regen_Clamp_Specsheet.pdf), seen only as search results |
| 60 V DC in a dry room | IEC 60364-4-41, not read, known from secondary sources |
