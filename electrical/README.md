# Electrics

Power, stop circuit, CAN and wiring for one leg, in full detail. For the whole robot there is a plan. Everything here
was calculated or simulated. **Nothing has been bought, built or measured yet, and nothing here is approved for
purchase.**

**To build it,** follow [chapter 12, wire the leg](../docs/guide/12-wire-the-leg.md). This folder says why it is built
that way.

| Read | To learn |
| --- | --- |
| [`rig/README.md`](rig/README.md) | the smaller circuit that the project starts with: the motor rig |
| [`power.md`](power.md) | how 48 V reaches the drives, and what keeps it below their limit |
| [`stop_circuit.md`](stop_circuit.md) | what a stop does, every single failure, which tests to repeat and when |
| [`can.md`](can.md) | the CAN line, its two ends, the plug on the drives |
| [`boards.md`](boards.md) | the circuit board with controller and supervisor: how it works, terminals, what it survives. [`pcb/README.md`](pcb/README.md) says how to order and test it |
| [`robot.md`](robot.md) | the plan for the whole robot |
| [`wiring.yaml`](wiring.yaml) | every device, terminal, cable and wire of the leg. All drawings and tables come from it |
| [`boards.yaml`](boards.yaml) | circuit and terminals of the board as data |
| [`tests.yaml`](tests.yaml) | every measurement of the guide with its limits |
| [`bill.yaml`](bill.yaml) | what to buy for the leg, what comes from the rig, what a substitute must meet, price and source |

## Rig, leg, robot

**Motor rig.** One motor on a table, with a simple circuit: one contactor, one stop button, no program that watches over
it.

**Leg.** The electronics box of the rig is rebuilt. It then feeds the three drives of one leg, with two contactors, two
stop buttons and a supervisor. Half of its parts, by price, come from the rig. A stop cuts the power at once:
[why](stop_circuit.md#at-once-on-the-stand-after-15-s-on-the-robot). The same box serves the first front leg after the
hind leg.

![Block diagram of the leg: two supplies and two stop buttons on the left, the electronics box in the middle, the three drives of the leg on the right, the computer below](../docs/guide/images/wiring/blocks-leg.svg)

**Robot.** A plan with ratings and open points, not a wiring instruction. The same circuit with the same names, and a
stop lets the robot sit down first.

![Block diagram of the robot: battery, contactors and clamp on the left, one circuit board in the middle, twelve drives on three CAN lines on the right, the modules for head, tail, back and voice below](../docs/guide/images/wiring/blocks-robot.svg)

## Ratings of the box

<!-- table: ratings -->
| What | Rating | Source |
| --- | --- | --- |
| Supply | 42 to 49.2 V DC, set to 48 V, limited to 15 A | chosen |
| Never above | 55 V at the drives | maker of the drives |
| Main fuse F1 | 15 A, for at least 60 V DC | chosen |
| Output to the leg | fuse F2, 15 A, for at least 60 V DC | chosen |
| Plug on the drive, XT30(2+2) | 15 A for as long as you like | maker, from a search summary |
| Contactors K1, K2 | 20 A at 48 to 75 V DC, resistive load. Each has its three contacts in series | maker's catalog, from a search summary |
| Regen clamp | takes 1.3 kW while it brakes, 50 W on average | calculated, maker's resistor |
| 24 V side | 3 A fuse, takes about 1.2 A | estimated |
| Energy in the capacitors | 6.3 J at 48 V | calculated |
| Surroundings | dry room, 10 to 35 °C. Not for outdoors | chosen |
<!-- end -->

### A leg with an X6 in its knee

The box was designed for a hind leg with three X4. The front legs of the robot have two X4 and the stronger X6 in the
knee, and a hind leg gets an X6 too if the motor rig shows that the X4 is too weak there. **The box carries such a leg
as it is. No part has to be larger, and it costs nothing more** (all values calculated):

<!-- table: leg-x6 -->
| Calculated | Three X4 | Two X4, and an X6 in the knee | What the box stands |
| --- | --- | --- | --- |
| All three joints push with their torque limits and turn with 2 rad/s, for 10 s | 423 W, 8.8 A | 636 W, 13.3 A | supply 15 A, fuses F1 and F2 15 A, contactors 20 A, wires of 14 AWG 21 A |
| The same with the torques that they may hold on average (RMS) | 82 W, 1.7 A | 100 W, 2.1 A | the same |
| So fast may all three turn at their torque limits before the supply holds the current at its limit | 66 rpm | 29 rpm | 15 A |
| The knee alone, at its torque limit and its speed limit at the same time | 267 W, 5.6 A | 715 W, 14.9 A | its plug 15 A, its wires of 16 AWG 16 A |
| Voltage lost on the way to the knee | 1.1 V | 1.6 V | 2.4 V, 5 % of the supply (our choice) |
| All three brake as hard as they can, each at its highest speed | 546 W | 967 W | the clamp burns 1275 W |
| The same with a broken clamp: the bus passes 55 V after | 3.6 ms | 2.0 ms | nothing is fast enough. That is why the clamp gets a test every day |
<!-- end -->

The fuses do not open before the supply has reached its limit. If all three joints push that hard and turn faster, the
supply holds the current at 15 A and the voltage falls. Below 40 V the program lets the leg sit down. That is slow, not
dangerous.

An X6 in the knee of a hind leg needs a little less than this table says, because the metal of the hind leg allows it
only 36 N·m.

## Rules for everyone who works on it

48 V DC does not go through dry skin in a dangerous way, but it welds rings to wires and starts fires. The drives behind
it break fingers. The mains side of the two supplies, the voltage of the wall outlet, can kill: **never open them, and
use only their own mains plugs.**

1. **Who:** an adult who can solder and crimp and has read this page. Nobody works on the leg alone in the house.
2. **Off means:** a stop button is pressed and stays pressed, the voltmeter BUS LIVE was lit and has gone dark, OUTPUT
   of the 48 V supply is off, both mains plugs are pulled. Then measure less than 5 V between XD1 and XD0. With a broken
   clamp the capacitors need about 12 seconds to get there.
3. **One hand** when you measure with power on. Clip the black probe to XD0, use the red one with one hand. No rings, no
   watch, no necklace.
4. **Polarity:** measure every new plug before a drive sees it. A drive with swapped polarity is lost.
5. **Never plug or unplug a drive under power.**
6. **A blown fuse** gets replaced once by the same type, rated for at least 60 V DC. If it blows again, look for the
   cause. A common 32 V car fuse can keep burning at 48 V.
7. **Never bridge a contact of the stop circuit,** not even for one test. The only bridges are the ones that chapter 12
   names in its tests.
8. **Do not go on after a stop that nobody can explain.**
9. **Two clicks after START.** Without drives, 2 seconds after the click of a stop BUS LIVE must show less than 10 V, or
   nothing. If it still shows 20 V or more, the clamp does not work. It is dark after about 4 seconds at the latest. If
   either is missing, find out why before the next run.

## Teensy pins

The pin numbers come from [`robot/robot.yaml`](../robot/robot.yaml). A wire with more than 3.3 V destroys the Teensy, so
the two 24 V inputs pass optocouplers and the 48 V input passes a divider.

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

**The electronics of one leg, in US dollars, before tax and shipping:**

<!-- table: bill-sums -->
| What | Low | Likely | High |
| --- | --- | --- | --- |
| **to buy for the leg, if you built the motor rig** | $882 | $1,122 | $1,823 |
| worth of the parts that come from the rig | $718 | $959 | $1,670 |
| to buy for the leg, if you never built the rig | $1,600 | $2,081 | $3,494 |
<!-- end -->

The prices were read in December 2026, mostly in search results, without opening the shop's page. "Estimated" means that
nobody has seen a price. Low takes the best price seen for each part, high a dear shop or a dearer kind.

The drives and the mechanics have lists of their own: [the leg](../cad/leg/README.md), [its
stand](../cad/stand/README.md#prices). [The page of the build stages](../docs/steps.md) adds everything up, with tax and
shipping.

### What you buy

"1 of 2" means: the box needs two, and the other one comes from the rig.

<!-- table: bill-new -->
| ID | Pieces to buy | What | Low | Likely | High | Price from |
| --- | --- | --- | --- | --- | --- | --- |
| `LC1D09BD` | 1 of 2 | Contactor, 3 poles, 24 V DC coil, 1 NO + 1 NC. Schneider Electric LC1D09BD | $68.02 | $97.65 | $157.50 | [read 2026-12-24](https://livewiresupply.com/product/lc1d09bd/) |
| `FINDER-55.34-24V` | 1 | Relay, 4 changeover contacts, 24 V DC coil. Finder 55.34.9.024.0040 | $9.88 | $11.70 | $12.64 | [read 2026-12-24](https://www.factorymation.com/55-34-9-024-0040) |
| `FINDER-55.34-12V` | 1 | Relay, 4 changeover contacts, 12 V DC coil. Finder 55.34.9.012.0040 | $10.77 | $12.64 | $16.29 | [read 2026-12-24](https://www.digikey.com/en/products/detail/finder-relays-inc/55-34-9-012-0040/10055919) |
| `FINDER-94.04` | 2 | Socket for the relays, DIN rail, screw terminals. Finder 94.04SPA | $10.82 | $14.94 | $18.58 | [read 2026-12-24](https://zoro.com/finder-panel-screw-socket-for-5534-relay-10pk-9404spa/i/G012185617) |
| `ACS711EX-31A` | 1 | Current sensor board, ±31 A, 3.3 V. Pololu 2453 | $4.85 | $4.85 | $9.00 | [read 2026-12-24](https://www.pololu.com/product/2453) |
| `CAP-4700U-100V` | 1 | Capacitor 4700 µF, 100 V, 36 × 82 mm, screw terminals. KEMET ALS30A472DE100 | $16.32 | $21.22 | $29.74 | [read 2026-12-27](https://octopart.com/part/kemet/ALS30A472DE100) |
| `CAP-CLAMP` | 1 | Ring clamp for a capacitor of 35 or 36 mm, holds it upright. KEMET V3 | $3.34 | $4.57 | $6.00 | [read 2026-12-24](https://www.digikey.co.uk/en/products/detail/kemet/V3/4833369) |
| `HS50-22R` | 1 | Resistor 22 Ω, 50 W, aluminium housing. Ohmite (Arcol) HS50 22R J | $5.66 | $7.58 | $10.00 | [read 2026-12-23](https://www.digikey.com/en/products/detail/ohmite/HS50-22R-J/5307835) |
| `HS25-1K` | 2 | Resistor 1 kΩ, 25 W, aluminium housing. Ohmite (Arcol) HS25 1K J | $7.50 | $10.70 | $18.00 | [read 2026-12-24](https://azcus.digikey.com/en/products/detail/ohmite/HS25-10R-F/5307680) |
| `FUSE-80V-15A` | 5 | Blade fuse 15 A, 80 V DC. OptiFuse ANR80-UL-15A | $17.90 | $18.25 | $26.50 | [read 2026-12-24](https://www.masterelectronics.com/en/optifuse/anr80ul15a-60458379.html) |
| `FUSE-ATO-3A` | 3 | Blade fuse 3 A, 32 V. Littelfuse 0287003.PXCN | $0.63 | $1.50 | $2.37 | [read 2026-12-24](https://octopart.com/part/littelfuse/0287003.PXCN) |
| `FUSE-HOLDER-ST4` | 1 of 3 | Fuse terminal for blade fuses, DIN rail. Phoenix Contact 3036372 (ST 4-FSI/C) | $6.76 | $8.89 | $13.00 | [read 2026-12-24](https://www.electricautomationnetwork.com/en/phoenixcontact/fuse-modular-terminal-block-phoenix-contact-st-4-fsi-c-3036372) |
| `PNOZ-S5` | 1 | Safety relay with two contacts that open at once and two that open after a delay you set. Pilz 750105 (screws) or 751105 (spring terminals) | $379.15 | $435.35 | $643.99 | [read 2026-12-27](https://octopart.com/part/pilz/750105) |
| `XALK178F` | 1 of 2 | Emergency-stop button in a yellow box, turn to release, 2 NC. Schneider Electric XALK178F | $36.00 | $42.79 | $143.33 | [records](https://www.kempstoncontrols.com/XALK178F/Schneider/sku/167934) |
| `LAMP-22-GREEN` | 1 | Lamp, green, LED, 24 V, for a 22 mm hole, screw terminals | $0.99 | $2.50 | $15.39 | [read 2026-12-24](https://abra-electronics.com/opto-illumination/led-indicators/led-indicators-22mm/ad16-22ds-24v-gn-24v-22mm-green-panel-mount-led-indicator-light.html) |
| `LAMP-22-RED` | 1 | Lamp, red, LED, 24 V, for a 22 mm hole, screw terminals | $0.99 | $2.50 | $15.15 | [read 2026-12-24](https://abra-electronics.com/opto-illumination/led-indicators/led-indicators-22mm/ad16-22ds-24v-rd-24v-22mm-red-panel-mount-led-indicator-light.html) |
| `TR-E-101-102` | 1 | Circuit board with controller and supervisor: one order of five bare boards, two of them fitted | $123.00 | $173.00 | $314.00 | [estimated](pcb/README.md) |
| `BOARD-PLUGS` | 1 | Ten plugs for the cables at the board, one of each number in electrical/pcb/README.md. Cixi Kefa KF2EDGK and KF2EDGKM | $6.63 | $6.63 | $12.00 | [read 2026-12-22](pcb/README.md) |
| `TR-E-103` | 1 | Aluminium plate 220 × 92 mm, 3 to 5 mm thick, you saw and drill it | $10.00 | $18.85 | $40.25 | [read 2026-12-24](https://www.speedymetals.com/p-2238-316-x-4-6061-t6511-aluminum-extruded.aspx) |
| `DDR-15G-5` | 1 | Converter 24 V to 5 V, 3 A, DIN rail. Mean Well DDR-15G-5 | $20.10 | $20.10 | $20.70 | [read 2026-12-24](https://bravoelectro.com/ddr-15g-5.html) |
| `NF-A8-5V-PWM` | 1 | Fan 80 mm, 5 V, 4 wires. Noctua NF-A8 5V PWM | $17.95 | $17.95 | $24.99 | [read 2026-12-23](https://www.newegg.com/noctua-nf-a8-5v-pwm/p/1YF-000T-000N0) |
| `R-100K-0.1%` | 2 of 3 | Resistor 100 kΩ, 0.1 %. TE Connectivity YR1B100KCC | $1.20 | $2.02 | $4.00 | [records](https://www.digikey.com/en/products/detail/te-connectivity-passive-product/YR1B100KCC/2387513) |
| `GLAND-ADD` | 1 | One more cable gland M20 and one more M16, with nuts | $2.00 | $3.00 | $6.00 | estimated |
| `SCREWS-LEG` | 1 | Screws with nuts and washers: 4 × M4 × 30, 4 × M4 × 50, 4 × M4 × 12, 11 × M3 × 12, 2 × M5 × 10, 4 × washer M3, 8 spacers of 15 mm for M4 (aluminium or nylon), 8 toothed washers M4 | $5.00 | $9.00 | $15.00 | estimated |
| `XT60-F` | 1 | XT60 socket for a cable, with cap. Amass XT60H-F | $0.79 | $0.79 | $2.00 | [read 2026-12-23](https://www.jameco.com/z/XT60H-M-Amass-XT60-Male-Bullet-Connector-2-Position-with-Hood-for-RC-Battery-Free-Hanging_2338407.html) |
| `XT60-M` | 1 | XT60 plug for a cable, with cap. Amass XT60H-M | $0.79 | $0.96 | $2.00 | [read 2026-12-23](https://www.berrybase.de/en/amass/) |
| `XT30-2P2-F` | 4 | XT30(2+2) plug with female contacts, for a cable, with a cap. Amass XT30U(2+2)-F or XT30(2+2)-F | $1.40 | $5.96 | $12.00 | [read 2026-12-24](https://www.jameco.com/z/XT30U-2-2-F-G-B-Amass-XT30U-2-2-Female-Power-Signal-Connector-Gold-Plated-Black_2896583.html) |
| `XT30-CAP` | 1 of 3 | Cover for the free connector of a motor: cap for an XT30(2+2) plug with male contacts, or self-fusing silicone tape | $0.50 | $2.00 | $4.00 | estimated |
| `M12-SOCKET-5F` | 1 | M12 socket for the wall, 5 contacts, A-coded, with wires. Phoenix Contact 1419658 (SACC-DSI-M12FS-5CON-M16/0,5) | $17.40 | $21.06 | $25.43 | [read 2026-12-24](https://www.electronicsdatasheets.com/manufacturers/phoenix-contact-ltd/parts/1419658) |
| `M12-LEAD-2M` | 1 | CAN cable 2 m, molded M12 plug, other end open, shielded. Phoenix Contact 1507421 (SAC-5P-M12MS/2,0-920) | $26.08 | $38.59 | $45.00 | [read 2026-12-23](https://us.wiautomation.com/phoenix-contact/general-automation/1507421-phoenix-contact-sac-5p-m12ms-2-0-920) |
| `CABLE-4X0.75` | 1 of 2 | Cable with 4 cores, 18 AWG or 0.75 mm² | $7.00 | $15.00 | $18.00 | [read 2026-12-23](https://www.superbrightleds.com/pvc-jacketed-18-gauge-wire-four-conductor-power-wire-18-awg-4-wire) |
| `WIRE-14AWG-RED` | 1 of 2 | Silicone wire 14 AWG, red, 25 ft (7.6 m). Powerwerx Wire-SIL-14-02-25 | $11.00 | $13.70 | $16.00 | [records](https://powerwerx.com/silicone-wire-14-25-red) |
| `WIRE-16AWG-SET` | 1 | Silicone wire 16 AWG, red and black, 10 ft (3 m) of each. BNTECHGO 16 AWG, 10 ft red and 10 ft black | $10.00 | $14.00 | $20.00 | estimated |
| `WIRE-18AWG-YELLOW` | 1 | Wire 18 AWG, yellow, 100 ft (30 m). Jameco ValuePro 822-4 | $8.00 | $15.95 | $20.00 | [read 2026-12-24](https://www.jameco.com/z/822-4-Jameco-ValuePro-18-AWG-Yellow-Stranded-Tinned-Copper-Hook-Up-Wire-100-Feet_734105.html) |
| `WIRE-24AWG-SET` | 1 | Silicone wire 24 AWG, ten colors with 10 ft (3 m) of each. BNTECHGO 24 AWG, ten colors, 10 ft each | $12.95 | $16.71 | $25.00 | [read 2026-12-24](https://www.ebay.com/itm/276739678564) |
| `SLEEVE-12` | 1 | Braided sleeve 1/2 in (12 mm), 25 ft (7.6 m). Techflex CCP0.50BK25 | $12.89 | $14.95 | $37.49 | [read 2026-12-24](https://www.jameco.com/z/CCP0-50BK25-Techflex-25-Flexo-reg-1-2-Clean-Cut-Braided-Sleeve_162165.html?CID=MERCH) |
| `SMALL-LEG` | 1 | Heat-shrink tube 3, 6 and 12 mm, of the 6 mm one 1 m in one piece; heat paste | $8.00 | $14.00 | $22.00 | estimated |
| **Sum** |  |  | **$882.26** | **$1,121.85** | **$1,823.34** |  |
<!-- end -->

### What comes from the rig

You have paid for these already. Afterwards the rig has no electronics any more. If you want to keep it in working order
beside the leg, you need all of them a second time.

<!-- table: bill-rig -->
| ID | Pieces from the rig | What | For | Worth, likely |
| --- | --- | --- | --- | --- |
| `PSU-60V-15A` | 1 | Bench supply 0 to 60 V, 0 to 15 A, 900 W. Jesverty or KEHIPI SPS-6015H | PS1 | $200.00 |
| `ADAPTER-24V-60W` | 1 | Desktop adapter 24 V DC, 2.5 A. Mean Well GST60A24-P1J | PS2 | $18.60 |
| `MAINS-CORD-C13` | 1 | Mains cord with a C13 plug and earth | PS2 | $6.00 |
| `POWER-STRIP-SWITCH` | 1 | Power strip with one switch for all outlets, surge protection and earth. Tripp Lite TLP606 | feeds PS1 and PS2. Second way to cut the power | $20.01 |
| `ODRIVE-REGEN-CLAMP` | 1 | Regen clamp with screw terminals and its 2 Ω 50 W resistor. ODrive PWR-CLMP1-ST | U2, R2 | $93.00 |
| `LC1D09BD` | 1 of 2 | Contactor, 3 poles, 24 V DC coil, 1 NO + 1 NC. Schneider Electric LC1D09BD | K1, K2 | $97.65 |
| `KBPC3510` | 1 | Bridge rectifier 35 A with blade terminals. EVVO or Comchip KBPC3510 | D1 | $3.49 |
| `KSD301-85C` | 1 | Thermal switch KSD301, opens at 85 °C, blade terminals, bag of 5 | TH1 | $8.15 |
| `FUSE-HOLDER-ST4` | 2 of 3 | Fuse terminal for blade fuses, DIN rail. Phoenix Contact 3036372 (ST 4-FSI/C) | F1, F2, F4 | $17.78 |
| `VOLTMETER-22` | 1 | Voltmeter for DC, for the door of the box. Jacobsparts DC 5 to 120 V, two wires, for a hole of 46 × 27 mm | H3 | $6.29 |
| `XALK178F` | 1 of 2 | Emergency-stop button in a yellow box, turn to release, 2 NC. Schneider Electric XALK178F | S0, S1 | $42.79 |
| `XB5AA31` | 1 | Push button, green, 22 mm, 1 NO. Schneider Electric XB5AA31 | S2 | $22.34 |
| `TEENSY-4.1` | 1 | Teensy 4.1 with pins fitted. PJRC TEENSY41_PINS | U101, in the sockets of the board | $35.50 |
| `ADS1220-MODULE` | 1 | Load-cell amplifier board, 24 bit, pins fitted. ShillehTek ADS1220, pre-soldered | U5 | $10.99 |
| `JUMPER-F-M-300` | 1 | Jumper wires, socket to pin, 40 pieces, 30 cm. Adafruit 824 | C25 | $7.95 |
| `USB-ISOLATOR` | 1 | USB isolator, full speed. ShillehTek board with ADuM3160 | U6 | $12.99 |
| `USB-A-MICROB` | 1 | USB cable A to Micro-B, 0.3 m | C05, inside the box | $5.00 |
| `USB-A-EXTENSION` | 1 | USB extension, A plug to A socket, 1.8 m. Monoprice 13751 | C05, from the isolator to the computer | $6.79 |
| `NTC-10K-LUG` | 4 | Thermistor 10 kΩ on a ring lug M4, 2 m of lead. Amphenol RTS103C1R5M4L202 | RT1 to RT4 | $8.00 |
| `R-100K-0.1%` | 1 of 3 | Resistor 100 kΩ, 0.1 %. TE Connectivity YR1B100KCC | R6, R7, R8 | $1.01 |
| `R-120R` | 2 | Resistor 120 Ω, 1 %, 0.25 W | R10, one spare | $0.20 |
| `BOX-500X400X200` | 1 | Steel wall box 500 × 400 × 200 mm (20 × 16 × 8 in) with mounting plate. VEVOR 20 × 16 × 8 in, carbon steel, IP65 | electronics box | $95.00 |
| `DIN-RAIL-35` | 1 | DIN rail 35 × 7.5 mm, slotted, 1 m. L-com DIN-35-1 | cut into 332, 162 and 114 mm | $12.14 |
| `PTFIX-BU` | 3 | Distribution block, blue, 1 feed and 12 outlets, DIN rail. Phoenix Contact 3273090 (PTFIX 6/12X2,5-NS35 BU) | XD0, XD3, XD4 | $15.18 |
| `PTFIX-RD` | 2 | Distribution block, red, 1 feed and 12 outlets, DIN rail. Phoenix Contact 3273092 (PTFIX 6/12X2,5-NS35 RD) | XD1, XD2 | $8.78 |
| `PT-2.5` | 14 | Terminal, one wire on each side, DIN rail. Phoenix Contact 3209510 (PT 2,5) | XS (6), XM (8) | $14.00 |
| `END-STOPS` | 1 | 8 end stops for DIN rail and 2 end covers for the terminals PT-2.5 | both ends of every row on the rails | $9.00 |
| `WAGO-221-415` | 9 | Lever connector for 5 wires. Wago 221-415 | XV, XA, XG, JP, JN. Two for the leads of R2, two for the voltmeter | $13.41 |
| `EARTH-STUD-M6` | 1 | Two screws M6 × 25 with 6 nuts and 14 toothed washers | PE, door | $4.00 |
| `GLAND-SET` | 1 | Cable glands: 3 × M20, 3 × M16, 2 × M12, with nuts, and a rubber grommet for a 20 mm hole | walls of the box, first stop button | $11.00 |
| `STANDOFF-M3` | 1 | Set of nylon standoffs M3 with screws and nuts, at least 16 of 10 mm | circuit board 8, U1 2, U6 up to 4 | $8.00 |
| `SCREWS-BOX` | 1 | Screws with nuts and washers: 12 × M4 × 12, 2 × M4 × 20, 1 × M5 × 25 | rails, U2, C1, D1 | $7.00 |
| `XT30-CAP` | 2 of 3 | Cover for the free connector of a motor: cap for an XT30(2+2) plug with male contacts, or self-fusing silicone tape | each drive has two connectors, the free one can carry 48 V | $4.00 |
| `CABLE-4X0.75` | 1 of 2 | Cable with 4 cores, 18 AWG or 0.75 mm² | C03, C04 | $15.00 |
| `WIRE-14AWG-RED` | 1 of 2 | Silicone wire 14 AWG, red, 25 ft (7.6 m). Powerwerx Wire-SIL-14-02-25 | 48 V | $13.70 |
| `WIRE-14AWG-BLACK` | 1 | Silicone wire 14 AWG, black, 25 ft (7.6 m). Powerwerx | 0 V, voltmeter | $11.23 |
| `WIRE-14AWG-GREEN-YELLOW` | 1 | Wire 14 AWG, green or green and yellow, 25 ft (7.6 m). Cerrowire 14 AWG stranded THHN, green | earth | $16.83 |
| `WIRE-20AWG-SET` | 1 | Wire 20 AWG, six colors with 7 m each: black, red, yellow, green, blue, white. Plusivo 20 AWG hook-up wire kit | 0 V, 24 V minus, signals to the measuring terminals | $23.93 |
| `FERRULE-KIT` | 1 | Wire-end ferrules 0.25 to 2.5 mm² with their crimping tool | every stranded wire in a terminal | $28.13 |
| `LUG-KIT` | 1 | Crimp terminals: ring lugs for 14 AWG, 6 × M6, 4 × M8, 3 × M5 and 2 × M3, and insulated blade receptacles 6.3 mm, 4 for 14 AWG and 4 for 20 AWG | C1 (2 × M5), D1 and TH1 (blades), earth of the stand (3 × M6) | $10.55 |
| `SMALL-SET` | 1 | Cable ties, adhesive tie mounts, wire numbers 0 to 9, thin tube for bare resistor legs, double-sided foam tape, insulating tape, masking tape | everywhere | $14.00 |
| **Sum** |  |  |  | **$959.41** |
<!-- end -->

**Why the leg keeps the supply of the rig:** its 15 A are enough for every leg of the robot (the table with the X6), it
is paid for, and one supply less is one less to set right.

### What a substitute must be able to do

Take another part whenever it does all of this. Prices are in US dollars unless another currency stands beside them.

<!-- table: bill-needs -->
| ID | It must | What to know |
| --- | --- | --- |
| `LC1D09BD` | breaks 20 A at 60 V DC with its poles in series; its NC contact is a mirror contact (IEC 60947-4-1); 24 V DC coil of at most 6 W with a suppressor inside | WEG CWB9-11-30C03 ($41 at automationdirect.com) can be K2 beside a Schneider as K1. It has no suppressor: put a P6KE30CA diode across A1 and A2. Siemens 3RT2023-1BB40 also fits. Their terminals carry other numbers |
| `FINDER-55.34-24V` | 4 changeover contacts, 5 A or more, 24 V DC coil | $12.64 at digikey.com |
| `FINDER-55.34-12V` | 4 changeover contacts, 12 V DC coil of 130 to 170 Ω: the watchdog is made for this coil | $16.29 at newark.com. Omron MY4N-GS-R DC12 (165 Ω) also fits, with the socket PYFZ-14-E |
| `FINDER-94.04` | for the relay you chose, two wires per terminal | Zoro sells ten at once. EUR 5.05 at ie.rs-online.com for one |
| `ACS711EX-31A` | works from 3.3 V, 45 mV per A around half the supply voltage, or another scale that you enter | The same price at digikey.com |
| `CAP-4700U-100V` | 4700 µF or more, at least 80 V, ripple current at least 5 A, a flat bottom without a screw: the ring clamp holds it | The likely price is that of ALS31A472DE100 at digikey.com, the high one newark.com. **Not the ALS31:** it is the same capacitor with a threaded stud at its bottom, which does not fit into the ring clamp and has the voltage of minus (maker). The terminals have a thread M5, 10 mm deep, and no screws come with them: those are in SCREWS-LEG |
| `CAP-CLAMP` | for the diameter of your capacitor | $3.80 at mouser.com. It comes without its screw |
| `HS50-22R` | 22 Ω, 50 W on a plate, wirewound |  |
| `HS25-1K` | 1 kΩ, 10 W or more on a plate | The price is that of the 10 Ω type of the same series |
| `FUSE-80V-15A` | blade fuse of the regular size (ATO, FKS), 15 A, for 60 V DC or more. The usual car fuse is made for 32 V and does not break 48 V safely | jameco.com sells it in fives, masterelectronics.com ten at once. 19 × 5 × 20 mm, breaks 1,000 A (maker's data sheet, seen as a search result). Littelfuse 166.7000.5152 is the same size, but its maker ends the series: last deliveries on 30 December 2026 |
| `FUSE-ATO-3A` | blade fuse of the regular size, 3 A, 32 V DC or more. This circuit has 24 V | The usual car fuse |
| `FUSE-HOLDER-ST4` | for blade fuses ATO or FKS, 15 A, 60 V DC, takes 14 AWG | Takes blade fuses by ISO 8820 and DIN 72581-3 (maker), the size of FUSE-80V-15A and FUSE-ATO-3A |
| `PNOZ-S5` | two channels with detection of shorts between them; monitored start; 2 contacts at once and 2 delayed by 0 to 1.5 s, all opening on time by themselves; 24 V DC; EN ISO 13849-1 PL d or better; new, from a dealer who can name its origin | The likely price is the one that octopart.com names (search result). The low one is EUR 354.21 at ie.rs-online.com (EUR 358 at pilz.com), without shipping to America. The high one is zoro.com. Omron G9SE-221-T05 DC24, about $390 at digikey.com, may take its place. **But chapter 12, its pictures and its tests are written for the Pilz.** Read the end of stop_circuit.md before you order another one. **Not from an auction site,** where new ones are offered from $228: nobody can see whether such a relay was used or is a copy. One shop, Farnell in Japan, calls it no longer made, others have more than 60 in stock: ask |
| `XALK178F` | red mushroom on yellow, latches, 2 NC contacts that are forced open (IEC 60947-5-5) |  |
| `LAMP-22-GREEN` | 24 V DC LED, at most 100 mA, for a 22.3 mm hole | The high price is Dayton 30G213 at zoro.com. Schneider XB5AVB3 also fits, about $40 |
| `LAMP-22-RED` | as the green one | The price is that of the green one. The high price is Dayton 30G210 at zoro.com. Schneider XB5AVB4 also fits, $42 at standardelectricsupply.com |
| `TR-E-101-102` | the files in electrical/pcb/order/ | The smallest order that makes sense. Shipping of about $30 and in the United States duty of about $66 come on top (estimated) |
| `BOARD-PLUGS` | the numbers of that table. Plugs of Phoenix Contact do not fit sockets of Cixi Kefa | Sum of the ten at lcsc.com |
| `TR-E-103` | aluminium, 3 to 5 mm thick, flat | For a flat bar of 3/16 × 4 in, 18 in long, which is enough for two. The high price is a sheet of 12 × 12 in at zoro.com |
| `DDR-15G-5` | 18 to 30 V in, 5 V 2 A out, isolated, with short-circuit protection | The same at digikey.com, $20.50 at jameco.com |
| `NF-A8-5V-PWM` | 5 V, speed set by a PWM wire, at most 0.5 A | Not the 3-pin version. The high price is that of the 3-pin one |
| `R-100K-0.1%` | 0.1 %, 0.25 W, 200 V or more |  |
| `GLAND-ADD` | plastic, holds the cable when you pull. M20 for 6 to 12 mm, M16 for 5 to 10 mm | Single glands cost $1.14 to $1.36 at digikey.com |
| `SCREWS-LEG` | steel, zinc plated | Compare the holes of R1 to R4 and TH1 before you order |
| `XT60-F` | female contacts: the side that carries voltage must be the one you cannot touch | The page is that of the male type. The female one is Jameco's number 2338287, its price was not seen. $0.76 at comet.bg |
| `XT60-M` | male contacts | EUR 0.90 there, $0.79 at jameco.com |
| `XT30-2P2-F` | fits the socket on the drive, as the plug of the rig's motor lead does | $0.35 at lcsc.com. The type is read from the maker's pictures. Try one in the drive before you solder the others |
| `XT30-CAP` | covers all contacts, stays on when the leg moves |  |
| `M12-SOCKET-5F` | M12 A-coded, female, 5 poles | $21.06 at digikey.com, $25.43 at mouser.com, EUR 16.26 at nexxconn.com |
| `M12-LEAD-2M` | CANopen or DeviceNet cable, 120 Ω, M12 A-coded male, 5 poles | Lapp 22260789 is the same kind, EUR 24.36 at lapp.com |
| `CABLE-4X0.75` | 4 cores of 0.5 to 1 mm² in one jacket, none of them green-yellow, outside 6 to 9 mm, 4 m | Cores with numbers instead of colors: 1 is brown, 2 blue, 3 black, 4 grey |
| `WIRE-14AWG-RED` | 2 mm², fine strands, 105 °C or more, 100 V or more |  |
| `WIRE-16AWG-SET` | 1.3 mm², at least 200 strands, 180 °C or more, 100 V or more | No price in dollars was seen for this size. 25 ft of each cost $35.58 at ebay.com |
| `WIRE-18AWG-YELLOW` | 0.75 mm², stranded, 60 V or more, at least 12 m |  |
| `WIRE-24AWG-SET` | 0.2 mm², at least 40 strands, silicone: white and blue bend with the joints of the leg. Black, blue, brown, green, grey, orange and white, 2 m each | Which ten colors it has was not seen: ask. Jameco UL-1007-10CS ($12.95) has the right colors, but PVC: for the box only |
| `SLEEVE-12` | PET braid that stretches, 10 to 12 mm, at least 3 m |  |
| `SMALL-LEG` | for 125 °C, 300 V or more |  |
<!-- end -->

**The clamp comes from the rig.** If you have to buy one for the leg: it must block current back into the supply, begin
to burn at most 2.5 V above the supply, work from 40 to 55 V without any signal, and burn at least 550 W for 0.3 s, or
970 W for a leg with an X6. The SureStep STP-DRVA-RC-050A, a way out for the rig, burns 250 W at 50 V: enough for one
motor, not for a leg. [The rig's page](rig/README.md#if-the-clamp-cannot-be-bought) names other sources for the right
one.

### Tools for the leg's box

They are not in the sums above. All other tools are there from the rig.

<!-- table: bill-tools -->
| Tool | In the list | What for | It must | Likely |
| --- | --- | --- | --- | --- |
| Lab supply with two outputs, 0 to 30 V, whose current limit can be set to 0.1 A | `LAB-SUPPLY-2X30V` | test of the circuit board before it goes into the box. None of the rig's supplies can do it: the adapter has no limit to set, and the 48 V supply must stay away from this test | two outputs that work at the same time and are not joined, 0 to 30 V, 0.1 A to 1 A | $209.95 |
| Soldering iron with a chisel tip of 3 to 4 mm, solder, heat-shrink blower or hot-air gun | `SOLDERING-IRON` | plugs of the drives, XT60 plugs, resistors, current sensor | 60 W or more: 14 AWG wire carries much heat away | $45.00 |
| Thermometer with a probe, 0 to 100 °C | `THERMOMETER` | test of the thermal switch | a tip that can be pressed onto a plate. Many meters have one | $12.00 |
<!-- end -->

### What can move into the robot later

The box stays beside the stand until all four legs are tested. After that its parts are free. Which of them the robot
can use:

<!-- table: bill-later -->
| ID | What | Can it move into the robot? |
| --- | --- | --- |
| `PSU-60V-15A` | Bench supply 0 to 60 V, 0 to 15 A, 900 W | Perhaps, on the ground, for work on a cable. Its 720 W are enough to stand and to walk (150 to 280 W, assumed in the design record), but not for all twelve drives at their torque limits at once (1,184 W, calculated). It would take the place of TETHER-48V in the list `robot` |
| `ADAPTER-24V-60W` | Desktop adapter 24 V DC, 2.5 A | No. The robot makes its 24 V from 48 V, with DCDC-24V-ISOLATED |
| `POWER-STRIP-SWITCH` | Power strip with one switch for all outlets, surge protection and earth | No. The robot has no voltage of the wall outlet on board |
| `ODRIVE-REGEN-CLAMP` | Regen clamp with screw terminals and its 2 Ω 50 W resistor | Perhaps. It is the first candidate, but the current of twelve drives through it is not tested |
| `LC1D09BD` | Contactor, 3 poles, 24 V DC coil, 1 NO + 1 NC | No. It is made for 20 A at 48 to 75 V DC (maker's catalog, from a search summary), and twelve drives take up to 37 A. The contactor in the robot's list (CONTACTOR-48V) has one auxiliary contact, and the circuit of this box watches two at each contactor |
| `CAP-4700U-100V` | Capacitor 4700 µF, 100 V, 36 × 82 mm, screw terminals | Yes. The robot needs capacitors on its 48 V as well, and this one can be the first |
| `FUSE-HOLDER-ST4` | Fuse terminal for blade fuses, DIN rail | Yes. The fuses of the legs can sit in the same holders there |
| `PNOZ-S5` | Safety relay with two contacts that open at once and two that open after a delay you set | Yes. The robot needs exactly these functions, with the delay at 1.5 s |
| `XALK178F` | Emergency-stop button in a yellow box, turn to release, 2 NC | No. This is a button in a box for a table, and the robot's back needs one for a panel: ESTOP-22MM. Both buttons stay with the stand for the other legs |
| `XB5AA31` | Push button, green, 22 mm, 1 NO | Yes. START sits in a hole of 22 mm there too |
| `TR-E-101-102` | Circuit board with controller and supervisor: one order of five bare boards, two of them fitted | Yes. The robot has the same board. The spare one of this order can go there first |
| `TEENSY-4.1` | Teensy 4.1 with pins fitted | Yes, with the board |
| `DDR-15G-5` | Converter 24 V to 5 V, 3 A, DIN rail | Yes. The Teensy gets its 5 V from 24 V there too |
| `BOX-500X400X200` | Steel wall box 500 × 400 × 200 mm (20 × 16 × 8 in) with mounting plate | No. It is a steel box, too large for the trunk. It stays with the stand |
| `XT60-F` | XT60 socket for a cable, with cap | Perhaps. The plug between trunk and leg has to lock, and this one does not |
| `M12-SOCKET-5F` | M12 socket for the wall, 5 contacts, A-coded, with wires | Yes. The robot has one like it for each leg |
| `M12-LEAD-2M` | CAN cable 2 m, molded M12 plug, other end open, shielded | Yes, with the leg. It is cut shorter then |
| `WIRE-20AWG-SET` | Wire 20 AWG, six colors with 7 m each: black, red, yellow, green, blue, white | Yes, what is left of it |
| `FERRULE-KIT` | Wire-end ferrules 0.25 to 2.5 mm² with their crimping tool | Yes. It is a tool for every box that follows |
<!-- end -->

## Change something

1. Change `wiring.yaml`, `boards.yaml`, `tests.yaml`, `bill.yaml` or `calc.py`. Never change a drawing or a table by
   hand.
2. From the root of the repository:

   ```bash
   python -m electrical.check                # every check, the failure model and the simulations, some minutes
   python -m electrical.generate --full      # draw all pictures, write all tables, some minutes
   python -m pytest electrical               # all tests
   ```

3. After a change of `wiring.yaml`, of a terminal in `boards.yaml` or of the program in `stop_model.py` also run these
   two. The first one tries every short on the circuit board against a stop, and takes 10 to 40 minutes. The second one
   writes the tables of the rig's page that name wires of the leg.

   ```bash
   python -m electrical.pcb.shorts --stop
   python -m electrical.rig.generate
   ```

4. After a change of `bill.yaml`:

   ```bash
   python -m parts.steps                     # the costs in docs/steps.md
   ```

The checks need Python with `pyyaml`. Drawing and the tests also need `numpy`. The simulations need ngspice (`apt-get
install ngspice`). Without it `check` leaves them out and says so.

What `check` looks at: every terminal exists and has the wires it can take, both halves of the board match their
circuit, each signal reaches the Teensy pin of `robot.yaml`, no more than 3.3 V reaches the Teensy, only the two wires
with a second skin have 48 V before START, every wire is protected by a fuse and stays cool, a leg with an X6 stays
inside every rating, voltage drop, 0 V and earth, CAN ends, colors, places in the box and in its walls, wire and pieces
in the bill, the values in the test tables.

**Numbers of wires:** below 700 a number means the same wire here and in the rig. The rig's own wires start at 700.

## What is still open

| Open | Why it matters | How it gets settled |
| --- | --- | --- |
| The circuit board TR-E-101-102 | without it the box cannot be finished | designed, not ordered and never tried. [`pcb/README.md`](pcb/README.md) says how to order it and how to test it before it goes into the box |
| Type and contacts of the plug on the drives | it was read from the maker's 3D models only | the first drive on the motor rig shows it. [`can.md`](can.md#the-plug-on-the-drives) says what to measure |
| Whether a drive joins its two connectors inside | one of them stays open and is live if they are joined | measure on the first drive, always cover the free one |
| Terminals, switches and lamps of the stop relay, terminal numbers of the relay sockets, print on the load-cell amplifier | written from memory or from search summaries, because the makers' own pages could not be opened | compare with the leaflet and the part in your hand before you wire it. Part E of chapter 12 finds a wrong setting before a drive gets power |
| How long the contactors last | their maker allows 20 A at 48 V DC for a resistive load. Drives are not one, and nobody has tried | look at the contacts after the first hundred stops |
| How warm the box and the resistors get | estimated only | measure in the first long test |
| What the clamp does when it gets too hot | not found in its data sheet | the over-voltage trip works without it |
| Whether the clamp burns what three braking drives give back | calculated only. `stops` and `stumble` watch the bus voltage and end when it rises by more than 3 V | [the first braking](../docs/guide/12-wire-the-leg.md#f3-the-first-braking-with-this-box) with one motor and the steel disc, then the voltage at the first fast motions |
| How often the harness may bend at the joints | silicone wire stands it for long, but nobody has counted for this leg | look at it after the first hour, then every ten hours |
