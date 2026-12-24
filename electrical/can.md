# CAN

The Teensy talks to the drives over CAN at 1 Mbit/s. At that speed the shape of the line matters: **one line from end to
end, 120 Ω at both ends, no branches.**

![The CAN lines of leg and robot: each one a single line from the circuit board to its last drive, with an end resistor at both ends](../docs/guide/images/wiring/can-lines.svg)

## The line

- **Order on the leg:** box, roll, pitch, flexion.
- **From drive to drive.** The cable goes into a plug and on to the next one. Two wires meet in the CANH contact, two in
  CANL. A drive hangs on the line only with the few centimeters inside its own housing.
- **Longest branch:** 0.3 m at 1 Mbit/s (ISO 11898-2, from memory). Our plugs have about 0.04 m. The whole line may be
  25 m long and has less than 4 m.
- **Unplug a drive** and the line stays whole, because the joint sits in the plug and not in the drive. Only if you pull
  the last plug does the end resistor go with it.

## The two ends

| End | Where | How |
| --- | --- | --- |
| first | the circuit board in the box, line CAN0 | S101: the switch beside the digit 0 is on |
| last | plug of the last drive, P19 at the flexion drive | 120 Ω resistor between CANH and CANL, under shrink tube |

**Test with a multimeter, power off:** CANH to CANL shows 57 to 66 Ω, because the end on the circuit board has 119 to
137 Ω together with its fuse. 120 Ω or more means that one end is missing, about 40 Ω that there is one too many, 0 Ω a
short circuit. With power on and nobody talking, both wires stand at about 2.5 V against 0 V.

The manual of the drives says nothing about a resistor inside. If the meter shows 60 Ω without a drive and about 40 Ω
with one, the drive has its own: then take the resistor out of its plug.

## Wires and contacts

| M12 contact | Signal | In the bought lead | In our plugs |
| --- | --- | --- | --- |
| 1 | shield | bare | ends at the box, cut off at the drive |
| 2 | V+ | red | not used, cut off and covered |
| 3 | V− | black | not used, cut off and covered |
| 4 | CANH | white | CANH |
| 5 | CANL | blue | CANL |

This is the usual order for CANopen and DeviceNet. The colors are from memory: measure from the pin of the plug to each
core before you cut anything off.

- **Cable:** a twisted pair with 120 Ω. The bought M12 lead is made for it. In the leg, twist two silicone wires of 24
  AWG with about one turn per 2 cm.
- **Shield:** joined with 0 V at the box only, through contact 1. Joined at both ends it would carry part of the drives'
  current.
- **No separate 0 V wire** in the CAN lead. The drives have their 0 V on the power plug, and both meet at the star
  block. The difference stays below 1 V.

## Protection of the Teensy

The transceivers U111 to U113 on the circuit board stand between the lines and the Teensy. Their bus contacts stand ±70
V (maker), so a CAN wire that touches the 48 V contact beside it in the plug costs a fault message and not the
electronics. [What else the terminals survive](pcb/README.md#what-each-terminal-survives) stands with the board. Common
boards with an SN65HVD230 stand only 16 V. **Do not use one.**

An isolated transceiver is not needed here, because the drives and the box share one 0 V.

## How full the line is

One command and one answer for each drive, 500 times a second.

<!-- table: can-load -->
| Drives on one bus | Load at 500 Hz, short frames | Longest frames |
| --- | --- | --- |
| 1 | 11 % | 14 % |
| 2 | 22 % | 27 % |
| 3 | 33 % | 40 % |
| 4 | 44 % | 54 % |
<!-- end -->

The robot has three lines with four drives each.

## The plug on the drives

One plug carries power and CAN. In the maker's 3D models it looks like an Amass XT30(2+2). Nobody has seen it on a real
drive yet.

![Which contact is which, seen from outside: on the drive VCC lies at the flat end, GND at the end with the cut corners, and beside GND the two small contacts CANH and CANL. On an X6 all of it is turned half a turn](../docs/guide/images/wiring/plugs.svg)

**Before you buy more than three plugs,** compare the first drive:

| Measure | XT30(2+2) | If it differs |
| --- | --- | --- |
| Two thick pins | 2.0 mm across, 5.0 mm between their middles | 3.5 mm pins, 7.2 mm apart: that is an XT60 |
| Two thin pins beside the end with the cut corners | about 2 mm apart | no thin pins: the drive has a separate small CAN plug. Look at the drive's sheet for its type |
| Outside of the body | about 13.9 × 5.1 mm, without the part with the thin pins | another type |
| A plug from your order | slides on until it stops, sits firmly | send it back |

If the type is another one, only the plug of the rig's motor lead and P17 to P19 on the leg change. The box stays as it
is.

**Each drive has two of these connectors on opposite sides.** They are probably joined inside. Measure on the unplugged
drive from VCC to VCC and from CANH to CANH. If they are joined, the free one carries 48 V as soon as the other is
plugged in: cover it, always. A harness that runs through the drives, in on one side and out on the other, would then be
possible too. It would save half of the solder joints, but one unplugged drive would switch off all drives behind it. We
do not plan with it before somebody has measured.
