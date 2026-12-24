# Interface of the head's electrics

What the people who design the skeleton, the skin, the stand and the programs need to know: plugs, boards with their
holes, cables, servo numbers. Version 7, 24 Dec 2026. Nothing here is built, bought or measured. Lengths are in
millimeters. "x, y, z" are the robot's axes: x to the front, y to its left, z up, measured as in
[robot/expression.yaml](../../robot/expression.yaml).

If a number does not suit you, say so in your own INTERFACE.md. Fixed are only the lines marked **fixed**.

**New in version 7: the body is designed next, the head is built after the robot walks** (decision D82). What the body
needs from the head's electrics is final: the port with its currents ([section 2](#2-plugs)), the two cables that go
through it with their slack ([section 6](#6-cables)) and what they weigh ([section 8](#8-what-it-weighs)). Until the
head is there nothing is plugged in at the neck: the contacts of the robot's socket are covered, contact 10 stays open,
and the robot's computer finds no `trike-neck`. Weight, room and the block that stands in for the head are in section 5
of the [skeleton's interface](../../cad/head/INTERFACE.md). Plugs, boards, holes and servo numbers are those of
version 6.

New in version 6: the horns of the lids have to sit within 30° of the middle, as the skeleton's
[ASSEMBLY.md](../../cad/head/ASSEMBLY.md) already asks. By that the firmware tells the left lid from the right one.
And section 3 names only servos that fit into the skeleton and with which the firmware passes all its tests. No longer
there: an XC430 for the turn, an XL330-M288 for a lid (too slow to blink), an XL330-M077 for the jaw (too weak for its
spring).

New in version 5: words only. What was open between skeleton and electrics is settled in version 4 of the
[skeleton's interface](../../cad/head/INTERFACE.md): range of lids and brows, the nose-down stop at 30°, the hole for
the red lamp, the way of the cables. Plugs, boards, holes and servo numbers are those of version 4.

**While the head has power and is open, keep your hands out of it.** Skull and neck pinch with up to 160 N
([docs/expression.md](../../docs/expression.md), "Where it pinches"). Press STOP before you reach in.

## 1. The two boards

Both boards come fitted from a board maker, in one order. Nobody solders.

| | Head board, TR-H-703 | Stand board, TR-H-713 |
| --- | --- | --- |
| Place | in the skull: x 298 to 378, y −25 to 25, lower face z 130, parts up | in the stand, on its long edge at the left cheek |
| Outline | 80 along x, 50 along y, 1.2 thick | 100 × 70, 1.2 thick |
| Holes | four of 3.2 (M3), 4 from each edge: 72 × 42 | four of 3.2 (M3), 4 from each edge: 92 × 62 |
| Height above the board | 18 in the strip y −8 to 8 from x 330 to the front (USB plug), 15 over the rest of the controller (y −12 to 12), 11 elsewhere | 26 (relay, fuses with their holders) |
| Below the board | keep 4 free, no metal | keep 5 free, no metal |
| Beside the plugs | keep 14 free in front of an edge with plugs, for housing and bend (estimated) | keep 25 free at the port, 40 at the round plug |
| Mass with its parts (calculated from the parts list) | 29 g, with its controller 35 g | 54 g |
| Heat (estimated) | 1 W typical, 3 W for some seconds | 2 W |
| Must be reachable without taking it out | the button SET, the lamps, the USB plug | the fuses |
| Must be seen from outside | the eyes are enough | **the red lamp SERVO POWER**: the daily test needs it. The stand has a hole for it in the right cheek |

Edges of the head board, seen from above with the nose at the top:

| Edge | Plugs, from the front to the back or from left to right |
| --- | --- |
| front (x 378) | PORT, MIDDLE, PITCH 12V. The USB plug lies above MIDDLE and ends at x 353 |
| left (y 25) | EYE LEFT, LEFT, LIGHTS, QT |
| right (y −25) | EYE RIGHT, RIGHT, SPARE, TOUCH. TOUCH looks 0.5 over the edge |
| back (x 298) | none. The button SET, the lamps and the microphone are near this edge, on top |

What one has to reach or see on the head board, as x, y of the robot: button SET (309.6, 21.4); lamps at x 315.4, y 23.1
(12 V behind STOP, red), 20.8 (5 V for the servos, red) and 18.5 (5 V for eyes and lights, green); opening of the
microphone (304, 14.1).

Places on the stand board ([picture](pictures/TR-H-713-front.png)), from its upper left corner with the printed words
upright, x to the right, y down:

| What | Where |
| --- | --- |
| Round plug 12V IN | left edge, y 52 |
| Port for the stand cable | right edge, y 20 to 43 |
| Screws for STOP 1, STOP 2, START | x 28, 46, 64 at the upper edge, wires go in from there |
| Fuses F1 (servos), F2 (eyes) | (22, 39), (44, 39), to be pulled away from the board |
| Lamps | "12 V" green (10, 63.4), "SERVO POWER" red (80, 12), "5 V EYES" green (80, 66.4) |
| Test points | TP1 SAFE_12V (26, 45.4), TP2 FUSED_12V (25, 30), TP3 SERVO_12V (79, 25), TP4 ON_5V (82, 43.6), TP5 0V (48, 48) |

## 2. Plugs

All plugs of the head board lie flat and look outward.

| Name | Board | Plug on the board | What goes in | Contacts |
| --- | --- | --- | --- | --- |
| PORT | head | JST PHD, 2 × 4 contacts (S8B-PHDSS) | neck cable TR-H-701 | 1, 2 SERVO_12V; 3, 4 0V_SERVO; 5 ON_5V; 6, 7 0V; 8 SPARE_1 |
| PORT | stand | Molex Micro-Fit 3.0, 2 × 6 (43045-1200) | stand cable TR-H-711 | the robot's port, below |
| LEFT, MIDDLE, RIGHT, SPARE | head | JST EH, 3 contacts (S3B-EH) | the servo's own cable | 1 0V, 2 SERVO_5V, 3 DATA |
| PITCH 12V | head | Molex 5268-03A, 3 contacts | pitch cable TR-H-707: Molex here, JST at the servo | 1 0V, 2 SERVO_12V, 3 DATA |
| EYE LEFT, EYE RIGHT | head | JST PH, 8 contacts (S8B-PH-K) | eye cable TR-H-706 | as on the display: 1 3V3 (its VCC), 2 0V, DIN, CLK, CS, DC, RESET, LIGHT (its BL) |
| LIGHTS | head | screw terminal, 3 poles | three wires of the strip | 5V, DATA, 0V |
| TOUCH | head | JST XH, 6 contacts (S6B-XH-A) | touch cable TR-H-710 | PAD1 to PAD5, SHIELD |
| QT | head | JST SH, 4 contacts (Qwiic, STEMMA QT) | later sensors | 0V, 3V3, SDA, SCL |
| USB | head | micro-USB socket of the controller | USB cable TR-H-702 | |
| 12V IN | stand | round plug 5.5 / 2.5, middle is plus | the desk supply | |
| STOP 1, STOP 2, START | stand | screw terminals | two wires for each contact of the buttons | |

**Fixed: the port.** Contacts 1 to 12 as in `ports.connector.pins` of `robot/expression.yaml`: 1, 2 SERVO_12V; 3, 4
0V_SERVO; 5, 6 ON_5V; 7, 8 0V; 9 ON_12V (not used in the head, no wire); 10 to 12 spare. Below the port hangs the plug
43020-1200 (pins inside), because the robot's cable ends in the socket 43025-1200. What the head takes there is
calculated, and the firmware keeps the servos inside it:

<!-- made by pages.py: port -->
| Rail | The head takes at most | The robot gives | Capacitors in the head | At a stop it |
| --- | --- | --- | --- | --- |
| `SERVO_12V` | 3.78 A | 5.5 A, behind a fuse of 7.5 A | 10 µF, and 120 µF behind the head's own switch | goes |
| `ON_5V` | 0.95 A | 2 A, behind a fuse of 4 A | 10 µF, and what controller, eyes and lights bring along | stays |
<!-- end: port -->

These are the worst cases: a low supply, a warm converter, and all servos pushing. "Power and the stop" in
[docs/expression.md](../../docs/expression.md) adds up the limits of the single servos at 12 V instead and comes to
nearly the same. Plan the body with what the robot gives.

**Fixed: 12 V never gets near a small servo.** Every servo has the same plug, and 12 V destroys the 5 V servos. So the
12 V plug on the board has another shape: the ordinary servo cable does not fit there. The free socket of the pitch
servo gets a blind plug (an empty JST housing EHR-3).

**Fixed: contact 10 of the port (SPARE_1) tells the head where it is.** The stand joins it to 0 V through 10 kΩ. On the
robot it is open. A broken wire or a short looks like "robot", and there the head waits for the computer.

**`0V_SERVO` and `0V` meet on the head board**, at the plug PORT.

## 3. Servos

Every new servo answers to number 1. No joint has number 1, so a servo that nobody has set up can never move a joint.
The head board sets the numbers itself, one servo after the other, without another tool.

| Number | Joint | Servo | Rail | Plug on the board | Positive angle |
| ---: | --- | --- | --- | --- | --- |
| 11 | `neck_pitch` | XC430-W240-T | SERVO_12V | PITCH 12V | nose down |
| 12 | `neck_yaw` | XC330-M288-T | SERVO_5V | MIDDLE | looks to its left |
| 13 | `neck_roll` | XC330-M288-T | SERVO_5V | MIDDLE | tips to its right |
| 14 | `jaw` | XL330-M288-T | SERVO_5V | MIDDLE | opens |
| 15 | `left_lid` | XL330-M077-T | SERVO_5V | LEFT | closes |
| 16 | `right_lid` | XL330-M077-T | SERVO_5V | RIGHT | closes |
| 17 | `left_brow` | XL330-M288-T | SERVO_5V | LEFT | front end up |
| 18 | `right_brow` | XL330-M288-T | SERVO_5V | RIGHT | front end up |
| 19, 20 | later: `left_frill`, `right_frill` | XL330-M288-T | SERVO_5V | SPARE | forward |

- Every servo has two equal sockets, so the servos of a chain may follow each other in any order. LEFT, MIDDLE, RIGHT
  and SPARE are one chain on the board: a servo may also hang on another of these four. Ready-made cables are 180 long
  (they come with the servo) or 240 (bag of ten).
- **You may choose another servo** in `cad/head/drive.yaml`, any that the table below names for the joint. The M077
  turns three times as fast as the M288 and is less than half as strong. Only this one is quick enough for the lids. It
  would do for the brows too, and push a finger with a third of the force. An XL330-M288 for turn and tilt makes the
  head cheaper, but only for a life on the desk and with loose brakes: the robot leans, and there the turn needs more
  than it can give.
- **Mount the horn so that the servo stands in the middle of its turn (its mark, 180°) when the joint is at 0°**, give
  or take 30°. The firmware finds the exact angle itself at the hard stops. The jaw goes to one side only: it may have
  its horn anywhere, as long as the servo stays between 10° and 350° from stop to stop. The lids may not: they have no
  clutch, so a lid that is more than 45° off counts as the servo of the other eye, and the head does not wake.
- After every start the firmware drives each joint slowly and with little force against one hard stop, the first time
  against both. So every joint needs a stop at both ends that takes this a hundred thousand times, with the torque
  "while it holds or moves slowly" of the table below and with 120°/s at most. A blow can bring the clutch torque to it.
- **At its lower stop (`neck_pitch` 30°) the chin must not touch anything while the mouth is shut**, because the
  firmware feels for that stop. The jaw is shut then, the lids are shut, tilt and turn may stand anywhere. The skeleton
  keeps to this, a skin has to do so too.
- After a blow that may have made a clutch slip, a joint stays where it is until somebody presses STOP and START or
  a program asks for it. The head never looks for its stops by itself, because it passes all places that pinch.
- Servo cables are thin and not made for endless bending. Keep every moving loop at a radius of 15 or more.
- **Room for the later frill servos** is the skeleton's (its INTERFACE.md, section 2). Here the plug SPARE and the
  numbers 19 and 20 are free for them. The 5 V converter has no room for two more at full force: the firmware would
  then share its 4.5 A among nine small servos instead of seven.

### How strong each joint gets

The firmware limits the force of every servo, whatever holds the joint. Give a clutch at least 1.25 times the first
number, then a servo can never make it slip, and a slow push makes the servo give way before the clutch does. All
numbers are calculated for the servo's horn. With levers the joint gets this times the turn of the servo per turn of
the joint.

<!-- made by pages.py: forces -->
| Joint | Servo | Its current at most | N·m while it moves fast | while it holds or moves slowly | while it holds on the robot | after it was held |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| `neck_pitch` | XC430-W240 | cannot be limited | 1.2 | 0.66 | 0.96 | 0.3 |
| `neck_yaw` | XC330-M288 | 1.5 A | 0.75 | 0.49 | 0.75 | 0.19 |
|  | or XL330-M288 | 1.2 A | 0.4 | 0.26 | 0.4 | 0.1 |
| `neck_roll` | XC330-M288 | 1.2 A | 0.55 | 0.25 | 0.44 | 0.14 |
|  | or XL330-M288 | 1.2 A | 0.4 | 0.18 | 0.32 | 0.1 |
| `jaw` | XL330-M288 | 0.72 A | 0.2 | 0.11 | 0.11 | 0.05 |
| `left_lid`, `right_lid` | XL330-M077 | 0.6 A | 0.1 | 0.045 | 0.045 | 0.025 |
| `left_brow`, `right_brow` | XL330-M288 | 0.5 A | 0.2 | 0.09 | 0.09 | 0.05 |
|  | or XL330-M077 | 0.5 A | 0.07 | 0.032 | 0.032 | 0.018 |
<!-- end: forces -->

At the edge of a lid (21 from its axis, without levers) that is 4.8 N for a tenth of a second and then 1.2 N. At the
front end of a brow (53 from its axis, 0.72 servo degrees per degree) it is 2.7 N and then 0.7 N, with an M077 1 N and
0.2 N.

**The sum on 5 V.** The limits of the seven small servos add up to 5.6 A, the converter gives 5 A. So the firmware
shares 4.5 A among them: if all want force at the same time, each gets a little less. The plug MIDDLE carries the most:
up to 3.55 A for less than 0.05 s, then at most 1.6 A.

### What the firmware needs from the skeleton

For every joint: how many degrees the servo turns for each degree of the joint, in which direction, and, where a rod or
a lever makes this uneven, a table. It stands in [cad/head/drive.yaml](../../cad/head/drive.yaml), and the firmware is
generated from it:

```yaml
schema: triceratops.head-drive/v1
joints:
  # Degrees of the servo from its middle position, counterclockwise positive when one looks at the horn
  neck_pitch: {ratio: -1.0, clutch_nm: 1.5}  # servo degrees per joint degree. Negative: turns the other way
  neck_yaw: {servo: XC330-M288-T, ratio: 1.0, home: low}    # home: the stop where it looks for its angle
  left_lid: {servo: XL330-M077-T, table: [[0, 0], [60, -55], [122, -118]]}      # [joint degrees, servo degrees]
```

- Without `servo` and `home` the firmware's own choice counts ([head.yaml](../../firmware/head/head.yaml)).
  `neck_pitch` always looks for its upper value, nose down.
- Ranges, stops and speeds of the joints come from `robot/expression.yaml`, nowhere else. If a stop is drawn somewhere
  else than that file says, the joint does not find it, and the head says so with its eyes.
- After a change run `python3 -m firmware.head.generate`. It refuses what cannot work: a servo that is too slow, a force
  that makes a clutch slip, a table that turns back. Then a new file for the controller has to be built.

## 4. Eyes

| | |
| --- | --- |
| Display | Waveshare 1.28inch LCD Module, one per eye. 240 × 240 dots, picture 32.4 round, board 40.4 × 37.5 (maker). Positions of its holes: not verified, take them from the maker's drawing or clamp the edge |
| Plug on it | JST PH, 8 contacts, on its back. Keep 12 free behind the board for plug and bend (estimated) |
| Cable | TR-H-706, 200 long, ready-made. At most 250: the picture data run at 37.5 MHz. **Contact 1 has to meet contact 1**: [README.md](README.md) shows how to tell |
| Which way up | any, in steps of 90°: a line in the firmware's settings turns the picture |
| Picture | what one sees through the skeleton's half ball: a circle of 26 of the display, 1.5 times as large. The whole eye is painted inside it, the rest is dark brown |
| Highlights | the firmware draws two window lights that stay where they are while the pupil moves. The half ball adds a real one |

## 5. Ear, touch, lights

| | |
| --- | --- |
| Microphone | sits on the head board, opening on the upper face. It needs no hole of its own: neck and mouth are open. It gives a loudness, no recording |
| Touch pads | copper foil with glue that conducts, at least 30 × 30, inside the skin, at most 3 of nylon in front of it. PAD1 snout, PAD2 brow, PAD3 left cheek, PAD4 right cheek, PAD5 spare. One wire each, at most 300 long, 10 away from the lights' data wire and from servo cables. The bare end of the wire lies under the foil, nothing is soldered |
| Frill lights | 24 lights WS2812B in one row, 5 V, 30 to a meter, so 800 long and 10 wide; 60 to a meter for a shorter edge. First light at the left lower end of the frill. Three wires to LIGHTS, at most 400 long. The firmware keeps them below 0.8 A together |

## 6. Cables

| Part | From, to | Length | Wires |
| --- | --- | --- | --- |
| TR-H-701 neck cable | plug 43020-1200 below the port, PORT on the head board (housing PHDR-08VS) | 350 | 8 × 22 AWG: contacts 1 to 5, 7, 8 and 10 of the port to 1 to 5, 6, 7 and 8 |
| TR-H-702 USB cable | USB-C socket below the port, micro-USB plug at the controller | 300 to 500 | ready-made |
| TR-H-706 eye cables, two | display, head board. JST PH housings at both ends, contact 1 to contact 1 | 200 | ready-made, 8 × 26 AWG |
| TR-H-707 pitch cable | PITCH 12V (Molex 50-37-5033), servo (JST EHR-3), one to one | 350 | 3 × 22 AWG |
| TR-H-710 touch cable | TOUCH (JST XHP-6), open ends at the pads | 250 | ready-made, 6 × 26 AWG |
| servo cables | see section 3 | 180 | come with the servos |
| TR-H-711 stand cable | PORT on the stand board, the stand's port. Housings 43025-1200 at both ends, one to one | 400 | 9 × 20 AWG: contacts 1 to 8 and 10 |
| TR-H-712 USB cable of the stand | hub (USB-A), the socket below the stand's port (USB-C plug) | 500 | ready-made |

- **One cable shop makes 701, 707 and 711 in one order, tested**, from [order/cables.pdf](order/cables.pdf). Nobody
  crimps, and nobody puts a contact into a housing by hand.
- **Through the tube of 16 (45 long) all of them pass with their plugs on**, one after the other: first the servo
  cables (housing 10 × 6), then USB (micro plug, about 11 × 8), last the neck cable (housing PHDR-08VS, about 10 × 7).
  The wires that lie there at the end fill a quarter of the tube (calculated, sizes of the housings estimated).
- **350 is long enough:** along the drawn neck the neck cable needs about 280 and the pitch cable about 270, bends and
  plugs included (added up from the drawing). What is left over lies in the skull or below the port, never between the
  two ties of the neck: there it has to be 106. Each length is one number in [parts.yaml](parts.yaml).
- **Slack for the breakaway (160) belongs to the robot's and the stand's cables, not to the head's.** The head's two
  cables are clamped at the skeleton's post, above the plane where the foot lets go. When the head breaks off it pulls
  its two plugs and 160 of cable out through the opening of the port (36 × 26).

## 7. Stand

| | |
| --- | --- |
| Supply | 12 V desk supply, 60 W or more, round plug 5.5 / 2.5 with plus in the middle, with its own mains cord. It stays outside the stand |
| STOP | IDEC YW1B-V4E02R: red mushroom of 40, hole of 22.3, two contacts that open, turn to release. Keep 60 free behind the panel (estimated) |
| START | IDEC YW1B-M1E10G: green, hole of 22.3, one contact that closes. Keep 50 free behind the panel (estimated) |
| Voice | Seeed ReSpeaker Lite (35 × 86) and loudspeaker Dayton Audio DMA45-4, as in `expression.yaml`. USB to the hub |
| Hub | a small ready-made USB hub, at most 100 × 40 × 20, so that one cable goes to the laptop |

- STOP takes the power from all servos without any software and leaves eyes, lights and controller on. Only START brings
  it back, never the release of STOP and never the return of the mains.
- The stand holds the same port as the robot: four M5 at 60 × 50, opening 36 × 26, and the socket 43025-1200.

## 8. What it weighs

Everything of this folder that goes along on the robot: 115 g, calculated part by part in [README.md](README.md). Board
with controller 35, neck cable 17, USB cable 12, pitch cable 6, two eye cables 10, touch cable and foil 6, frill lights
12, cables of the servos about 17. Displays, servos and half balls are in the skeleton's list. The stand's share, 657 g
with the supply, never goes onto the robot.

## 9. Commands and states for the programs

One file describes them: [firmware/head/link.yaml](../../firmware/head/link.yaml). The C++ and the Python side and the
document [LINK.md](../../firmware/head/LINK.md) are generated from it. [firmware/head](../../firmware/head/README.md)
says what the head does by itself and how to flash it.
