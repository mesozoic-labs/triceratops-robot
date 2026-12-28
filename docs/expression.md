# Expression: a robot that shows a mood

This robot should do more than walk. It should tilt its head at a stranger, bow, flinch at a noise and fall asleep.
This page says what it can express, what is decided, and how much room, mass, power and plugs are kept for it. It also
shows how you add something of your own.

**Status: a promise to keep room.** Of all this only the head is drawn so far: neck, skull, jaw, eyes and brows stand
in [`cad/head`](../cad/head/README.md), its skin is still missing. Nothing is built, bought or measured, and nothing is
approved for purchase. The numbers are calculated or simulated with the robot's training model, taken from makers and
shops, or estimated. The text says which. Programs read the same numbers from
[`robot/expression.yaml`](../robot/expression.yaml).

![Twelve poses of the robot, each with a close-up of its face](images/expression/poses.jpg)

*Twelve poses, rendered. Each one stays inside the software limits of the legs. The skin comes from the project's
model of the living animal: the robot has none yet. The face is an older one, too, without brows. The new one gets
larger eyes, shorter horns and brows that move (D78).*

## In short

- **The legs already speak.** With all feet on the floor the body rises, sinks, leans, bows, looks up, turns and
  breathes. No leg part has to change for it.
- **Ten joints come on top:** three in the neck, the jaw, two eyelids, two brows, two in the tail. Small servos move
  them.
- **Head, tail and back each get one port:** four screws, one plug with twelve contacts, one USB cable. Whoever
  designs another head needs nothing else from the robot.
- **A stop takes the power of neck, jaw, eyelids and tail at once.** The legs keep theirs for one to two seconds more
  and sit down. Eyes, light and sound stay on.
- **1.2 kg are kept free,** and the planned parts take 0.8 kg of them. The head has used up nearly all of its share.
- **Everything planned costs roughly $2,200,** without tax and shipping (estimated). $1,500 of it are the head.
- **Not safe to touch yet.** Head, frill, neck and tail can pinch a finger. Read [where it pinches](#where-it-pinches)
  before you design a skin or let anybody come near.

| You want to | Read |
| --- | --- |
| see how far the body can go | [What the legs can say](#what-the-legs-can-say) |
| design a head, a tail or a back pack | [The three ports](#the-three-ports), [the room](#the-room-that-is-kept), [mass](#mass), [power](#power-and-the-stop), [where it pinches](#where-it-pinches) |
| see how the head is built | [`cad/head`](../cad/head/README.md) |
| see how a tail can be built | [One way to fill the tail](#one-way-to-fill-the-tail) |
| draw the circuit boards or the wiring | [For the circuit boards and the wiring](#for-the-circuit-boards-and-the-wiring) |
| write software | [For ROS 2](#for-ros-2), [for training](#for-the-training-model) |
| add one small thing | [Add something, step by step](#add-something-step-by-step) |

## What is decided

| Decision | What it says |
| --- | --- |
| P12 | the robot has to be expressive. Room, mass, power and plugs for it are kept before the parts around are designed |
| D14 | nod, turn to look at people, jaw with sound, tail sway, blinking, tail lift, frill lights |
| D71 | moving head and tail belong to the plan of the whole robot |
| D77 | the head is first built as a unit on a desk. It also **tilts** |
| D78 | the face: eyes of about 35 mm, round screens under clear domes with pupils that move, and **brows that move** |
| D79 | the frill moves **later.** It is a part of its own from the start, with its lights, so that a moving one fits |
| D80 | the robot makes **animal sounds,** no words |
| D82 | the robot learns to walk first. The head is bought and built after that. Its neck, skull and electronics are drawn, and rest until then |
| P8 | in the first public demos people keep a safe distance, so nobody touches the robot |

They stand in the [decision log](../hardware/triceratops_build/DECISION_LOG.md). **Everything else on this page is a
proposal.**

People at a distance of a few meters see posture, head and tail, hear the voice and notice light. From 3 m an eye of
35 mm looks half as wide as your own thumbnail at arm's length. So the large motions come first, the face second, and
touch comes last.

## What the legs can say

One motion at a time from the normal stand, all four feet on the floor:

<!-- table: reach -->
| The body can | How far | What stops it | Hottest drive there | With feet 20 mm further out |
| --- | --- | --- | --- | --- |
| Rise | 55 mm | front elbows are stretched | 38 % | 51 mm |
| Sink | 65 mm | front elbows are folded | 55 % | 72 mm |
| Shift forward | 83 mm | front ankles are bent | 43 % | 80 mm |
| Shift back | 93 mm | hind ankles are bent | 54 % | 90 mm |
| Shift sideways | ± 64 mm | a hind leg has swung in | 62 % | ± 84 mm |
| Lean to a side | ± 11.8° | a hind leg has swung in | 49 % | ± 14.9° |
| Bow, nose down | 14.9° | front elbows are folded | 47 % | 14.8° |
| Look up, nose up | 12.0° | front elbows are stretched | 64 % | 11.1° |
| Turn, feet planted | ± 13.3° | a hind leg has swung in | 61 % | ± 17.0° |
<!-- end -->

- **"Hottest drive"** is the torque of the hardest working leg drive, as a share of what it can give for as long as
  you like. In a leg the controller warns at about 80 % for an X4 and 74 % for an X6, because the leg cools its motors
  worse than open air (calculated for a room of 30 °C). All stay below that, so **every one of these motions should hold
  until the battery is empty** (simulated). For the X6 the limit is borrowed from its sister model, because the maker
  has not published one.
- **The robot of this section weighed 15.5 kg,** as in December 2026. Today's weighs 3 kg more.
  [How warm its motors get in the twelve poses](#the-twelve-poses)
- **Keep a distance from 100 %.** The simulated drives give way a little, like springs. Drives that correct every small
  error work harder, because the planted feet then push against each other. In a full turn that is about 80 %.
- **The ranges do not add up.** Each one holds for a single motion. Of postures that mix all six at random inside
  their ranges, only one in nine can be reached. A program that mixes motions has to ask
  [`cad/body/posture.py`](../cad/body/posture.py) first.
- **Shifting helps a little.** From a body that is 60 mm further back and 20 mm lower, the robot looks up by 15.1°
  instead of 12.0°.
- **Standing wider is free.** With each foot 20 mm further out the body leans, sways and turns about a quarter
  further. Take a wide stand before an expressive scene.

### Does the leg have to change?

No. Three changes were calculated, and none is worth its price:

| Change | Gain | Price |
| --- | --- | --- |
| Knees and elbows fold 9° further | 19 mm deeper. With a shifted body also 2° more bow and 3° more looking up | new cranks and stops, and the rod has less leverage there |
| Legs swing 3° further in | lean 14.9°, turn 16.7°, sideways 80 mm | left and right feet could meet. The wide stand gives the same |
| Ankles bend 30° instead of 22° | 110 mm forward, 115 mm back | a new ankle, and walking has to be trained again |

### Gestures

These are the shortest times at which the simulated robot stands firmly, with less than 5 mm of slip:

<!-- table: moves -->
| Gesture | Time | Peak torque, of the limit | Peak speed, of the limit | A foot slips |
| --- | --- | --- | --- | --- |
| Startle: crouch and pull back | 0.25 s | 62 % | 35 % | 1 mm |
| Bow | 0.5 s | 28 % | 28 % | 2 mm |
| Shift the weight to three feet, so that a front foot is free | 0.6 s | 23 % | 32 % | 4 mm |
| Stomp, from a height of 60 mm | 0.12 s | 43 % | 81 % | 2 mm |
| Scrape 120 mm with a front foot | 0.35 s | 32 % | 42 % | 1 mm |
| Breathe: one breath, 4 mm up and 4 mm down | 4 s | 20 % | 1 % | 1 mm |
<!-- end -->

Faster goes wrong. A startle in 0.20 s makes a foot slip by 15 mm, and a stomp in 0.08 s needs 121 % of the allowed
speed.

**A front foot in the air.** The body first moves 30 mm back and 50 mm to the other side. Then the foot rises by
88 mm, or by 167 mm if it also reaches 120 mm forward, with its toes up. That is enough to wave, to stomp and to give
a paw. Close to the floor it sweeps from 79 mm in front of its place to 194 mm behind it, for a scrape. The three
standing legs use at most 58 % of what they can hold.

### Down to the floor

- **The beak comes down to 193 mm in a bow** and to 151 mm at the very lowest. The robot can eat from a hand or from a
  raised bowl. It cannot graze on the floor.
- **It sits, but it cannot lie.** Folded legs lower the middle of the body from 320 to 257 mm above the floor. Knees
  and elbows do not fold far enough to lie on the belly. "Asleep" is a deep crouch with a low head and closed eyes.
- **When its power goes off while it sits,** it sinks another 30 mm within a second, at most at 0.26 m/s, and rests on
  its stops. The lowest reserved box, the voice, then still is 85 mm above the floor. This is simulated, with an
  assumed friction in the drives.

### The twelve poses

<!-- table: moods -->
| Pose | Says | Room to the nearest limit | Beak above the floor |
| --- | --- | --- | --- |
| Curious | What is that? | 8.6° | 356 mm |
| Bow | Pleased to meet you | 3.1° | 193 mm |
| Play bow | Come and play! | 3.1° | 272 mm |
| Proud | Look at me | 2.2° | 411 mm |
| Look up | You are tall | 2.8° | 418 mm |
| Shy | Please do not hurt me | 3.7° | 251 mm |
| Lean in | Scratch me here | 1.2° | 332 mm |
| Give a paw | Shake hands? | 2.5° | 337 mm |
| Startled | What was that! | 11.0° | 374 mm |
| Asleep | Good night | 2.4° | 234 mm |
| Eat from a hand | Is that for me? | 3.1° | 200 mm |
| Lean, feet wide | That feels good | 1.2° | 341 mm |
<!-- end -->

Their angles stand under `poses` in [`robot/expression.yaml`](../robot/expression.yaml). "Lean in", "Give a paw" and
"Eat from a hand" are for the robot's handler, until people may come near it.

**How long can it hold them?** Below 75 °C as long as you like. There the controller warns, and at 85 °C it stops the
motor. The table shows the warmest motor of today's robot, with everything for its expression on board, after more than
half an hour in the same pose and in a room of 30 °C (simulated; the temperature is calculated). The three robots differ
in their motors and electric parts: [what each choice costs](../hardware/triceratops_build/LOADS_AND_WEIGHT.md).

<!-- made by simulation/weight.py: poses -->

| Pose | 18.6 kg, X6 at the front knees | 19.5 kg, X4 at the front knees | 20.5 kg, X6 at the front knees |
| --- | --- | --- | --- |
| Standing still | 50 °C, hind knee | 54 °C, hind knee | 55 °C, hind knee |
| Curious | 53 °C, hind knee | 57 °C, hind knee | 59 °C, hind knee |
| Bow | 49 °C, front knee | 75 °C, front knee | 53 °C, front knee |
| Play bow | 49 °C, front knee | 74 °C, front knee | 53 °C, front knee |
| Proud | 47 °C, hind knee | 51 °C, hind knee | 52 °C, hind knee |
| Look up | 64 °C, hind knee | 70 °C, hind knee | 72 °C, hind knee |
| Shy | 55 °C, hind knee | 60 °C, hind knee | 62 °C, hind knee |
| Lean in | 52 °C, hind knee | 56 °C, hind knee | 57 °C, hind knee |
| Give a paw | 70 °C, front knee | 127 °C, front knee | 80 °C, front knee |
| Startled | 54 °C, hind knee | 59 °C, hind knee | 60 °C, hind hip |
| Asleep | 57 °C, hind knee | 62 °C, hind knee | 64 °C, hind knee |
| Eat from a hand | 49 °C, front knee | 75 °C, front knee | 53 °C, front knee |

<!-- end: poses -->

- **The paw is the hard one.** One front leg then carries both. An X4 at the front knee would reach the warning after 2
  to 9 minutes, and within a minute if it is still warm from a long walk (estimated). At 20.5 kg even an X6 gets there,
  if nobody lets go.
- **A robot that stands taller gives the paw with ease.** With the body 45 mm higher, 30 mm further forward and 5 mm
  further to the side no motor of these robots gets warmer than 71 °C (simulated). So this pose changes if the front
  knees get an X4.
- **"Lean, feet wide" is missing.** The robot has to step before it, and the program cannot do that yet.

## The channels

### Joints of head and tail

<!-- table: joints -->
| Motion | Joint | Range | In the training model | Fastest gesture | Peak speed | Weight + friction + acceleration, N·m | Plan for | Hardest instant | Servo, for example |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Nod | `neck_pitch` | −25 to 28° | −20 to 20° | 20° in 0.25 s | 150°/s | 0.23 + 0.25 + 0.26 | 0.75 N·m | 1.2 N·m | [XC430-W240-T](https://robotis.us/products/dynamixel-xc430-w240-t) |
| Turn the head | `neck_yaw` | −35 to 35° | −35 to 35° | 35° in 0.5 s | 131°/s | 0.27 + 0.30 + 0.11 | 0.7 N·m | 0.7 N·m | [XC330-M288-T](https://robotis.us/dynamixel-xc330-m288-t) |
| **Tilt the head** | `neck_roll` | −25 to 25° | fixed | 25° in 0.35 s | 134°/s | 0.04 + 0.10 + 0.12 | 0.28 N·m | 0.35 N·m | [XC330-M288-T](https://robotis.us/dynamixel-xc330-m288-t) |
| Open the jaw | `jaw` | 0 to 25° | another hinge | 20° in 0.15 s | 250°/s | 0.06 + 0.03 + 0.05 | 0.15 N·m | not calculated | [XL330-M288-T](https://robotis.us/dynamixel-xl330-m288-t) |
| Close an eyelid | `left_lid`, `right_lid` | 0 to 122° | another axis | 122° in 0.2 s | 1144°/s | under 0.01 | 0.05 N·m | not calculated | [XL330-M077-T](https://www.robotis.us/dynamixel-xl330-m077-t) |
| **Turn a brow** | `left_brow`, `right_brow` | −22 to 22° | no brows | 30° in 0.2 s | 281°/s | under 0.01 | 0.05 N·m | not calculated | [XL330-M288-T](https://robotis.us/dynamixel-xl330-m288-t) |
| Swing the tail | `tail_yaw` | −24 to 24° | −24 to 24° | 48° in 0.35 s | 257°/s | 0.07 + 0.10 + 0.10 | 0.28 N·m | 0.4 N·m | [XC330-M288-T](https://robotis.us/dynamixel-xc330-m288-t) |
| Lift the tail | `tail_pitch` | −15 to 30° | −15 to 15° | 30° in 0.4 s | 141°/s | 0.04 + 0.05 + 0.05 | 0.15 N·m | 0.7 N·m | [XC330-M288-T](https://robotis.us/dynamixel-xc330-m288-t) |
<!-- end -->

- **Weight** is what the balance spring does not carry, at the worst angle, with the body tipped by 15° and the whole
  mass reserve used. **Friction** is the value to design for, see [below](#without-power-everything-stays-where-it-is).
  **Acceleration** belongs to the fastest gesture, with a smooth start and end.
- **"Hardest instant"** is what the joint feels while the robot walks, stomps or flinches, with all joints in motion and
  the whole mass reserve on board (simulated, a fifth added). It is over within moments. The clutches have to hold it.
- **What the servos can do:** for a moment an XC430-W240-T gives 1.9 N·m, an XC330-M288-T 0.93 N·m and an
  XL330-M288-T 0.52 N·m (maker). The limits in [`firmware/head`](../firmware/head/README.md) leave 1.2 N·m for the nod,
  0.75 for the turn, 0.55 for the tilt and 0.2 for the jaw (calculated from the maker's data). The turn has the least to
  spare. It needs 0.68 N·m, but only when the body leans by 15° and the head swings at full speed. What the servos can
  hold for minutes is not verified. At rest spring and friction carry the head, so they hold very little.
- **Leave the servos soft.** The simulation uses about the gains that the maker sets, 6 to 8 N·m per radian. With
  60 N·m per radian nodding needs 1.2 N·m in the brisk walk instead of 0.9.
- **Some corners are forbidden.** With the nose down, nose angle and jaw opening together stay below 28°. With the nose
  up, twice its angle and the tilt together stay below 65°, or the back of the skull meets the neck. Beside front legs
  the turn counts half: nose down, jaw and half the turn stay below 28°, or the chin meets the hips. Nose up, tilt and
  half the turn stay below 47°, or the frill meets the shoulders. So the head looks down by 28° straight ahead and by
  10° when it is turned all the way. No planned pose needs more. Software and controller both have to keep these rules,
  called `guard` in the file. On a desk stand only the first two hold.

### What each channel takes

<!-- table: channels -->
| Channel | What it takes (example) | Mass | 12 V, typical / most, A | 5 V, typical / most, A | Data | Rough cost | Status |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `posture` | No new part. The table of the legs says how far it goes | 0 g | none | none | leg commands through the Teensy, like walking | $0 | proposed |
| `breathing` | No new part: the legs lift the body by 4 mm and lower it again, every 4 seconds | 0 g | none | none | leg commands through the Teensy | $0 | proposed |
| `gaze` | The servo of the nod. It stands in the foot of the neck (ROBOTIS [XC430-W240-T](https://robotis.us/products/dynamixel-xc430-w240-t)); the servo of the turn (ROBOTIS [XC330-M288-T](https://robotis.us/dynamixel-xc330-m288-t) instead of XC430-W240-T) | 88 g | 0.25 / 1.8 | none | USB to the head's controller, servo bus there | $241 | decided (D14) |
| `gaze` | The servo that tilts the head (ROBOTIS [XC330-M288-T](https://robotis.us/dynamixel-xc330-m288-t)) | 23 g | 0.1 / 0.56 | none | USB to the head's controller, servo bus there | $103 | decided (D77) |
| `gaze` | Neck: cradle, yaw plate, tube of the tilt, bearings, links, clutches, balance spring (cad/head/neck.py); foot of the neck with breakaway, lanyard and the lower end of the cables ([four pot magnets](https://kjmagnetics.com/mm-a-16-neodymium-countersunk-mounting-magnet) and cad/head/neck.py); core of the skull, jaw, holders of the eyes, eyelids, screws (cad/head/skull.py, eyes.py and jaw.py); skin with horns, beak and frill; board of the head: servo bus, 5 V for the small servos, eyes, lights, touch, a microphone (TR-H-703 with a [Raspberry Pi Pico 2](https://www.sparkfun.com/raspberry-pi-pico-2-with-headers.html)); cables of the head: to the port, USB, to servos and eyes (electrical/head/order/cables.pdf) | 1138 g | none | 0.05 / 0.1 | USB to the head's controller, servo bus there | $910 | proposed |
| `gaze` | Small camera in the snout that looks where the head looks (any USB camera module) | 30 g | none | 0.2 / 0.25 | USB to the head's controller, servo bus there | $40 | later, if wanted |
| `jaw` | Servo for the jaw (ROBOTIS [XL330-M288-T](https://robotis.us/dynamixel-xl330-m288-t) instead of [XC430-W240-T](https://robotis.us/products/dynamixel-xc430-w240-t)) | 18 g | 0.05 / 0.33 | none | the same servo bus | $28 | decided (D14) |
| `eyelids` | Two servos for the eyelids (ROBOTIS [XL330-M077-T](https://www.robotis.us/dynamixel-xl330-m077-t)) | 36 g | 0.03 / 0.56 | none | the same servo bus | $55 | decided (D14) |
| `brows` | Two soft brows that turn, with servos, shafts and small clutches (ROBOTIS [XL330-M288-T](https://robotis.us/dynamixel-xl330-m288-t)) | 66 g | 0.03 / 0.46 | none | the same servo bus | $79 | decided (D78) |
| `eyes` | Two round displays with 32 mm of picture behind solid half balls: pupils that move (Waveshare [1.28inch LCD Module](https://www.waveshare.com/1.28inch-lcd-module.htm) instead of plain LEDs) | 58 g | none | 0.1 / 0.2 | SPI from the head's controller | $61 | decided (D78) |
| `frill` | 24 colored lights along the edge of the frill ([WS2812B strip](https://learn.adafruit.com/adafruit-neopixel-uberguide/powering-neopixels)) | 12 g | none | 0.4 / 0.8 | one signal wire from the head's controller | $10 | decided (D14) |
| `frill` | A frill that swings forward by 15 degrees when alarmed (two ROBOTIS [XL330-M288-T](https://robotis.us/dynamixel-xl330-m288-t)) | 41 g | 0.04 / 0.83 | none | one signal wire from the head's controller | $90 | later, if wanted |
| `tail` | Two servos: tail yaw and tail pitch (ROBOTIS [XC330-M288-T](https://robotis.us/dynamixel-xc330-m288-t) instead of XL430-W250-T) | 46 g | 0.2 / 1.1 | none | USB to the tail's controller, servo bus there | $207 | decided (D14) |
| `tail` | 12 V to 5 V for the servos of the tail (Pololu [D24V50F5](https://www.pololu.com/product/2851)); foot, bearings, two slip clutches, hard stops, breakaway (6805-2RS bearings, printed parts); servo controller in the tail (ROBOTIS [OpenRB-150](https://robotis.us/openrb-150)); cable and plug from the tail port | 170 g | none | 0.05 / 0.1 | USB to the tail's controller, servo bus there | $284 | proposed |
| `sound` | Loudspeaker in its box, amplifier, two microphones with echo canceling (Dayton Audio [DMA45-4](https://daytonaudio.com/product/1612/dma45-4-1-1-2-dual-magnet-aluminum-cone-full-range-driver-4-ohm) and Seeed [ReSpeaker Lite](https://www.seeedstudio.com/ReSpeaker-Lite-p-5928.html)) | 150 g | none | 0.3 / 1.5 | USB: a sound card for the computer | $60 | decided (D14) |
| `sound` | Shaker in the back: a purr that a hand can feel (any 25 mm sound exciter) | 120 g | none | 0.1 / 0.8 | USB: a sound card for the computer | $40 | later, if wanted |
| `touch` | Touch pads on snout, brow and cheeks: copper foil and wires (copper foil); touch pads on shoulders and back (Adafruit [MPR121 (1982)](https://www.adafruit.com/product/1982)) | 31 g | none | 0.01 / 0.01 | I2C: to the head's controller, and from the back to the Teensy | $36 | proposed |
| `light` | 8 colored lights along the spine that work without the computer too ([WS2812B strip](https://learn.adafruit.com/adafruit-neopixel-uberguide/powering-neopixels)) | 20 g | none | 0.15 / 0.48 | one signal wire from the Teensy | $15 | proposed |
| `all` | Both converters, eight fuses, USB hub with four ports (Pololu [D42V110F12](https://www.pololu.com/product/5677) and [D42V55F5](https://www.pololu.com/product/5571), Adafruit [CH334F hub (5997)](https://learn.adafruit.com/adafruit-ch334f-mini-4-port-usb-hub-breakout/overview)) | 95 g | none | 0.05 / 0.1 | USB hub with four ports | $115 | proposed |
<!-- end -->

"Typical" and "most" are the currents of all parts in the row together. The masses of the neck's servos contain horns
and brackets (estimated). Prices are for all parts of the row, from shops or estimated, without tax and shipping. Other
parts will do as well, if their numbers fit.

**Check before you order.** Web searches in December 2026 found the linked pages. We read their data and prices in the
search results and did not open the pages themselves. Only the data of the servos come from their maker's manual. The
XC330-M288-T was sold out at its maker's US shop then, and the robot needs four of them.

**Four parts differ from the plan of November.** For turn, tail and jaw this is a proposal:

- **Turn:** XC330 instead of XC430. Its servo travels in the neck, right behind the skull, where a larger one finds no
  room. It weighs 42 g less and costs about $35 less. It is half as strong, and that is enough.
- **Tail:** XC330 instead of XL430. The XL430 is 28.5 mm thick and does not fit into the foot of the tail. It has
  plastic gears and must not get more than 12.0 V, but a 12 V rail is never exactly 12.0 V. The XC330 has metal gears
  and runs on 5 V. With its converter it costs about $127 more.
- **Jaw:** XL330 instead of XC430. It is weaker, and it limits its own current, so a finger between the beaks is
  pinched less. It costs about $110 less. Its gears are plastic. The XC330 has the same size and metal gears, for
  about $76 more.
- **Eyes:** two round displays instead of plain LEDs (D78). A pupil that looks somewhere is what makes an eye.

**And one thing was missing from it: the mechanics.** The November plan of about $980 counted no bearings, stops,
clutches or breakaway.

<!-- table: cost -->
| Parts | Rough cost, without tax and shipping |
| --- | --- |
| Decided: servos, eyes with moving pupils, voice and frill lights | $844 |
| Proposed, and needed for them: bearings, stops, clutches, breakaway, controllers, cables, supply | $1,309 |
| Proposed: touch, light on the back | $51 |
| **Together** | **$2,204** |
| Later options, not counted | $170 |
<!-- end -->

### The other channels in numbers

| Channel | Range and speed |
| --- | --- |
| `brows` | front end 22° up or down, 30° of it in 0.2 s. Both up look worried or surprised, both down grumpy, one up curious |
| `breathing` | 4 mm up and 4 mm down in 4 seconds. The legs do it |
| `eyes` | the pupil goes anywhere on the display and opens or closes. 10 to 30 pictures a second (estimated) |
| `frill`, `light` | every light has its own color. A full change in under 2 ms (calculated, 30 µs for each light). They want a 5 V signal: behind a controller with 3.3 V sits a level shifter, for example a 74AHCT125 |
| `sound` | voice of an animal, no words (D80), from about 200 Hz up (estimated). Its loudness is not calculated |
| `touch` | up to 12 pads for each sensor board. A hand on the skin, no pressure |

## Head and tail hang in bearings, not on servos

A servo's shaft is made to turn something, not to carry a head. So every head and every tail follows six rules. The
room for them is reserved.

| Rule | Number | Why |
| --- | --- | --- |
| Each joint turns in two bearings of its own | the cables have a free way of 14 mm past them | the servo gives torque and carries nothing |
| A hard stop ends each motion | 2 to 3° behind the software limit | a program can be wrong |
| Each servo drives through a clutch that slips | 1.5 N·m for nodding, 1.0 N·m for turning, 0.7 N·m for the tilt and both tail joints, 0.33 N·m for the jaw, 0.25 N·m for a brow | so that a hand or a fall breaks no gear |
| The module can find its angles again | after power-on, and after every slip | behind a clutch that has slipped, the servo no longer knows where the joint is. Then the rules against collisions fail |
| The foot of the module lets go when somebody pulls too hard | 7 ± 1.5 N·m. That is about 28 N at the top of the frill and 30 N at the beak | before the neck breaks, and before the robot tips over |
| Then it hangs on a short cord, not on its cables | cord 120 mm, cable slack 160 mm | no plug tears |

**Why 7 N·m:** a sideways pull at the top of the frill tips the standing robot at about 35 N, which is 9 N·m at the
port (calculated). From below comes what the robot does to itself: up to 1.7 N·m in most gestures, and 4.0 N·m in the
brisk walk and at the instant of a stomp (simulated, with the whole mass reserve and all joints in motion). The foot has
to let go between the two. The lower edge, 5.5 N·m, leaves 1.5 N·m of room.

**The slack belongs to the robot's cables,** or to those of a desk stand. On the robot it lies inside the body as one
flat turn, in the boxes `slack_front` and `slack_rear`. The module clamps its cables in its foot, above the plane
where it lets go. So the foot pulls its plugs and the slack out through the opening of the port.

**How a module finds its angles again:** a small angle sensor on the joint itself always knows. Without one, the servo
moves slowly against a hard stop whose angle is known. It needs about half the torque of its clutch for that. With a
quarter, a nodding head may stop short of the stop and take a wrong angle for the right one (calculated from the table
below). This has to happen after every power-on, and whenever a servo has worked as hard as its clutch allows. The XC330
and the XL330 report their current, the XC430 only its load.

**Keep your hands away while a module looks for its angles.** The head then moves through all places that pinch. So it
starts only on a command, or with the start button of a desk stand, never by itself.

### Without power everything stays where it is

**Friction decides whether the head stays up or swings.** With the whole mass reserve used the head pulls with 0.51 N·m
on the neck. The coil spring of [`cad/head`](../cad/head/README.md) carries it to within 0.16 N·m, as long as the head
looks ahead. When it is turned aside, or when the body leans, more is left over. Friction in the joint has to hold that.
These are the largest leftovers at any allowed angle, with the body tipped by up to 15° and the reserve used
(calculated):

<!-- table: friction -->
| Motion | Joint | Left for the friction, at most | Friction to design for |
| --- | --- | --- | --- |
| Nod | `neck_pitch` | 0.23 N·m | 0.25 N·m |
| Turn the head | `neck_yaw` | 0.27 N·m | 0.30 N·m |
| Tilt the head | `neck_roll` | 0.04 N·m | 0.10 N·m |
| Open the jaw | `jaw` | 0.06 N·m | 0.03 N·m |
| Swing the tail | `tail_yaw` | 0.07 N·m | 0.10 N·m |
| Lift the tail | `tail_pitch` | 0.04 N·m | 0.05 N·m |
<!-- end -->

- **With too little friction the head swings.** With 0.05 N·m in the joint that turns it, a head that looks aside swings
  against its stop as soon as the body leans, at up to 170° in a second (simulated). It hits softly, with less than
  0.1 J. But it looks broken, and it comes near fingers.
- **Nobody has measured the servos.** Their gears may bring this friction with them, or only a part of it. So the first
  thing to do with a new joint is to let it hang without power and pull it with a luggage scale on a lever. If it moves
  too easily, it gets a brake pad that a screw can tighten. In the neck of the head such pads are drawn for nod, turn
  and tilt.
- **The jaw is the exception.** What its spring leaves over is more than its friction. So a mouth that stands wide open
  slowly shuts by itself when the power goes off. It then pushes with 3 N at most, 30 mm from its hinge (calculated).

The springs stand under `balance` in [`robot/expression.yaml`](../robot/expression.yaml).

### Where it pinches

**Head and tail are not safe to touch as they stand here.** The clutches protect the gears, not a finger. Close to a
joint the lever is short, and the push grows:

<!-- table: pinch -->
| Where | Closes down to | Push, typical | Push, at the shortest lever |
| --- | --- | --- | --- |
| Skull or frill against the front hips | 6 mm | 70 N | 140 N |
| Edge of the neck opening against the neck | 7 mm | 130 N | 160 N |
| Root of the tail against the hind hips | 5 mm | 20 N | 70 N |
| Corner of the mouth, 13 to 20 mm from the jaw's hinge | shut | 17 N | 26 N |
| Tip of the beak | shut | 2 N | 2 N |
<!-- end -->

Calculated with simple shapes, slow motion and the clutches above. The skull and the frill are those of the training
model. A fast head pushes harder, because its mass comes on top. To judge it:

- **How thick is a finger?** Among 160 children from 3 to 10 years the little finger was 13 mm thick on average and 8 mm
  at the least ([Hohendorff et al., 2010](https://www.sciencedirect.com/science/article/abs/pii/S0940960210000609)). The
  usual test fingers have 8.6 mm for children from 3 years on, and 5.6 mm for younger ones.
- **How much can it bear?** We found no standard that says so for children. Adults who let a finger be jammed in a car
  window reached their limit of pain at 37 to 97 N on average, depending on the joint
  ([study of 2011](https://pubmed.ncbi.nlm.nih.gov/21601859/)). In the only test with a small child's finger that we
  found, bone or joint began to deform at 78 N ([study of 2012](https://pubmed.ncbi.nlm.nih.gov/22382903/)). At the
  shortest lever the first two places in the table push harder than that, and a joint can hurt long before.

We read these papers in search results only, not the pages themselves.

**So every head and every tail follows these rules, too:**

1. **Cover the gap around the neck** with a collar of cloth or soft skin that is fixed on both sides. Do the same
   between head and front hips and at the root of the tail, wherever a gap can close from more than 25 mm to less.
2. **Close the corner of the mouth** with soft skin up to 30 mm from the hinge. Further out the jaw pushes with 10 N or
   less.
3. **Leave no other gap between 4 and 25 mm that opens and closes.** Eyelids and brows are the only exception. The lids
   have no clutch, so their servos get a low current limit. The brows have a small clutch and a ridge of soft plastic.
4. **Measure the push with a force gauge** before anybody may touch the robot. Until then people keep their distance,
   as P8 says.

## The room that is kept

![The reserved boxes with legs, body, head and tail drawn as glass](images/expression/room.png)

*The reserved room, seen from the front left. Legs, body and head are drawn as glass.*

Lengths are millimeters. x points forward, y to the robot's left, z up. The origin lies in the middle between the
hips.

<!-- table: room -->
| Name | Kept for | Size, mm | From and to along x, y, z, mm | Nearest leg |
| --- | --- | --- | --- | --- |
| `neck_port` | Plate of the chassis that carries the neck | 80 × 80 × 8 | 222 to 302, −40 to 40, 18 to 26 | 7.4 mm |
| `neck_base` | Foot of the neck with its breakaway | 80 × 80 × 16 | 222 to 302, −40 to 40, 26 to 42 | 14.0 mm |
| `neck_column` | Servo of the nod with its clutch and links, balance spring, lanyard, cables | 80 × 82 × 62 | 222 to 302, −41 to 41, 42 to 104 | 28.1 mm |
| `neck_pivot` | Bearings, stops and brakes of the nod, and the cradle that nods in them | 48 × 82 × 78 | 302 to 350, −41 to 41, 28 to 106 | 25.3 mm |
| `neck_opening` | Hole in the placeholder of the head: there the neck of cad/head turns and tilts | 101 × 172 × 117 | 296 to 397, −86 to 86, 18 to 135 | moves with the head |
| `tail_port` | Plate of the chassis that carries the tail | 8 × 88 × 68 | −333 to −325, −44 to 44, −32 to 36 | 4.5 mm |
| `tail_base` | Foot of the tail with its breakaway and the yaw servo | 30 × 88 × 74 | −363 to −333, −44 to 44, −34 to 40 | 4.5 mm |
| `tail_servo` | Lower end of the yaw servo. The cables of the hind roll drives pass beside it | 30 × 35 × 6 | −363 to −333, −25 to 10, −40 to −34 | 10.7 mm |
| `tail_pivot` | Bearings of tail yaw and tail pitch | 47 × 40 × 40 | −410 to −363, −20 to 20, −20 to 20 | 28.5 mm |
| `tail_opening` | Hole in the root of the tail for its bearings | 33 × 68 × 62 | −428 to −395, −34 to 34, −33 to 29 | moves with the tail |
| `voice` | Loudspeaker in a closed box of about 0.3 liters, amplifier, microphones | 104 × 78 × 56 | 214 to 318, −39 to 39, −152 to −96 | 4.3 mm |
| `camera` | Camera in the chest, where neither head nor legs block its view, ahead of the roll drives' cables | 30 × 102 × 32 | 368 to 398, −51 to 51, −111 to −79 | 14.8 mm |
| `plugs_camera` | Plug of the camera, between the cables of the roll drives | 36 × 48 × 32 | 332 to 368, −24 to 24, −111 to −79 | 6.2 mm |
| `back_port` | Plate of the chassis with the back port | 70 × 80 × 5 | −163 to −93, −40 to 40, 53 to 58 | over 30 mm |
| `back_bay` | Whatever somebody adds. Keep it empty | 124 × 100 × 50 | −190 to −66, −50 to 50, 58 to 108 | 29.4 mm |
| `supply` | Both converters, the fuses and the USB hub of the expression | 66 × 90 × 26 | −122 to −56, −45 to 45, 24 to 50 | over 30 mm |
| `stop_button` | Emergency stop on the robot's back | 80 × 70 × 70 | −40 to 40, −35 to 35, 58 to 128 | over 30 mm |
| `cable_front` | Cables over the front hips to the neck port and on to the chest | 138 × 24 × 20 | 180 to 318, −12 to 12, −4 to 16 | 8.0 mm |
| `cable_chest` | Cables down to camera and voice, in front of the place where the hips are screwed on | 14 × 24 × 121 | 318 to 332, −12 to 12, −111 to 10 | 15.3 mm |
| `plugs_front` | Plugs under the neck port | 36 × 26 × 28 | 244 to 280, −13 to 13, −10 to 18 | 7.0 mm |
| `cable_rear` | Cables over the hind hips to the tail port | 145 × 24 × 20 | −325 to −180, −12 to 12, 36 to 56 | 8.0 mm |
| `plugs_rear` | Plugs in front of the tail port | 35 × 26 × 74 | −325 to −290, −13 to 13, −18 to 56 | 7.0 mm |
| `slack_front` | Slack of the cables to the neck, one flat turn: it follows when the foot lets go | 90 × 90 × 20 | 90 to 180, −45 to 45, −5 to 15 | 23.0 mm |
| `slack_rear` | Slack of the cables to the tail, one flat turn above the hind hips | 90 × 85 × 20 | −320 to −230, −42.5 to 42.5, 56 to 76 | 4.1 mm |
<!-- end -->

- **Nobody else may use these boxes,** not for a drive, a cable or a bracket.
- **"Nearest leg"** is the smallest gap while all legs move through everything the software allows. The cables on the
  hips count as leg. The foreleg is not drawn yet, so its shape is estimated. Single screws are left out. With them
  the plugs come nearer to the front hips: 1.9 mm at `plugs_front` (calculated with every screw of the hind leg).
- **The boxes of the neck hold the drawn neck** of [`cad/head`](../cad/head/README.md), up to its hard stops. What
  moves inside the head has no box here. [Its interface](../cad/head/INTERFACE.md) says what a face has to leave free.
- **The body's skin ends 10 mm further back than in the training model.** Its front rib stands where the servo of the
  nod has to be. The frill covers the place.
- **`neck_opening` takes the rear half of the training model's skull.** That skull is 144 mm wide, and the turning neck
  needs up to 172 mm. The animal's own head is wide enough there, so the skin follows the animal and not the training
  model.
- **The head itself needs room to move.** Over all allowed angles the head of the training model stays 22 mm away from
  the front legs, and the tail 16 mm from the hind legs (calculated with simple shapes). A skin that follows the animal
  has a deeper chin and a wider frill. It keeps at least 2.8 mm from the front legs (calculated with the project's
  meshes of the animal), and [the same interface](../cad/head/INTERFACE.md) says more. To keep this, the cable of each
  front roll drive uses its lower socket.
- **At the hard stops less is left:** 7.8 mm for the head of the training model, nose down and turned to one side, and
  14 mm for the tail. The nose-down stop holds at 30°, a degree earlier than first planned, because the neck has play.
  A skin like the animal touches hips and shoulders before the stops, if somebody turns the head that far by hand.
  There a clutch slips, at 5 to 20 N (calculated).
- **The camera sits in the chest,** ahead of the cables of the front roll drives. There neither head nor legs enter a
  view of 80 × 60°, at any angle that the software allows (calculated). In a wide view of 96 × 80° the head shows up
  when it nods down far. For its plug 36 mm are free behind it, but only in the middle, 48 mm across. If the camera's
  socket sits further out, take an angled plug.
- **The robot needs more chest than the animal.** The front roll drives reach to x = 363 mm and the camera to 398 mm.
  In the model of the living animal the chest ends near x = 250 mm at this height.

**On a desk stand** head and tail need this much air around them, from the middle of their port. The chin and the tail
go lower than the port, so a stand has to lift it:

<!-- table: sweep -->
| Moving part | To the front | To the back | To each side | Up | Down |
| --- | --- | --- | --- | --- | --- |
| Head | 315 mm | 115 mm | 200 mm | 270 mm | 70 mm |
| Tail | stays behind it | 330 mm | 110 mm | 70 mm | 140 mm |
<!-- end -->

**Cables** to a port are a bundle about 10 mm thick. Their path is 24 × 20 mm, away from the motor cables. They bend
with a radius of 30 mm or more, inside the neck 20 mm. In the tail and in the drawn neck they go straight through the
middle of the joints. The thin cables of camera and voice take the front path too, and then go down in front of the
hips.

The STEP files of [`cad/body`](../cad/body/README.md), [`cad/head`](../cad/head/README.md) and
[`cad/tail`](../cad/tail/README.md) show the same boxes with outlines, ports and joint axes.

### One way to fill the tail

![Tail with bearings, servos, spring, magnets and cables](images/expression/arrangement.png)

*The tail, seen from behind. Black: servos. Yellow: bearings. Red: clutches, stops and magnets. Green: spring and
electronics. Violet: cables. Gray parts stay with the body, blue and orange parts move.*

The neck is drawn in [`cad/head`](../cad/head/README.md), with all parts, screws and calculations. **For the tail this
is not the design. It shows that the room is large enough** for the rules above. Up to the hard stops nothing touches
anything else, and each stop holds at its angle (calculated with solids). Good to know before you draw your own:

- **The servo that swings the tail sits in the foot** and turns the tail through a link. The link runs through the air
  on the right side.
- **The spring is a plain coil spring,** 7 mm thick and wound from 1 mm steel wire. The foot hangs on four magnets, and
  each magnet has to hold 45 N.
- **Open:** how strong the parts are, how they are made and screwed together, and where the plugs of the servos go.
  Neither a brake pad nor an angle sensor is drawn.

[`cad/body/arrangement.py`](../cad/body/arrangement.py) holds the sizes and moves everything through its range.

## Mass

<!-- table: mass -->
| Place | What counts | Reserve | Planned parts take | Left for you | Limit: standing | worst pose | crawl | brisk walk | trot |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Head | everything that moves with the head | **0.35 kg** | 0.31 kg | 0.04 kg | 15.0 kg | 3.8 kg | over 3 kg | over 3 kg | 1.6 kg |
| Front | foot of the neck with the nod's servo, and voice | **0.37 kg** | 0.36 kg | 0.01 kg | over 16 kg | 4.9 kg | over 4 kg | over 4 kg | 2.2 kg |
| Back | the free bay | **0.23 kg** | 0.04 kg | 0.18 kg | 10.0 kg | 5.9 kg | 2.5 kg | 0.6 kg | 1.8 kg |
| Tail | foot of the tail and what moves with it | **0.25 kg** | 0.10 kg | 0.15 kg | 5.2 kg | 3.3 kg | over 1.5 kg | 0.3 kg | 0.8 kg |
| Together |  | **1.20 kg** | 0.82 kg | 0.38 kg |  |  |  |  |  |
<!-- end -->

**How to read it:** the reserve counts on top of the 15.5 kg of the training model. "Limit" is the mass at which the
first leg drive gets hotter than it may stay, if nothing else is added. For the gaits it is the worst of four runs.
Among them are the zero points that heat the brisk walk and the trot most, of all twelve patterns that were tried.
Standing still carries far more than the reserve. **Walking decides.**

**The robot has become heavier since.** This table and the next one were calculated for the training model of
December 2026. The simulated robot weighs [17.4 kg](../simulation/CHANGES.md) today, 18.2 kg with the planned parts, and
18.6 kg if somebody uses up the whole reserve (calculated). Its trunk is not drawn yet and counts with what it may
weigh. The electric parts that are chosen so far weigh 2.0 kg more than that. The reserve stays at 1.20 kg.

**The head has nearly used up its share.** Its 0.31 kg count a skin of 365 g, which is not drawn yet. A heavier skin
takes the place that the moving frill needs later. So every gram counts there.

**Until the head is built, a weight stands in for it** (D82): 1.45 kg on the neck port, with its center of mass 83 mm in
front of the middle of the port and 62 mm above it.
[The head's interface](../cad/head/INTERFACE.md#5-for-the-body-that-carries-the-head) says how large it may be, and
which room the moving head needs later.

<!-- table: walking -->
| Added | Whole robot | Center of mass ahead of the middle | Crawl, 0.09 m/s | Brisk walk, 0.25 m/s | Trot, 0.25 m/s |
| --- | --- | --- | --- | --- | --- |
| Nothing | 15.50 kg | 18 mm | 62 %, at worst 72 % | 70 %, at worst 92 % | 76 %, at worst 82 % |
| The whole reserve | 16.70 kg | 22 mm | 67 %, at worst 74 % | 75 %, at worst 99 % | 77 %, at worst 85 % |
| Only head and front | 16.22 kg | 31 mm | 69 %, at worst 72 % | 70 %, at worst 90 % | 69 %, at worst 76 % |
| Only tail and back | 15.98 kg | 9 mm | 62 %, at worst 80 % | 78 %, at worst 101 % | 84 %, at worst 90 % |
<!-- end -->

The share is the hottest leg drive over the whole walk. Each cell shows the middle one of twelve simulated runs, and
the worst. The runs differ only in the zero points of the leg drives: exact in one of them, half a degree too high or
too low at random in the others.

- **Good zero points are worth more than saved grams.** With exact ones the brisk walk with the whole reserve takes
  68 %. The worst pattern of errors takes 99 %. So calibrate the legs with care before you save weight in the head.
- **Load the front and the back together.** With mass at the back and the tail only, one run of 36 passed the limit, by
  1 %.

**The robot of today wants its weight further forward than December's.** Its center of mass belongs 24 to 28 mm ahead of
the middle between front and hind hips. The battery sets it, after every change of parts:
[where it goes, and how two bathroom scales show the balance](../hardware/triceratops_build/LOADS_AND_WEIGHT.md#where-the-weight-has-to-sit).
In the simulation it stands where the planned parts and the whole reserve are both right. This is what happens if you
fill the reserve in another way and leave the battery there (simulated, with the walk that is written by hand):

<!-- made by simulation/weight.py: today -->

| Added | Whole robot | Center of mass ahead of the middle | Walks that pass | Warmest motor: average walk | 19 of 20 walks stay below | Worst walk |
| --- | --- | --- | --- | --- | --- | --- |
| The planned parts | 18.2 kg | 28 mm | 52 of 54 | 61 °C | 68 °C | 70 °C |
| Everything | 18.6 kg | 24 mm | 54 of 54 | 63 °C | 72 °C | 78 °C |
| Only tail and back | 17.9 kg | 12 mm | 54 of 54 | 83 °C | 97 °C | 101 °C |

<!-- end: today -->

- **Never fill back and tail alone.** The robot gets too heavy behind, and the knees get far too warm: the controller
  warns at 75 °C and stops at 85 °C. The battery cannot make up for it. Its middle would have to stand 19 to 26 cm ahead
  of the middle, where the front hips are (calculated).
- **Nobody has let this robot trot yet.** In December the project's walking study found the trot worst with more weight
  in front.

## Power and the stop

<!-- table: power -->
| Rail | To | At most | Fuse | Planned parts, typical | All of them at once | After a stop |
| --- | --- | --- | --- | --- | --- | --- |
| `SERVO_12V` | neck | 5.5 A | 7.5 A | 0.46 A | 3.73 A | off |
| `SERVO_12V` | tail | 2.25 A | 4 A | 0.20 A | 1.11 A | off |
| `SERVO_12V` | back | 1.25 A | 2 A | 0.00 A | 0.00 A | off |
| `ON_5V` | neck | 2 A | 4 A | 0.55 A | 1.10 A | stays on |
| `ON_5V` | tail | 0.5 A | 2 A | 0.05 A | 0.10 A | stays on |
| `ON_5V` | back | 1.5 A | 3 A | 0.16 A | 0.49 A | stays on |
| `ON_5V` | voice | 2 A | 3 A | 0.30 A | 1.50 A | stays on |
| `ON_12V` | back | 1.5 A | 2 A | 0.00 A | 0.00 A | stays on |
<!-- end -->

"At most" is what a port may draw, everything that hangs on it together. Typical use of all planned parts is about
15 W (estimated, with converters of 90 %). That is 5 to 10 % of what walking takes: the design record assumes 150 to
280 W for it.

**Watch the small converter in the head.** It makes 5 V for every servo but that of the nod, and gives 5 A (maker). The
limits of these seven servos add up to 5.6 A. So the program in the head shares out 4.5 A among them: a servo that may
wait gives way to one that may not ([`firmware/head`](../firmware/head/README.md)). A moving frill has to live with the
same 4.5 A.

**Three rails, three rules:**

1. **Everything that moves hangs on `SERVO_12V`.** That includes the small 5 V servos for turn, tilt, jaw, eyelids,
   brows and tail. Head and tail make their 5 V themselves, from this rail.
2. **Everything that only glows, sounds, feels or computes hangs on `ON_5V`.** It lives through a stop, so the robot
   can still show what happened.
3. **The Teensy has its own 5 V.** A short circuit in the head must not stop the controller of the legs.

**What a stop does.** `SERVO_12V` goes off in two ways that do not need each other: at once, because the converter's
enable pin hangs on the first contact of the stop relay, and at the latest with the contactors, because the converter
sits behind them. Neck, jaw and tail then have no force. The legs keep theirs for about 1.3 s, or for 1.8 s if a part of
the circuit has failed, and sit down. The times come from the leg's [stop
circuit](../electrical/stop_circuit.md). The robot is planned with the same one.

## Data and computing

**One USB cable runs into each module, to a small controller there.** The controller drives the servos on a cable as
long as a hand. When it hears nothing for 0.5 s, it brings its joints gently to rest, or lets the servos go at once.
Eyes and lights go on without the computer, so that the robot can still show what happened.

> **The controller never feeds a servo.** It lives on `ON_5V`, which a stop leaves on. Only the data wire and 0 V go
> from its servo plugs to the servos. Their plus wire comes from `SERVO_12V`, or from the 5 V converter behind it.
> Otherwise a stop would not reach them.

**The head has a board of its own** that keeps this rule: [`electrical/head`](../electrical/head/README.md).

**On the OpenRB-150, planned for the tail, this takes three steps,** because it feeds its servo plugs from its own
supply (from the circuit in its maker's manual):

1. Put its power jumper on `+5V` and leave the screw terminal empty. Feed the board through USB, or with `ON_5V` at its
   `VIN` pin, so that it lives on when the USB cable fails. With the terminal on `SERVO_12V` a stop would switch off the
   controller as well, and with it eyes and lights.
2. Take the plus wire out of every cable that leaves one of its servo plugs. With the wire in place the 5 V servos would
   stay alive after a stop.
3. Give 12 V servos and 5 V servos a chain of their own each. Their plugs are the same, and 12 V destroy the small ones.
   Only the data wire joins the two chains.

**Test it before the first motion:** press the stop button and move head, jaw and tail by hand. No joint may push back,
and the eyes have to stay on.

| | USB and a controller in head and tail | RS-485 through the neck |
| --- | --- | --- |
| Servos | XC430, XC330 and XL330 in their usual form | larger ones, or a converter: these small ones have no RS-485 |
| Beside the motor cables | a shielded cable with checked packets | also good, RS-485 is made for it |
| Computer or cable fails | the head notices, comes to rest and shows it with its eyes | the servos wait for the next command |
| Price of one end | about $29 and 13 g | about the same for a converter |
| Decision | **chosen** | |

No servo of head or tail hangs on the CAN lines of the legs, and the program that moves the legs moves none of them.
If the program in the head crashes, the robot still stands. The Teensy only reads the touch pads of the back and runs
its lights, so that they work without the computer.

**What stays free:** of the computer's four USB sockets, camera, Teensy and one hub take three. The hub's four ports
belong to neck, tail, voice and back. Of the Teensy's pins, five serve expression and eleven stay free.

**What it takes of the computer,** a Jetson Orin Nano Super (estimated, not measured): finding faces ten times a
second about 10 % of the graphics part and 0.6 GB of memory. Gestures, sound and listening together take less than
half a processor core and 0.4 GB.

## The three ports

![The port with its holes, and the twelve contacts of its plug](images/expression/port.png)

Neck, tail and back have the same port. The holes are 60 mm apart across the robot. At neck and back the 50 mm run
along the robot, at the tail they run up.

- **Screws:** four M5, strength 8.8, that reach 5 to 8 mm into the plate. Port and screws are to be designed for
  20 N·m and 300 N in any direction.
- **Plug:** Molex Micro-Fit 3.0 with twelve contacts in two rows. The robot's cable ends in the receptacle
  [43025-1200](https://octopart.com/part/molex/43025-1200), because its contacts are covered and this side carries the
  power. The module brings the counterpart, 43020-1200. That the two fit together we read in a trade blog only: look
  at the maker's drawing before you order. The contacts are numbered as molded on the housing. Allow 5 A for each
  (estimated for 20 AWG wire).
- **Beside it:** one USB 2.0 cable. The robot's cable ends in a USB-C plug, and the module brings the socket. So on a
  desk any normal cable to a computer does.
- **Plug and unplug only while the power is off.** The maker of the servos warns that they can break otherwise.
- **Not settled:** how much capacitance a module may have at its input. Too much of it keeps the converter from
  starting. Stay below 1,000 µF on each rail until somebody has tried it (estimated).

<!-- table: pins -->
| Contact | Name | What it is |
| --- | --- | --- |
| 1, 2 | `SERVO_12V` | 12 V for everything that moves. A stop takes it |
| 3, 4 | `0V_SERVO` | its return, a wire of its own |
| 5, 6 | `ON_5V` | 5 V for eyes, light, sound, touch and controllers. Stays on |
| 7, 8 | `0V` | return of everything that stays on |
| 9 | `ON_12V` | 12 V that stays on. Connected at the back port only |
| 10 | `SPARE_1` | spare wire, ends on a header beside the Teensy, not connected there |
| 11 | `SPARE_2` | spare wire, ends on a header beside the Teensy, not connected there |
| 12 | `SPARE_3` | spare wire, ends on a header beside the Teensy, not connected there |
<!-- end -->

**Two returns.** The servos send up to 5.5 A back through `0V_SERVO`, so that this current does not shake the 0 V of
everything else. On the robot both returns meet at one place, beside the converters. **A module joins them once more, at
one point beside its servo controller,** because the data wire of the servos needs the same 0 V at both ends. With 5.5 A
the two ends of the cable then differ by less than 0.1 V (calculated).

**Contact 10 of the neck has a use already.** The head of [`cad/head`](../cad/head/README.md) asks there whether it sits
on its desk stand: the stand joins the contact to 0 V through 10 kΩ. On the robot it stays open.

**Names in software:** the USB devices are called `trike-neck`, `trike-tail`, `trike-back` and `trike-voice`. A module
that takes the place of another one takes its name too.

**What travels over USB to the head** stands in [`firmware/head/LINK.md`](../firmware/head/LINK.md). For the tail
nothing is settled yet. A module of your own may use the messages of the head, or a program of your own on both sides.

## For the circuit boards and the wiring

The boards are designed from this section. It asks only for things the leg does not disturb.

**Board TR-E-101, controller:**

<!-- table: teensy -->
| Teensy pin | Signal | Leads to |
| --- | --- | --- |
| 17 | `Wire1` data | I2C socket for touch sensors, 3.3 V |
| 16 | `Wire1` clock | the same socket |
| 29 | `light_1` | light output 1: level shifter to 5 V, 330 Ω, 3-pin plug |
| 35 | `light_2` | light output 2, the same |
| 32 | `servo_hold` | small MOSFET that holds `SERVO_EN` at 0 V |
| 20, 21, 28, 33, 34, 36, 37, 38, 39, 40, 41 | free | header with 3.3 V, 5 V and 0 V, every pin labeled |
<!-- end -->

1. **Terminal `SERVO_EN` with two poles: `SERVO_EN` and `0V_EN`.** It tells the converter of `SERVO_12V` whether it may
   run.
   - Way of the signal: terminal `STOP` (24 V while nobody asks for a stop), a diode, 22 kΩ, terminal `SERVO_EN`, the
     wire, the converter's enable pin. Beside the converter 4.7 kΩ run from the enable pin to its 0 V.
   - It gives about 4.3 V while no stop is active, and less than 0.3 V after a stop or with a broken wire
     (calculated, with the converter's own 1 MΩ to its input at 48 V).
   - The diode keeps anything on that wire from feeding `STOP` and hiding a stop from the Teensy.
   - A small N-channel MOSFET for at least 60 V holds `SERVO_EN` at 0 V. Its gate hangs on `servo_hold` through 1 kΩ
     and on 3.3 V through 10 kΩ. **So there is no servo power until a running program pulls the pin low.** The program
     does it when both contactors are closed. Before that the bus fills through a resistor that passes 26 W at most,
     and servos that draw power would keep it from filling.
   - Nothing on the board may be able to drive `SERVO_EN` high, except `STOP`.
   - **Check first:** the voltage at which the converter switches on is not verified. If 4.3 V is wrong for it, change
     the 4.7 kΩ.
2. **I2C socket `TOUCH`** on `Wire1`: 3.3 V, 0 V, data, clock, with 2.2 kΩ from each line to 3.3 V. Up to 0.1 A. The
   four-pin plug of Qwiic and STEMMA QT fits most sensor boards.
3. **Light outputs `LIGHT_1` and `LIGHT_2`:** each pin goes through a 74AHCT125 at 5 V and 330 Ω to a three-pin plug
   with 5 V, signal and 0 V. The 5 V for the lights come in on a terminal of their own, `LIGHT_5V`, two poles, 1 A,
   from `ON_5V`. They do not come from the Teensy's 5 V.
4. **Terminals `NECK`, `TAIL` and `BACK`, three poles each,** for the spare wires of the three ports. They end on
   labeled pins beside the header of free pins, so that a short plug-in wire joins any spare wire to any pin. Nothing
   is joined when the board arrives. Later the back uses all three: data and clock of its touch pads, and the signal
   of its lights.
5. **Header with all free pins,** labeled, with 3.3 V, 5 V and 0 V beside them. Together at most 0.1 A.
6. **No servo current, no `SERVO_12V` and no `ON_12V` on the board.** It carries signals.

**Board TR-E-102, supervisor:** nothing changes.

**Wiring of the robot:**

- The converter of `SERVO_12V` gives 9 A (example: Pololu D42V110F12). It sits behind both contactors and takes at
  most 2.9 A at 42 V (calculated). Give its input a fuse of its own, for at least 60 V DC.
- The converter of `ON_5V` gives 6 A (example: Pololu D42V55F5). It sits in front of the contactors and takes at most
  0.8 A at 42 V. Above 30 V its maker asks for an electrolytic capacitor of 33 µF or more at its input: take one for
  at least 63 V.
- `ON_12V` comes from the computer's 12 V converter.
- One fuse for each row of the power table. Fuses, both converters and the hub fit into the box `supply`.
- One USB hub with four ports, powered from `ON_5V`. The voice draws up to 1.5 A: check that the hub passes that to
  one port (not verified). The example is a bare board with solder pads instead of sockets, so four cables are
  soldered to it. If you take one with sockets, check that it still fits into `supply`.
- One plug and one USB cable end at each port, even if nothing hangs on it yet. The robot's halves are the receptacle
  43025-1200 and a USB-C plug.
- On their way to the ports of neck and tail the cables lie in one flat turn of about 40 mm radius, in the boxes
  `slack_front` and `slack_rear`. Clamp them before this turn, not between turn and port: when a foot lets go, 160 mm
  have to follow.
- Inside head and tail no servo takes its plus wire from a controller board, see
  [Data and computing](#data-and-computing).
- The two supply wires of each hind hip leave its cable bracket upward. Turn them inward below z = 50 mm: the free bay
  on the back begins at 58 mm.

## For ROS 2

- **Joints:** names, axes, ranges, speeds and torques stand under `joints` in `robot/expression.yaml`. Lengths there
  are millimeters and angles degrees. ROS wants meters and radians.
- **Rules:** keep all sums of `guard`. Send at least every 0.5 s (`watchdog`), or the controller brings its joints to
  rest.
- **One program for the expression, another for the legs.** The expression program asks for a posture with six
  numbers: `forward`, `left`, `up`, `lean`, `bow`, `twist`. The leg program refuses it while a foot is in the air.
- **The leg program checks all six numbers together.** `posture.range` holds for one motion at a time only.
  [`cad/body/posture.py`](../cad/body/posture.py) turns a posture into joint angles, and its function `tightest` says
  which limit comes first and how far away it is. If a posture goes too far, shorten all six by the same share until it
  fits.
- **After a stop** the servos are off, and the controllers still run. They have to start again from the angles they
  read, not from the last command.
- **After power-on and after a slipped clutch** a module looks for its zero points first, on a command. Until a module
  has them, it refuses every other motion. On the desk stand the head takes this order: jaw shut, nose down, tilt, turn.
  Beside front legs a skin like the animal would meet them on the way. So there the turn goes first, with the mouth shut
  and the nose level or a little up: that leaves it its whole way. Then nose down and tilt follow.

## For the training model

Tell the model this. It then knows the robot that will carry the head. Changes to the training model go to its own
repository in bundles, together with those of the leg (D81).

| What | Today | Tell it |
| --- | --- | --- |
| Neck | nods ±20°, turns ±35° | nods from −25 to 28°, nose down is positive. Turns ±35°. New joint `neck_roll`, ±25° |
| Tail | swings ±24°, lifts ±15° | swings ±24°, lifts from −15 to 30° |
| Jaw, eyelids and brows | fixed, or missing | may stay fixed, they weigh too little to matter. In the head of `cad/head` their axes lie elsewhere |
| Mass | 15.5 kg | 17.4 to 18.6 kg. Draw each place by itself, between nothing and its reserve |
| Where the mass sits | | at the points under `mass.places` |
| Center of mass | 18 mm ahead of the middle | 24 to 28 mm with the planned parts and with the whole reserve. If each place is drawn by itself, it moves between 12 and 32 mm |
| Head and tail while walking | still, or a slow glance | also at their fastest gestures, at random times |

**One thing the neck cannot do:** in the walk the head bobs by 42 mm up and down (simulated in the project's review).
The neck can keep the gaze on a face, but it cannot take out this bob. That has to come from a smoother walk.

## Add something, step by step

The example is a shaker in the back, for a purr that a hand can feel. It works in the same way for a head, a hat or a
sensor. It is only an example: nobody has built it.

1. **Choose the port.** The back port is free, and so is the bay above it: 124 × 100 × 50 mm.
2. **Look up what is left.** The mass table says 0.18 kg for the back. The power table says 1.5 A at 5 V, of which
   0.49 A are taken. The shaker with its amplifier weighs about 120 g and takes up to 0.8 A (estimated). It fits.
3. **Draw it around the port.** Open `cad/body/envelope.step`. Draw a foot plate 5 mm thick with four holes of 5.5 mm,
   60 mm apart across the robot and 50 mm along it, and an opening of 36 × 26 mm in the middle. Screws M5 × 12 then
   reach 7 mm into the port. Stay inside the box `back_bay`.
4. **Wire it.** 5 V from contacts 5 and 6, return on 7 and 8, sound over USB. It moves nothing that can pinch, so it
   may live through a stop. **Anything that moves takes its power from contacts 1 to 4 and nothing else.** A stop
   could not reach it otherwise.
5. **Write it down.** Add it under `parts` in `robot/expression.yaml`. The shaker already stands there as an option.
   Change its `status` to `proposed`, and it counts.

   ```yaml
   purr: {channel: sound, what: "shaker in the back: a purr that a hand can feel", example: "any 25 mm sound exciter",
     place: back, port: back, kg: 0.12, in_model: 0, servo_12v: [0, 0], on_5v: [0.1, 0.8], usd: 40,
     status: proposed, basis: "estimated"}
   ```

6. **Write the tables again and ask the tests.** They add up mass and current, and check all boxes and poses. They need
   the environment of [`cad/`](../cad/README.md#install).

   ```bash
   python -m cad.body.tables
   python -m pytest robot/tests/test_expression.py cad/tests/test_placeholders.py
   ```

   With 0.4 kg instead of 0.12 kg a test fails and says `back: 0.445 kg planned, 0.23 kg reserved`.
7. **Try it on the table first.** Use a supply that you can limit to 5 V and 1 A, and no robot. Then plug it in, press
   the stop button and look: what moves has to lose its force, what glows may go on.
8. **Send it in.** Open a pull request with the drawing, the entry and a picture. Say what you have measured.

## What to add next

In this order, because it is the order in which people notice it:

| | Add | Rough cost | What it uses |
| --- | --- | --- | --- |
| 1 | **The head,** decided and drawn. It tilts, and no other motion says "what is that?" as clearly. Eyes and brows turn the same head from curious to shy | $1,500 | nearly the whole share of the head |
| 2 | **Breathing and postures** of the standing robot. They cost only software | $0 | nothing |
| 3 | **The tail,** decided, not drawn. It says from afar whether the robot is glad | $490 | 0.10 of 0.25 kg, 1.1 A of the tail's 12 V |
| 4 | **Lights along the back** that also work when the computer is off | $15 | 20 g and 0.5 A of the back, one Teensy pin |
| 5 | **Touch pads,** once people may come near | $35 | 40 g, the `TOUCH` socket |

Later options, each checked to fit on its own beside everything planned:

<!-- table: options -->
| Later option | Place | Mass, of what is left there | 12 V, A | 5 V, A | Rough cost |
| --- | --- | --- | --- | --- | --- |
| A frill that swings forward by 15 degrees when alarmed | head | 41 g of 43 g | 0.04 / 0.83 | none | about $90 |
| Small camera in the snout that looks where the head looks | head | 30 g of 43 g | none | 0.2 / 0.25 | about $40 |
| Shaker in the back: a purr that a hand can feel | back | 120 g of 185 g | none | 0.1 / 0.8 | about $40 |
<!-- end -->

## Known weak points

- **The foreleg and the tail are not designed, and the head has no skin yet.** For the tail one arrangement fits and
  moves. Nobody has calculated its strength or tried to build it.
- **Several gaps around head and tail can hurt a finger** until they are covered, see
  [where it pinches](#where-it-pinches).
- **Settling without power has little room.** It depends on friction that nobody has measured.
- **Turning the head has little torque to spare,** see [the joints](#joints-of-head-and-tail).
- **The new chassis has to leave the way free** that the front cables take. A cross tube of the old model runs through
  it.
- **The neck needs a large opening.** It cuts the frill off its root, so the frill hangs at the sides of the skull.
- **The robot may be louder than its voice.** Small geared servos whine when they move fast, and the leg drives add to
  it. Nobody has measured either. The microphones hear both, and echo canceling only removes what the loudspeaker
  plays.
- **Not verified:** the converter's enable voltage, the current that the USB hub passes to one port, the servos' torque
  over minutes, the loudness of the voice, the friction of every servo without power, and that the two halves of the
  port's plug fit together.

## Open questions for the owner

1. **May everything that moves, glows and sounds cost about $2,200 together, instead of the $980 of the November plan?**
   With head, brows and tail, without tax and shipping, estimated. The desk stand of the head is not in it.
   - Yes, with bearings, stops, clutches and breakaway (recommended). The November plan had forgotten them. They are
     there so that a hand or a fall does not break the neck. Nobody has tried that yet.
   - Decide about the tail later, when the body is designed. About $490 less for now. The robot loses nothing, because
     the port stays.
   - A cheaper head: [what it leaves out and what that saves](../cad/head/README.md#what-it-costs).
2. **How near may people come, once the first demos are over?** Today they keep a distance (P8).
   - Always keep the distance (recommended until something else is measured), $0. Touch pads are then not needed, about
     $35 less.
   - Let people touch it later. Head and tail then need soft skin over every gap, lower limits for the servos, and a
     test of every gap with a force gauge. The cost is not calculated. Whoever designs the head has to know it now.

## Repeat the numbers

From the main folder, with the [CAD packages](../cad/README.md) installed, and `pip install mujoco==3.10.0`:

```bash
python -m cad.body.model              # every pose and gesture with its torques, one minute
python -m cad.body.room               # every gap, half a minute
python -m cad.body.pinch              # where head, jaw and tail pinch, half a minute
python -m cad.body.arrangement        # the tail at every angle, a few seconds
python -m cad.head.cables             # the cables of the neck at every angle, some minutes
python -m cad.body.study              # all calculations into cad/body/study.json, 40 minutes
python -m cad.body.tables             # the tables of this page
python -m cad.body.envelopes          # the STEP files
python -m pytest robot/tests/test_expression.py cad/tests/test_placeholders.py
```

The angles come from this project's own leg equations. They agree with the training model within 0.05 mm at the foot,
over 3,000 random postures.
