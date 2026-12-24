# Electrics of the head

**Status, December 2026: designed, calculated and simulated. Not approved for purchase, not bought, not built.**

Two small boards carry everything electric of the head. A board maker makes and fits them, a cable shop makes three
cables, the rest is bought ready-made. Nobody solders and nobody crimps.

- The **head board** sits in the skull with its controller, a Raspberry Pi Pico 2. It drives eight servos, both eyes and
  the lights of the frill, feels touch and hears noise. It goes along when the head moves onto the robot.
- The **stand board** stays in the stand on the desk. It takes 12 V from a desk supply, holds the STOP and the START
  button, and looks to the head like the robot's neck port.

![The head board from above. The nose is on the right.](pictures/TR-H-703-front.png)

For people who design around it, [INTERFACE.md](INTERFACE.md) has all plugs, places and masses. What the head does by
itself, and how to load its program, stands in [firmware/head](../../firmware/head/README.md).

- [Where this stands](#where-this-stands)
- [Safety](#safety)
- [What is joined with what](#what-is-joined-with-what)
- [How STOP works, and its daily test](#how-stop-works-and-its-daily-test)
- [Parts and prices](#parts-and-prices)
- [Order it](#order-it)
- [When the boards arrive](#when-the-boards-arrive)
- [Plug it together](#plug-it-together)
- [What happens if a plug sits wrong](#what-happens-if-a-plug-sits-wrong)
- [Why this controller, and what the eyes can do](#why-this-controller-and-what-the-eyes-can-do)
- [How much each part has to bear](#how-much-each-part-has-to-bear)
- [On the robot](#on-the-robot)
- [Add a moving frill later](#add-a-moving-frill-later)
- [What nobody has checked yet](#what-nobody-has-checked-yet)
- [Change something](#change-something)

## Where this stands

The robot gets its body and learns to walk first. The head is bought and built after that: decision D82 of 24 December
2026 in the [decision log](../../hardware/triceratops_build/DECISION_LOG.md). Until then these boards rest. The program
has [the same section](../../firmware/head/README.md#where-this-stands).

**Finished:** both boards with diagram, layout and the files for the board maker, three cables with the files for the
cable shop, the list of parts with prices, and every step from the first look at a board to the daily test.

**Checked by its author,** calculated and never measured. `python3 -m electrical.head.check` does it all again:

- KiCad's own rules, and diagram, board and list of parts against each other, contact by contact;
- the contacts of the controller against the program;
- every part against what it has to bear, and both converters;
- STOP and START with each part of them broken, and with all 720 ways to wire their buttons.

**Nobody else has checked it yet.** No board maker or cable shop has seen the files, and nobody has asked for an offer.

**Missing:** one list of everything to order for the whole head, and a guide for builders.

**Look at these three first:**

1. **What is still sold, and for how much.** All prices are of December 2026. [parts.yaml](parts.yaml) and the board
   maker's list in [order](order/) name every part. If one is gone, take one with the same values and run the check.
2. **The data sheets** that could not be opened. They are listed under
   [What nobody has checked yet](#what-nobody-has-checked-yet). A board that is ordered before that may have to be made
   twice.
3. **One display with one cable,** [the first step of the order](#1-the-displays-and-one-eye-cable-first). It costs
   little and shows whether contact 1 meets contact 1.

## Safety

- **Keep your hands out of the open head while it moves.** Skull and neck pinch with up to 160 N
  ([docs/expression.md](../../docs/expression.md), calculated), and 78 N already deform a small child's finger. Whoever
  works on the open head presses STOP first and looks at the red lamp: it has to be dark.
- **STOP takes the power from every servo, without any program.** The head then sinks slowly, held by its spring and by
  friction. Eyes and lights stay on. That is meant to be so: it shows that only the servos are off.
- **STOP is not a certified safety function.** Nobody has worked out a performance level for it.
- **Do the daily test below** before other people come near the head.
- **Only the listed supply.** 12 V is safe to touch, the mains side is not: never open the supply. A supply of 19 or
  24 V does not break the boards, and the program refuses to switch the servos on. But the relay's coil gets hot with
  24 V, so pull such a supply out at once.
- **Nothing starts by itself.** After the mains come back, or STOP is released, the servos stay off until somebody
  presses START.

## What is joined with what

```mermaid
flowchart LR
  supply["12 V desk supply"] --> stand
  stop["STOP, two contacts"] --> stand
  start["START"] --> stand
  subgraph desk["in the stand"]
    stand["stand board<br>two fuses, relay, 5 V for the eyes"]
    hub["USB hub"]
    voice["voice board,<br>loudspeaker"]
  end
  laptop["any laptop, if wanted"] <--> hub
  hub <--> voice
  stand == "port, 12 contacts:<br>12 V behind STOP, 5 V" ==> board
  hub <-- "USB" --> board
  subgraph head["in the skull"]
    board["head board<br>with Pico 2"]
    board == "12 V" ==> pitch["nod servo"]
    board == "5 V, made here from the 12 V behind STOP" ==> small["seven small servos"]
    board --> eyes["two round displays"]
    board --> lights["24 lights of the frill"]
    pads["five touch pads"] --> board
  end
```

- **Two separate supplies come through the port:** 12 V behind STOP for all servos, and 5 V that stay on for the
  controller, the eyes and the lights. On the robot the same two lines come from the neck port.
- **The 5 V of the small servos are made in the skull** from the 12 V behind STOP. So no servo gets its power from
  something that stays on after a stop.
- **A second switch on the head board** belongs to the controller. It closes only when the rail has the right voltage,
  and opens when the program ends, hangs or finds something wrong.
- The circuit diagrams: [head board](order/TR-H-703-1-schematic.pdf), [stand board](order/TR-H-713-1-schematic.pdf).

## How STOP works, and its daily test

The relay on the stand board carries the servos' current and holds itself: START closes it once, its own second contact
keeps it closed. The current that holds it runs through both contacts of the red button.

- Contact 1 of the button also carries the servos' current itself. So even a relay whose contacts are welded together
  cannot keep the servos on while STOP is pressed.
- Contact 2 opens the relay. After that only START closes it again.
- All of this is wire, relay and button. No chip and no program is in the way.

**The daily test** takes a minute. Look at the red lamp SERVO POWER on the stand board: it shines through the hole in
the right cheek of the stand. With step 2 the head begins to wake up: keep your hands out of it until step 4.

| Step | Do this | The lamp has to be |
| ---: | --- | --- |
| 1 | Plug the supply in and touch nothing | dark |
| 2 | Hold START | on |
| 3 | Let START go | still on |
| 4 | Press STOP. No joint may push back against a finger now, and the eyes stay on | dark |
| 5 | Leave STOP pressed and press START | dark |
| 6 | Let START go | dark |
| 7 | Turn STOP until it jumps out | still dark |

If one step differs, pull the supply and do not use the head. The table below says what can be broken. All cases
were calculated one by one ([check.py](check.py)):

<!-- made by pages.py: failures -->
| What is broken | STOP cuts the power | Stays off when STOP is released | The daily test shows it in |
| --- | --- | --- | --- |
| STOP 1 always closed | yes | yes | not at all: the other contact does its work |
| STOP 1 never closes | yes | yes | step 2 |
| STOP 2 always closed | yes | yes | not at all: the other contact does its work |
| STOP 2 never closes | yes | yes | step 2 |
| START always closed | yes | **no** | step 1 |
| START never closes | yes | yes | step 2 |
| relay, power always closed | yes | **no** | step 1 |
| relay, power never closes | yes | yes | step 2 |
| relay, hold always closed | yes | **no** | step 1 |
| relay, hold never closes | yes | yes | step 3 |
| both contacts of the relay always closed | yes | **no** | step 1 |
| both contacts of the relay never closes | yes | yes | step 2 |
<!-- end: failures -->

- **No single failure lets the servos run while STOP is pressed.** In four cases the power comes back when STOP is
  released, and each of them shows in the first step of the test.
- **A STOP contact that is stuck closed shows nowhere**, because the other one does its work alone. Once a year press
  STOP, take the supply out and measure both contacts: each has to be open.
- **The six wires of the two buttons may get mixed up.** Of the 720 ways to join them to the six screws 192 work as they
  should. The daily test finds all of the other 528.

## Parts and prices

US dollars before tax and shipping, December 2026. "Read" means that the price was seen in a search result of that day,
the pages themselves were not opened. "Estimated" has no source.

<!-- made by pages.py: bill -->
**In the head, also on the robot**

| Part | Pieces | What | Order, or what fits instead | Each: low / likely / high | Price from | Grams |
| --- | ---: | --- | --- | ---: | --- | ---: |
| TR-H-703 | 2 | Head board, fitted | a board maker files in order/. Made from the files of this folder | $45.00 / 56.00 / 100.00 | [calculated](https://jlcpcb.com/help/article/pcb-assembly-price) | 29 |
| TR-H-704 | 1 | Raspberry Pi Pico 2 with soldered pins | Raspberry Pi SC1632. A Pico 2 with an RP2350, 4 MB of flash and two rows of 20 pins, pointing down. Not the Pico 2 W: its radio takes the pins of lamp and voltmeter. Not the first Pico: too slow for the eyes | $6.60 / 6.60 / 7.99 | [read](https://www.sparkfun.com/raspberry-pi-pico-2-with-headers.html) | 6 |
| TR-H-701 | 1 | Neck cable | a cable shop order/cables.pdf. As drawn | $15.00 / 28.00 / 60.00 | [estimated](https://www.nextpcb.com/cable-assembly-services) | 17 |
| TR-H-707 | 1 | Cable of the pitch servo | a cable shop order/cables.pdf. As drawn | $8.00 / 18.00 / 40.00 | [estimated](https://www.nextpcb.com/cable-assembly-services) | 6 |
| TR-H-702 | 1 | USB cable, USB-C socket to micro-USB plug, 0.3 m | several. Carries data, not only power. The body of the micro-USB plug at most 11 x 8 x 25 mm | $9.11 / 17.89 / 17.99 | [read](https://www.newegg.com/p/181-08FJ-00198) | 12 |
| TR-H-706 | 2 | Cable of an eye, 8 wires, 0.2 m, a JST PH plug at each end | several. JST PH, 2.0 mm, 8 contacts, one to one, wires of 24 to 28 AWG, at most 250 mm long | $1.50 / 4.00 / 20.00 | [estimated](https://elecbee.com/en/product-detail/8-pin-2-0mm-pitch-jst-ph-connector-cables-20cm-26awg_54637) | 5 |
| TR-H-710 | 1 | Wires of the touch pads: JST XH plug, 6 contacts, open ends | several. JST XH, 2.5 mm, 6 contacts, wires of 26 or 28 AWG, 250 to 300 mm | $1.00 / 4.00 / 12.00 | [estimated](https://www.taydaelectronics.com/connectors-sockets/4-pins-jst-xh-2-54-male-connector-with-wire-cable-26awg-30-cm.html) | 4 |
| TR-H-709 | 1 | Copper foil tape, 25 mm wide, glue that conducts, 1 m or more | Adafruit 1127. At least 25 mm wide. The glue conducts, so that nobody has to solder | $6.00 / 12.00 / 25.75 | [estimated](https://www.adafruit.com/products/1127) | 2 |
| TR-H-708 | 1 | Light strip WS2812B, 30 lights in 1 m, with wires at its start | Adafruit 2538. WS2812B or SK6812 with three colors, 5 V, 10 mm wide, 24 lights in one piece, three wires already soldered to its start | $5.00 / 9.95 / 28.00 | [read](https://adafruit.com/product/2538) | 12 |
| | 7 | Cables that come with the servos | | | | 16 together |
| | | **together** | | **$144 / 216 / 432** | | **115** |

**Only in the stand**

| Part | Pieces | What | Order, or what fits instead | Each: low / likely / high | Price from | Grams |
| --- | ---: | --- | --- | ---: | --- | ---: |
| TR-H-713 | 2 | Stand board, fitted | a board maker files in order/. Made from the files of this folder | $28.00 / 36.50 / 65.00 | [calculated](https://jlcpcb.com/help/article/pcb-assembly-price) | 54 |
| TR-H-711 | 1 | Stand cable | a cable shop order/cables.pdf. As drawn | $10.00 / 30.00 / 65.00 | [estimated](https://www.nextpcb.com/cable-assembly-services) | 32 |
| TR-H-712 | 1 | USB cable, USB-A plug to USB-C plug, 0.5 m | any. Carries data. From the hub to the port of the head | $3.00 / 6.00 / 12.00 | estimated | 18 |
| TR-H-714 | 1 | Desk supply 12 V, 6.67 A | Mean Well GST90A12-P1M. 12 V and at least 5 A, tested for safety, round plug 5.5 / 2.5 mm with plus in the middle | $28.00 / 30.80 / 46.00 | [read](https://www.jameco.com/z/GST90A12-P1M-MEAN-WELL-12-Volt-6670mA-80-Watt-3-Wire-Regulated-Switching-Desktop-Power-Adapter-2-5mm-Plug-Level-VI_2223460.html) | 400 |
| TR-H-721 | 1 | Mains cord with a C13 plug and earth | any. For your country's sockets, three wires | $3.00 / 6.00 / 10.00 | estimated | 150 |
| TR-H-720 | 1 | Blade fuses of the size ATO: two of 5 A, two of 2 A | Littelfuse 0287005.PXCN, 0287002.PXCN. Size ATO (19 mm wide), as in cars. Not the smaller MINI | $0.50 / 5.00 / 10.00 | [estimated](https://www.lcsc.com/product-detail/Automotive-Fuses_Littelfuse-0287005-PXCN_C142682.html) | 3 |
| | | **together** | | **$100 / 151 / 273** | | **657** |

Notes:

- TR-H-703: The maker fits at least two. One is your spare.
- TR-H-704: SparkFun DEV-29127. Waveshare's RP2350-Plus-M has the same pins, but a USB-C socket: another USB cable then.
- TR-H-701: That shop makes single pieces. No quote asked for yet.
- TR-H-707: In the same order as the neck cable.
- TR-H-702: Low: one of a pack of two. Look for the words data and sync: some of these cables only charge. If the sleeve
  of the plug is too long, it presses against the front edge of the board.
- TR-H-706: Sold ready-made in two kinds, straight and crossed. README.md shows how to find the right one before you
  order. High: made by the cable shop.
- TR-H-710: A shop there asks $0.29 for one with 4 contacts and 0.3 m.
- TR-H-709: High: the roll of 15 m, $25.75 at jameco.com. A short roll of another maker is enough. Grams: five pads of
  30 x 30.
- TR-H-708: 24 lights take 0.8 m. Pull it out of its clear sleeve: the sleeve weighs more than the strip. For a shorter
  edge take 60 lights in 1 m. Whether wires are soldered on was not seen.
- TR-H-713: In the same order as the head board. One is your spare.
- TR-H-711: Low: nine leads Molex 79758-0012, 300 mm, with sockets already on both ends, and two housings. You push them
  in yourself.
- TR-H-714: Its smaller sister GST60A12-P1M (5 A) is enough by calculation. The end P1J means a plug of 5.5 / 2.1: it
  does not fit. Stays outside the stand.
- TR-H-720: $0.07 each there, from five pieces. A box from a car shop has both. One of each is a spare.
<!-- end: bill -->

- Servos, displays, half balls, buttons, voice board, loudspeaker and hub stand in the list of the
  [skeleton](../../cad/head/README.md).
- **Grams** are calculated from the drawings and from typical masses of the parts. Everything in the first table counts
  against what the head may weigh on the robot. Nothing of the second table ever goes there.

**A cheaper version** saves about $61 and stays the same head:

| Leave out or change | Saves | What is lost |
| --- | ---: | --- |
| Light strip, copper foil, touch cable | $26 | No lights along the frill, no reaction to a hand. Both can come later: their plugs stay free |
| Make the stand cable yourself from nine ready-made leads and two housings, as noted in the list | $20 | You push 18 contacts into housings and test each wire. **One wrong contact can put 12 V onto the 5 V line and kill controller and eyes** |
| Another 12 V supply of 5 A with a safety mark (UL, TÜV) and the right plug | $15 | Nothing, if the mark is real |

**More can be saved at the servos and the stand:** the [skeleton's page](../../cad/head/README.md#what-it-costs) has a
list of its own. Boards and program are ready for the smaller servos that it names for turn and tilt.
[firmware/head](../../firmware/head/README.md#change-something) says how to tell the program.

## Order it

**Not now:** the robot learns to walk first ([Where this stands](#where-this-stands)). When it is time, look at prices
and parts again. This is a first version that nobody has built, so order one set, not ten.

### 1. The displays and one eye cable first

The eye cable has the same plug at both ends, and shops sell two kinds that look alike. The head needs the one in which
contact 1 goes to contact 1.

1. Lay the cable flat on the table, without a twist. Each plug has two small ribs on one of its broad sides.
2. **Right:** one plug shows its ribs, the other one hides them. **Wrong:** both show them, or both hide them. Then
   contact 1 goes to contact 8.
3. Check it on the display as well, because its maker does not say which of its contacts counts as the first. Plug the
   cable into the display. Set a multimeter to resistance. The wire that sits at the word GND has to come out at the
   **second** contact of the free plug, seen from its contact 1. A small triangle on the plug marks contact 1.

A cable of the wrong kind breaks nothing: the eye stays dark (reasoned from the diagram, not tried). With a needle you
can also free the eight contacts of one plug and put them back in the other order.

### 2. Both boards, fitted

Every board maker that also fits parts can make them. Two that suit:

| | JLCPCB, China | A maker in the US, for example MacroFab or Screaming Circuits |
| --- | --- | --- |
| Price | the table below | several times as much (estimated). Their pages answer with a price after you load the files |
| Smallest number | five bare boards, two of them fitted | one |
| Time (estimated) | two to three weeks with shipping | two to four weeks |
| Duty for the US | reckon with up to 40 % of the value. The rules changed several times in 2026, and [the maker's own page](https://jlcpcb.com/help/article/us-tariff-policy-faq) says what counts today | none on the boards |

<!-- made by pages.py: fitted -->
| Of five boards of each kind | TR-H-703 | TR-H-713 | together |
| --- | ---: | ---: | ---: |
| 2 fitted, 3 bare | $112 | $73 | $185 |
| 5 fitted | $155 | $122 | $277 |
<!-- end: fitted -->

The prices are calculated from the maker's public fees ([source](https://jlcpcb.com/help/article/PCB-Assembly-FAQs),
seen in a search on 24 December 2026) and the parts' prices of 22 December 2026. The prices of the bare boards are from
memory. Two fitted boards of each kind give you one spare of each.

**At JLCPCB, once for each board:**

1. Load `order/TR-H-703-1-gerber.zip` on the page for a new order. For the stand board it is `TR-H-713-1-gerber.zip`.
2. Tick these boxes. Leave everything else as it is.

   | Box | Head board TR-H-703 | Stand board TR-H-713 |
   | --- | --- | --- |
   | Base material | FR-4 | FR-4 |
   | Layers | 4 | 2 |
   | Dimensions | 80 × 50 mm | 100 × 70 mm |
   | Quantity | 5 | 5 |
   | **Thickness** | **1.2 mm**, not the usual 1.6 | **1.2 mm** |
   | Color | green | green |
   | Surface | lead-free HASL, or ENIG | lead-free HASL, or ENIG |
   | Outer copper | 1 oz | 1 oz |
   | Their order number on the board | "Remove", or let them choose a place | the same |

3. Switch **PCB Assembly** on. Choose the economic service, parts on the **top** side, **2** pieces, and "Confirm parts
   placement: yes". If the page offers only the dearer standard service, look at the price again before you go on.
4. Load `…-parts.csv` as BOM and `…-placement.csv` as CPL.
5. The page now lists every part. All of them need a tick. If one is sold out, the last column of the parts list says
   what may take its place. "no" means: nothing. Then wait, or ask us in an issue.
6. **Look at the preview, part by part.** Chips and diodes can sit turned by 90 or 180°, because each maker counts turns
   from another start. Compare it with [the picture](pictures/TR-H-703-front.png) and with the red dots in
   `…-drawing.svg`, which mark contact 1:

   | Look at | It has to look like this |
   | --- | --- |
   | chips U1 to U6 | the dot or the bevel of the chip at the red dot |
   | Q1 | its wide metal tab on the one large silver field |
   | Q2 | its three legs on the three small fields |
   | D1 to D11 | the bar on the diode, or the green mark of the lamp, at the side with the printed bar |
   | C7, C9, C10 (stand board: C5, C6) | the black mark of the can away from the printed + |
   | plugs J1 to J11 | opening at the edge of the board, looking outward |

   A part that is wrong can be turned in the preview. Look twice at U1, U2, U3, Q1 and Q2: for these the two lists of
   angles that we compared did not agree, or did not name them.
7. In the field for remarks write: "J10 looks 0.5 mm over the edge of the board, that is intended. All connectors are to
   be fitted. Do not wash the button SW1 and the microphone MK1."

**What they often ask back,** and the answer:

| Question | Answer |
| --- | --- |
| A part stands over the edge | intended (plugs, terminals, round socket) |
| Printed words are cut at the edge | fine |
| May we add rails or tooling holes? | yes, if they break them off again |
| Please confirm the polarity of … | the drawing has the red dot at contact 1. For diodes and lamps that is the bar, the cathode |
| May we take another part? | the last column of the parts list |

**At any other maker** send the four files of the board and ask for the same table of boxes. Say: "Placement angles were
made for JLCPCB. Please check them against the red dots of the drawing."

### 3. Three cables

Send [order/cables.pdf](order/cables.pdf) to a cable shop. It has everything that they need: housings, contacts, wires,
colors, lengths and the test. Ask for one piece of each cable.
[NextPCB](https://www.nextpcb.com/cable-assembly-services) makes single pieces, other shops do too. We have not asked
anybody for a price yet.

### 4. The rest

From the list above. Look at two things:

- The USB cable has to say "data" or "sync". Some cables of this kind only charge.
- The Pico 2 has to come with its pins soldered on, pointing down. The word is "with headers".

## When the boards arrive

You need a multimeter and an hour. **Leave the controller, the servos and the eyes in their bags.** Do it on wood or
paper, not on metal.

### 1. Look

Compare each board with its picture. Every part there? Every bar and every dot at its place? Any two contacts joined by
a blob, above all at U2, U3 and U5? Is each plug pressed flat onto the board?

### 2. Measure with everything unplugged

Set the multimeter to resistance. Black probe on 0 V, red probe on the test point, wait five seconds. All values are
calculated from the resistors. Chips can make the real one lower, but never less than a tenth of it.

| Board | From | To | Has to be about | Stop if less than |
| --- | --- | --- | ---: | ---: |
| Stand | TP1, 12 V behind the plug | TP5 | more than 10 kΩ | 1 kΩ |
| | TP2, behind the fuse of the servos | TP5 | more than 10 kΩ | 1 kΩ |
| | TP3, 12 V behind STOP | TP5 | more than 10 kΩ | 1 kΩ |
| | TP4, 5 V for the eyes | TP5 | 20 kΩ | 2 kΩ |
| Head | TP1, 12 V behind STOP | TP6 | 57 kΩ | 6 kΩ |
| | TP2, 12 V behind the head's own switch | TP6 | more than 10 kΩ | 1 kΩ |
| | TP3, 5 V for the servos | TP6 | 10 kΩ | 1 kΩ |
| | TP4, 5 V for the eyes | TP6 | more than 10 kΩ | 1 kΩ |
| | TP5, 3.3 V | TP6 | 2 to 20 kΩ | 200 Ω |

Less than that means a short circuit. Do not give power to that board: use the spare, and look for a blob of solder.

### 3. First power: the stand board alone

1. Put the fuses in: 5 A into SERVOS, 2 A into EYES. Join STOP and START to their terminals: the two wires of one
   contact go to one terminal, which of them where does not matter. STOP has the two contacts that conduct while it is
   **not** pressed.
2. If you have a supply with an adjustable limit, set it to 12.0 V and 0.3 A and use it. Otherwise take the desk supply:
   the two fuses are the limit.
3. Plug it in. The green lamps "12 V" and "5 V EYES" light up. Black probe on TP5:

   | At | Before START | After START | After STOP |
   | --- | ---: | ---: | ---: |
   | TP1, TP2 | 11.4 to 12.6 V | the same | the same |
   | TP3 | 0 V | 11.4 to 12.6 V | 0 V |
   | TP4 | 4.95 to 5.3 V | the same | the same |

4. Do the daily test from above, all seven steps.

### 4. The head board without its controller

1. Pull the supply. Join the two boards with stand cable and neck cable. Nothing else is plugged in.
2. **Plug the supply in and press START.** Black probe on TP6 of the head board:

   | At | Has to be |
   | --- | ---: |
   | TP1 | 11.4 to 12.6 V |
   | TP4 | 4.8 to 5.3 V |
   | TP2, TP3, TP5 | below 0.3 V. The controller is missing, so its switch stays open |
   | Long socket beside EYE RIGHT, second contact from the word USB | 4.4 to 5.1 V, the controller's supply |
   | The same socket, ninth contact from the word USB | 1.9 to 2.3 V, how it measures the 12 V |
   | The other 38 contacts of both long sockets, one after the other | below 0.3 V |

   A higher voltage at any of them would kill the controller. Then stop here and look for the fault.
3. Pull the supply.

### 5. The controller

1. Load the program into the Pico 2 first, while it lies on the desk: [how](../../firmware/head/README.md).
2. **Push it into the sockets with its USB socket over the word USB.** Turned round, it may die. All 40 pins have to be
   in.
3. Plug both eyes in, then the supply. Both eyes light up. If one stays dark, its cable is of the wrong kind.
4. Join the USB cable to a computer that is [set up](../../firmware/head/README.md#set-up-the-computer). Ask the head
   how it is, in the folder `firmware/head/python`:

   ```bash
   python3 -m trike_head_link
   ```

   It says "OFF on the STAND". Without servos it is normal that no joint answers.
5. **Servo voltage:** hold the small button SET for two seconds. The eyes ask for the first servo. Press START, but plug
   nothing in. Both red lamps of the head board light up. TP2 has 11.4 to 12.6 V, TP3 has 4.95 to 5.3 V. Press STOP:
   both lamps go dark. Hold SET again for two seconds to leave this.
6. **Touch:** put a finger on contact 1 of the plug TOUCH and run the program again. The number behind "snout" goes up.
   The same for contacts 2 to 5.
7. **Ear:** `python3 -m trike_head_link watch`, then clap. It says NOISE.
8. **Lights:** screw the three wires of the strip into LIGHTS: 5V, DATA, 0V. They light up when the supply is in.

### 6. If a value is wrong

| What you see | Look here |
| --- | --- |
| Stand: no green lamp | the supply. Its plug has plus in the middle. The fuse of the eyes |
| Stand: TP1 fine, TP2 dead | the fuse SERVOS |
| Stand: START does nothing | the wires of the buttons. Both contacts of STOP have to conduct while it is not pressed |
| Stand: the lamp goes dark as soon as START is let go | STOP 1 and START mixed up, or the relay |
| Head: TP1 and TP4 dead, stand board fine | a cable: measure it from contact to contact with its drawing |
| Head: TP2 stays at 0 V in step 5 | the controller sits wrong, or its program is not loaded |
| Head: TP2 fine, TP3 wrong | U1, L1, D3 and the parts around them. Use the spare board |
| Eyes say HIGH VOLTS or LOW VOLTS | the supply. Below 9.5 V or above 14 V the head refuses |
| The computer does not see the head | the USB cable only charges, or the program is not loaded |

## Plug it together

**First press STOP and pull the supply.** The skeleton's guide says when which part goes in. The electric order is:

| Order | From | To | |
| ---: | --- | --- | --- |
| 1 | nod servo | PITCH 12V | the only plug with another shape. The second socket of this servo gets the blind plug |
| 2 | turn, tilt, jaw | MIDDLE | one after the other in a chain, in any order |
| 3 | left lid and brow | LEFT | |
| 4 | right lid and brow | RIGHT | |
| 5 | touch cable | TOUCH | the bare end of each wire lies under the copper foil. PAD1 snout, PAD2 brow, PAD3 and PAD4 cheeks |
| 6 | strip | LIGHTS | the end with the arrow pointing away from the wires is its start |
| 7 | eyes | EYE LEFT, EYE RIGHT | |
| 8 | neck cable | PORT | |
| 9 | USB | the Pico's socket | |

New servos have to get their numbers first, one after the other: the eyes say which one and what to do. See
[firmware/head](../../firmware/head/README.md).

## What happens if a plug sits wrong

| Mistake | What happens |
| --- | --- |
| Small servo on PITCH 12V | does not fit. **With force or with a self-made cable the servo dies of 12 V** |
| Pitch cable TR-H-707 used for a small servo | the same: it dies. The cable carries the red label that the cable shop puts on |
| Nod servo on a 5 V plug | "SERVO 11 NO ANSWER". Nothing breaks |
| LEFT, MIDDLE, RIGHT and SPARE mixed up | nothing: they are one line |
| Two small servos built in at each other's place | nothing breaks. Two lids: "NO STOP" or "BEYOND STOP". Two brows, or jaw and brow: the head lives, but its face is wrong. [They can swap their numbers](../../firmware/head/README.md#give-new-servos-their-numbers) |
| Eyes mixed up | each eye shows the picture of the other one: they squint |
| Eye cable of the wrong kind | that eye stays dark |
| Controller turned round | **it may die**: 5 V reach one of its pins. Its USB socket belongs over the word USB |
| Servo plug in TOUCH | nothing: no power there |
| 5V and 0V of the strip mixed up | the strip may die, the fuse on the board holds the current down |
| DATA of the strip in 5V or 0V | the strip stays dark |
| Port plug turned or shifted | does not fit |
| Supply of 19 or 24 V | the eyes work, "HIGH VOLTS" stands on them after START, the servos stay off. Pull it out |
| Supply with minus in the middle | nothing happens at all: a transistor blocks it |
| Supply of 9 V or less | "LOW VOLTS", or the relay does not pull |

Each case was thought through or calculated from the diagram, none was tried.

## Why this controller, and what the eyes can do

Two round displays need 25 or more new pictures a second, or a glance looks jerky. The OpenRB-150 of the first plan
cannot do it:

<!-- made by pages.py: eyes -->
| Controller | Room for a whole picture | Sending | Painting | Pictures a second | Controllers and displays | New program | |
| --- | --- | ---: | ---: | ---: | ---: | --- | --- |
| [OpenRB-150](https://www.robotis.us/robot-parts/) | **no**, 32 of 115 KB | 154 ms | 250 ms | **2** | $59 | Arduino IDE | Even with nothing to paint, and with its wire at the chip's limit of 24 MHz instead of the 12 of its library, it would be 13 |
| [Raspberry Pi Pico 2](https://www.sparkfun.com/raspberry-pi-pico-2-with-headers.html) | yes | 25 ms | 21 ms | 41 | $37 | copy one file onto a drive | Its second core only paints. **Chosen** |
| [Teensy 4.1](https://pjrc.com/store/teensy41_pins.html) | yes | 25 ms | 8 ms | 41 | $64 | a loader program of its maker | More than enough, but dearer. Cycles taken as on the Pico 2 |
| [one Waveshare RP2350-LCD-1.28 in each eye, a Pico 2 for the servos](https://waveshare.com/RP2350-LCD-1.28.htm) | yes | 25 ms | 11 ms | 41 | $43 | copy three files onto three drives | 4 wires to each eye instead of 8, but three programs that must agree |
<!-- end: eyes -->

- Sending and painting are calculated for the display's 240 × 240 dots of 16 bits. The painting times come from the
  firmware's own painter, run in emulators of both kinds of processor (simulated, not measured).
- The program shows **30 pictures a second** in each eye, so a quarter of the time stays free. The servos hang on the
  other processor core: a glance never waits for a servo.
- The OpenRB-150 has a second flaw here: it feeds the servos from its own supply, so a stop would have to take the
  controller's power too, and the eyes would go dark.
- **Tearing.** The display draws its picture anew about 60 times a second and does not say when. If a new picture comes
  in meanwhile, one of these 60 shows half of the old and half of the new one. That is only seen while the pupil moves:
  in ten minutes of idle life about 500 of 18,000 pictures moved it by more than 2 dots, the farthest by 58 of 240
  (simulated). Each of them can show a cut for 1/60 s, in the middle of a glance. The displays have no wire that would
  prevent it.
- **Daylight.** Makers state 200 to 400 cd/m² for such displays. In a room that is plenty. Outside it is not, as the
  picture shows: in the shade the iris is dark, in the sun the eye is a black ball. **There lids and brows alone carry
  the mood**, and they are drawn in the same angles in all three rows:

![Five moods in a room, in the shade and in the sun](../../firmware/head/pictures/daylight.png)

## How much each part has to bear

The tightest places of both boards. A factor of 1.00 means: exactly at the limit. We ask for 1.25 where heat or current
counts, for less where the board itself holds a voltage, and for 1.00 where something has to go wrong first. Every part
of both boards is in the check, not only these:

<!-- made by pages.py: loads -->
| Part | What | Load | Allowed | Factor | We ask for |
| --- | --- | ---: | ---: | ---: | ---: |
| TR-H-703 U4 | supply | 5.25 V | 5.5 V | 1.05 | 1.04 |
| TR-H-703 U1 | current out | 4.5 A | 5 A | 1.11 | 1.10 |
| TR-H-703 R14 | heat, 12 V on DATA of a small servo | 0.49 W | 0.25 W | 0.51 | 0.50 |
| TR-H-703 D4 | voltage before it takes current | 5.25 V | 6 V | 1.14 | 1.10 |
| TR-H-703 D10 | voltage before it takes current | 5.25 V | 6 V | 1.14 | 1.10 |
| TR-H-713 D7 | voltage before it takes current | 5.25 V | 6 V | 1.14 | 1.10 |
| TR-H-713 F1 | fuse of 5 A | 3.78 A | 5 A | 1.32 | 1.25 |
| TR-H-703 D1 | voltage, a 24 V supply | 25.2 V | 26.7 V | 1.06 | 1.00 |
| TR-H-713 D2 | voltage, a 24 V supply | 25.2 V | 26.7 V | 1.06 | 1.00 |
| TR-H-703 F1 | lights, warm skull | 0.8 A | 0.858 A | 1.07 | 1.00 |
| TR-H-703 L1 | highest current | 4.7 A | 6.5 A | 1.38 | 1.25 |
| TR-H-703 R18 | heat, 12 V on DATA, pitch | 0.223 W | 0.25 W | 1.12 | 1.00 |
| TR-H-713 J5 | SERVO_12V, limit of the robot's neck port | 3.78 A | 5.5 A | 1.46 | 1.25 |
| TR-H-713 R2 | heat, a 24 V supply | 0.0792 W | 0.1 W | 1.26 | 1.00 |
<!-- end: loads -->

- **The row with 0.51** is a fault that cannot happen with plugs that fit: 12 V on the data wire of a small servo. The
  resistor R14 gets too hot then and may have to be replaced. It protects the controller.
- **The small servos may draw 4.5 A together**, because the firmware shares this among them. The converter gives 5 A.
- **Both 5 V converters** hold their voltage without swinging. The usual rule asks for 45°, and 35° in the worst case:

<!-- made by pages.py: converters -->
| Converter | Crossover | Phase margin | In the worst case |
| --- | ---: | ---: | ---: |
| head board, no servo joined | 9.1 kHz | 47° | 39° |
| head board, servos quiet | 5.9 kHz | 54° | 42° |
| head board, servos pull | 5.8 kHz | 55° | 44° |
| stand board, eyes and lights | 7.9 kHz | 48° | 39° |
<!-- end: converters -->

## On the robot

Take the head off the stand: four screws, one plug, one USB plug. On the robot the same plug and the same USB cable wait
at the neck port. Nothing is set or loaded anew:

- The stand joins contact 10 of the port to 0 V through 10 kΩ. On the robot this contact is open. So the head knows
  where it sits. A broken wire looks like the robot, and there it waits for the computer.
- On the robot the head never moves by itself after START. It waits until the robot's computer wakes it, and settles
  when the computer falls silent.
- The robot's emergency stop takes the 12 V of the port away, as the STOP of the stand does. The eyes stay on there too.
- The stand, its board, the supply, the buttons, the loudspeaker and the voice board stay on the desk.

## Add a moving frill later

Nothing is built in for it yet, but nothing stands in its way:

1. **Servos:** two XL330-M288, one in each root of the frill. The skeleton's
   [INTERFACE.md](../../cad/head/INTERFACE.md) says which room the frill has to keep free for them.
2. **Wires:** hang both on the plug SPARE, one after the other. It has 5 V and the same data line as the other servos.
3. **Numbers:** 19 and 20 are free for `left_frill` and `right_frill`.
4. **Program:** add the two joints with range, stops and speed to [expression.yaml](../../robot/expression.yaml), with
   number and force to [head.yaml](../../firmware/head/head.yaml), and how far the servo turns to
   [drive.yaml](../../cad/head/drive.yaml). Give every mood in head.yaml an angle for the frill, as it has one for the
   brows, and hand it on in [life.cpp](../../firmware/head/core/src/life.cpp) in the same way. Then run the generator
   and the tests.
5. **Power:** the 5 V converter stays as it is. The firmware then shares its 4.5 A among nine small servos instead of
   seven.
6. **Weight:** two servos of 18 g with levers and cables. [docs/expression.md](../../docs/expression.md#mass) says how
   much the head may still gain on the robot. The frill just fits into that, and nothing else does then.

## What nobody has checked yet

- **Everything that only a real board shows:** heat, noise of the converters, the current of eight real servos, the
  sensitivity of the touch pads through a real skin, the microphone beside running servos.
- **Data sheets that were not within reach of this work.** Before you order, compare these with the maker's own page:
  - Texas Instruments TPS5450 and TPS5430: the values of the output filter;
  - JST PHDR-08VS and Molex 43020-1200, 43025-1200: housings, contacts and wire sizes in `order/cables.pdf`. The numbers
    of the crimp contacts there are from memory;
  - IDEC YW1B-V4E02R: how much 12 V DC its contacts may switch. They have to carry 3.8 A;
  - the relay TE RT424012: how warm its coil may get with a wrong supply of 24 V;
  - the microphone and the screw terminals: distance of their pins.
- **Which contact of the display counts as the first.** The test above finds out.
- **The angles at which a board maker puts the parts down.** The preview shows them.
- **Parts without a picture.** The 3D pictures leave out what KiCad has no model for: the plugs J1, J6 and J11, the
  button SET, the microphone and the fuse of the lights on the head board, the round socket, both fuse holders and the
  port on the stand board. They are in the parts list and in the drawing.
- **Prices** without a source, and what the cable shop asks.

## Change something

Everything comes from text files. Nobody draws by hand:

| File | What stands there |
| --- | --- |
| [circuit.yaml](circuit.yaml) | every part, every wire, every place on both boards, and why |
| [parts.yaml](parts.yaml) | bought parts and cables with price, source and grams |
| [board.py](board.py), [schematic.py](schematic.py) | make the KiCad files from it |
| [check.py](check.py) | proves diagram, board and data equal, runs KiCad's rules, calculates loads, converters, STOP |
| [order.py](order.py), [bill.py](bill.py) | make the files for board maker and cable shop |
| [eyes.py](eyes.py), [pages.py](pages.py) | make the tables of this page |

```bash
sudo apt update && sudo apt install python3-yaml python3-pytest
python3 -m electrical.head.check           # what needs KiCad 9 is left out if it is missing, and it says so
python3 -m pytest electrical/head
python3 -m electrical.head.pages           # after a change: writes the tables of this page anew
```

KiCad finds no error in the diagrams and on the boards. Three kinds of its warnings stay, and all of them are about
printed outlines, not about copper: plugs reach over the edge of the board, so their outline ends there. Outlines of two
neighbors touch. And an outline may cross a soldered pad, where the maker leaves the print out. `check.py` accepts
nothing else.

After a change of a part or a place, KiCad 9 is needed, and for the cable shop's files `python3-matplotlib`:

```bash
python3 -m electrical.head.schematic
python3 -m electrical.head.board TR-H-703 --route      # tracks as well. Takes some minutes and a C++ compiler
python3 -m electrical.head.order                       # files for the board maker, and the diagrams as PDF
python3 -m electrical.head.bill --cables               # files for the cable shop
```

The boards may be opened and changed in KiCad by hand, too. But the next run of `board.py` writes them anew from
`circuit.yaml`.
