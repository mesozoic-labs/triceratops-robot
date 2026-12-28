# The circuit board TR-E-101-102: order it, test it

**Status, 24 December 2026: designed and checked on the computer. Nothing is approved for purchase, nothing has been
ordered, built or measured. The first boards that somebody orders are the first ones that exist.**

One printed circuit board carries the two circuits that leg and robot need between the computer and the power:

- **TR-E-101, the controller,** the right half: sockets for a Teensy 4.1 (the small computer that runs the control
  program), three CAN lines to the drives, and all inputs and outputs.
- **TR-E-102, the supervisor,** the left half: it holds no program. It lets go of the power when the program hangs, when
  the voltage gets too high, or when the program asks for it.

A board maker makes the board and solders all parts onto it. You plug in the Teensy and the cables. You solder nothing.

![The finished board, drawn from the design](order/TR-E-101-102-A-top.png)

| You want to | Go to |
| --- | --- |
| order boards | [Before you order](#before-you-order), [Order at JLCPCB](#order-at-jlcpcb), [A maker in the United States](#a-maker-in-the-united-states) |
| know what it costs | [Price](#price), [Shipping and duty](#shipping-and-duty) |
| test a board that has arrived | [When the boards arrive](#when-the-boards-arrive) |
| find out why a value is wrong | [When a value is wrong](#when-a-value-is-wrong) |
| know what a wrong wire does | [What each terminal survives](#what-each-terminal-survives) |
| know why the board is as it is | [`../boards.md`](../boards.md) |
| change the board | [Change something](#change-something) |

## The files

| File | What it holds | Who needs it |
| --- | --- | --- |
| [`order/TR-E-101-102-A-gerber.zip`](order/TR-E-101-102-A-gerber.zip) | copper, lacquer, print and holes | the maker, for the bare board |
| [`order/TR-E-101-102-A-parts.csv`](order/TR-E-101-102-A-parts.csv) | parts list: maker, part number, supplier's number, quantity, places, what may be fitted instead | the maker, for the parts |
| [`order/TR-E-101-102-A-placement.csv`](order/TR-E-101-102-A-placement.csv) | where each part goes and how it is turned | the maker, for the parts |
| [`order/TR-E-101-102-A-drawing.pdf`](order/TR-E-101-102-A-drawing.pdf) | one page: the board in its real size, with a red dot at every pin 1 | you, to compare with the maker's preview |
| [`order/TR-E-101-102-A-top.png`](order/TR-E-101-102-A-top.png), [`-bottom.png`](order/TR-E-101-102-A-bottom.png) | the finished board from both sides | you |
| [Circuit of the controller](../../docs/guide/images/boards/circuit-controller.svg), [of the supervisor](../../docs/guide/images/boards/circuit-supervisor.svg) | how the parts are joined. A browser opens them | you, when you look for a fault |
| `TR-E-101-102.kicad_pro` and the files beside it | the design itself. [KiCad 9](https://www.kicad.org) opens it, a free program | CircuitHub, and everybody who changes the board |
| [`board_test/`](board_test/) | test program for the Teensy | you, when the board has arrived |

The letter **A** is the revision. It is printed on the board as well. Files and boards with different letters do not
belong together.

## Before you order

1. **Try this first: a Teensy behind the USB isolator. The two cost about $49, and you need both anyway.** In the box
   the USB cable runs through an isolator, so that a fault on the 48 V side cannot reach your computer. Nobody in this
   project has tried whether a Teensy 4.1 works behind it: the usual isolator holds the chip ADuM3160, which passes 12
   Mbit/s, and the Teensy begins with 480. If you have built the motor rig, you know the answer, because it uses the
   same pair. If not, take the Teensy from the table below ($35.95) and `USB-ISOLATOR` from the
   [list of the rig](../rig/README.md) ($12.99). Load any program into the Teensy, with its cable straight in the
   computer. Then put the isolator between them. The computer must find the Teensy's port again. **If it does not, this
   board stays as it is:** the isolator is not on it, and the cable can go straight into the Teensy, as in the tests
   below. The box then needs an isolator for 480 Mbit/s, $60 to $70. The rig's page
   [names one](../rig/README.md#what-nobody-has-checked-yet).
2. **How many?** Order **two fitted boards** for a leg. One goes into the box. The other one is the spare, and the one
   you compare with when a value looks wrong. Order five when robot and leg box each get a board. The maker makes five
   bare boards in any case, so the first fitted one is the expensive one.
3. **Is this the newest revision?** Download the files again on the day you order.
4. **Look at the parts that are rare.** The supplier's catalog was read on the day that the table names. If one of these
   is sold out, the last column says what may be fitted instead. "Ask first" means: do not replace it on your own. Open
   an issue in this repository. The same words stand in the parts list, in the column "Substitute".

<!-- made: stock -->

| Part | LCSC number | Needed for each board | In stock on 2026-12-22 | Substitute |
| --- | --- | --- | ---: | --- |
| KF2EDGKM-3.81-9P | C441125 | 1, on the cable | 69 | Phoenix Contact MC 1,5/n-GF-3,81 with its own plug |
| KF2EDGKM-5.08-5P | C441141 | 1, on the cable | 335 | Phoenix Contact MSTB 2,5/n-GF-5,08 with its own plug |
| KF2EDGRM-3.81-9P | C441275 | 1, on the board | 395 | Phoenix Contact MC 1,5/n-GF-3,81 with its own plug |
| KF2EDGRM-5.08-5P | C441291 | 1, on the board | 430 | Phoenix Contact MSTB 2,5/n-GF-5,08 with its own plug |
| KF2EDGRM-3.81-8P | C441274 | 1, on the board | 457 | Phoenix Contact MC 1,5/n-GF-3,81 with its own plug |
| KF2EDGKM-5.08-6P | C441142 | 1, on the cable | 470 | Phoenix Contact MSTB 2,5/n-GF-5,08 with its own plug |
| KF2EDGK-3.81-7P | C440863 | 1, on the cable | 501 | Phoenix Contact MC 1,5/n-G-3,81 with its own plug |
| KF2EDGKM-3.81-8P | C441124 | 1, on the cable | 623 | Phoenix Contact MC 1,5/n-GF-3,81 with its own plug |
| KF2EDGRM-5.08-6P | C441292 | 1, on the board | 627 | Phoenix Contact MSTB 2,5/n-GF-5,08 with its own plug |
| L293DD013TR | C21610 | 1, on the board | 982 | ask first |

<!-- made end -->

5. **Buy the rest at the same time.** The maker does not deliver these:

| Part | For one board | Price, source |
| --- | --- | --- |
| Teensy 4.1 **with pins**: SparkFun DEV-16996, "Teensy 4.1 (Headers)" | 1 | $35.95, [SparkFun](https://www.sparkfun.com/teensy-4-1-headers.html), 24 Dec 2026. The one without pins costs $31.50, and then you solder two strips of 24 pins to it |
| The plugs that go on the cables, see the next table | 10 | sum below |
| Cable tie, at most 1.8 mm thick and 4 mm wide, 200 mm long | 3 | any |
| Neutral-curing silicone, the kind for electronics or for aquariums that does not smell of vinegar. Vinegar eats copper | a few drops | any |
| Plug-in wires with two sockets, 2.54 mm | as many as spare wires you use | any |

The halves of the plugs that sit on the cables:

<!-- made: plugs -->

| On the board | Terminals | Poles | Pitch | Hold | Plug (Cixi Kefa) | LCSC number | Price |
| --- | --- | ---: | --- | --- | --- | --- | ---: |
| J101 | 5V 0V STOP 0V2 FB | 5 | 5.08 mm | screwed on | KF2EDGKM-5.08-5P | C441141 | $0.68 |
| J102 | 3V3_CUR 0V_CUR IBUS 0V_VBUS VBUS | 5 | 3.81 mm | pushed in | KF2EDGK-3.81-5P | C440861 | $0.35 |
| J103 | 3V3_ADC 0V_ADC CS MOSI MISO SCK DRDY | 7 | 3.81 mm | pushed in | KF2EDGK-3.81-7P | C440863 | $0.48 |
| J104 | CAN2_0V CAN2_L CAN2_H CAN1_0V CAN1_L CAN1_H CAN0_0V CAN0_L CAN0_H | 9 | 3.81 mm | screwed on | KF2EDGKM-3.81-9P | C441125 | $1.07 |
| J105 | HB 0V_HB PERMIT | 3 | 3.81 mm | screwed on | KF2EDGKM-3.81-3P | C441119 | $0.47 |
| J106 | LAMP_R LAMP_G FAN 0V_T T1 T2 T3 T4 | 8 | 3.81 mm | screwed on | KF2EDGKM-3.81-8P | C441124 | $1.04 |
| J107 | SERVO_EN 0V_EN LIGHT_5V 0V_LIGHT | 4 | 5.08 mm | screwed on | KF2EDGKM-5.08-4P | C441140 | $0.56 |
| J108 | NECK_1 NECK_2 NECK_3 TAIL_1 TAIL_2 TAIL_3 BACK_1 BACK_2 BACK_3 0V_SPARE | 10 | 3.81 mm | pushed in | KF2EDGK-3.81-10P | C440855 | $0.67 |
| J201 | 5V 0V2 K3+ 0V 24V K2- | 6 | 5.08 mm | screwed on | KF2EDGKM-5.08-6P | C441142 | $0.76 |
| J202 | VSUP PERMIT VBUS HB | 4 | 3.81 mm | screwed on | KF2EDGKM-3.81-4P | C441120 | $0.55 |
|  |  |  |  |  |  | Together | $6.63 |

<!-- made end -->

The prices come from the same catalog, for one piece. Buy them at [LCSC](https://www.lcsc.com), the store that JLCPCB
takes its parts from. Plugs of Phoenix Contact fit only sockets of Phoenix Contact: do not mix the makers.

**Wires:** the plugs of 5.08 mm take 24 to 12 AWG, those of 3.81 mm that are screwed on 28 to 16 AWG, and those of 3.81
mm that are pushed in 22 to 16 AWG (the supplier's catalog). A thinner wire needs a ferrule there. Put a ferrule on
every stranded wire, and tug at it when the screw is tight. In the box the three wires at `24V`, `0V` and `0V2` of J201
are 18 AWG or thicker: they carry up to 20 A when the guard against 48 V fires. The seven wires of J103 are at most
0.5 m long.

**Terminals that you do not use** stay empty. There is one exception: without a current sensor join `IBUS` with
`0V_CUR`, else the computer shows a random current. What the program does when a signal is missing stands in
[`firmware/README.md`](../../firmware/README.md#if-a-signal-is-not-wired).

## Order at JLCPCB

JLCPCB is a board maker in China. It has its own store of parts, and most of our parts lie there. That makes it the
cheapest way. This is how its order page looked on 23 Dec 2026, taken from a
[public guide](https://github.com/hackclub/blueprint/blob/main/docs/resources/jlc-ordering.md). JLCPCB's own pages could
not be opened while this was written. If a box has another name today, take the one that means the same. Leave every box
that is not in the tables as the page sets it.

**1. The bare board.** Open <https://jlcpcb.com>, make an account, and press "Add gerber file". Choose
`TR-E-101-102-A-gerber.zip`. After a minute you see the board from above.

| Box | Choose | Why |
| --- | --- | --- |
| Base Material | FR-4 | |
| Layers | **4** | fills itself in. If it says 2, the wrong file was read |
| Dimensions | **176 × 104 mm** | fills itself in |
| PCB Qty | 5 | the smallest number |
| Product Type | Industrial/Consumer electronics | |
| Different Design | 1 | both halves are one design |
| Delivery Format | Single PCB | |
| PCB Thickness | 1.6 mm | |
| PCB Color | Green | the quickest, and the marks are easy to read |
| Silkscreen | White | |
| Surface Finish | **LeadFree HASL** | without lead. ENIG (gold) works as well and costs more |
| Outer Copper Weight | 1 oz | |
| Via Covering | Tented | the small holes are under lacquer |
| Min via hole size/diameter | 0.3 mm / (0.4/0.45 mm) | the smallest hole of the board is 0.3 mm |
| Board Outline Tolerance | ±0.2 mm (Regular) | |
| Confirm Production file | **Yes** | they show you their files before they start |
| Mark on PCB | Order Number | they print a small number somewhere on the board |
| Electrical Test | Flying Probe Fully Test | every connection of the bare board gets measured |
| Gold Fingers, Castellated Holes, Edge Plating, UL Marking | No | |

**2. The parts.** Switch on "PCB Assembly" further down.

| Box | Choose | Why |
| --- | --- | --- |
| PCBA Type | **Economic** | the cheaper line. If the page refuses it for one of our parts, take Standard |
| Assembly Side | **Top Side** | all parts sit on the upper side |
| PCBA Qty | **2** or 5 | so many of the five boards get parts |
| Tooling holes | Added by Customer | the board has three of these holes, 1.152 mm |
| Confirm Parts Placement | **Yes** | they show you the parts before they solder |
| Stencil Storage, Fixture Storage | No | |
| Parts Selection | By Customer | |

Press "Next".

**3. The two lists.** Press "Add BOM File" and choose `TR-E-101-102-A-parts.csv`. Press "Add CPL File" and choose
`TR-E-101-102-A-placement.csv`. Press "Process BOM & CPL".

**4. Check the parts.** The page shows one line for each type of part. Right is:

- every line has a part beside it, with the maker and the part number from our list,
- every line is ticked,
- "Inventory shortage" is 0.

If a part is missing or short, look at the column "Substitute" in our parts list. Search for that part in the box of the
line, and select it. If the column says "ask first", stop there.

**5. Check the preview.** The page now draws the parts on the board. Do [this check](#check-the-preview).

**6. The price.** Compare it with [the table below](#price). If it is far higher, look for the line that makes the
difference: Standard instead of Economic, or a part that suddenly costs a lot. Then "Save to cart", choose a shipping
service, choose "Pay after Review", and send the order.

**7. Wait for their questions.** With "Confirm Production file" and "Confirm Parts Placement" the maker stops until you
have answered. Look into your mail and into "Order History" every day. [This](#what-they-may-ask) is what they ask.

### Check the preview

Print `TR-E-101-102-A-drawing.pdf` in its real size, or open it beside the preview. **A red dot marks pin 1 of every
part that must not be turned round.** Look at the board from above, with the plug J201 at the top left, so that you can
read the print. The preview draws the same view. Then go through this table and tick each row. Do not trust your memory
of the first rows: tick one part number after the other.

<!-- made: preview -->

| Parts | Case | Look for | It points | Right |
| --- | --- | --- | --- | --- |
| D133, D134, D135, D136, D221, D222, D223, D224, D225 | lamp | the green mark | **right** | ☐ |
| D132, D137, D208 | flat diode | the light band | **right** | ☐ |
| D102, D103, D171, D207, D209, D210, D211 | flat diode | the light band | **down** | ☐ |
| D203, D204, D206 | flat diode | the light band | **left** | ☐ |
| D201, D202 | flat diode | the light band | **up** | ☐ |
| C203 | round can | the black half of the top | **left** | ☐ |
| C201 | round can | the black half of the top | **right** | ☐ |
| C202 | round can | the black half of the top | **up** | ☐ |
| C136 | yellow block | the bar | **left** | ☐ |
| U106 | case with five legs | the side with two legs | **right** | ☐ |
| D141, D142, D143, D144, D145, D146, D147, D148, D149, D150, D151, D152, D153, Q101, Q131, Q203 | three legs | the single leg | **up** | ☐ |
| Q102, Q113, Q114 | three legs | the single leg | **down** | ☐ |
| Q103, Q204, Q205, U107, U203 | three legs | the single leg | **right** | ☐ |
| Q115, Q121, Q206, U104, U204 | three legs | the single leg | **left** | ☐ |
| U105 | three legs and a wide one | the wide leg | **right** | ☐ |
| Q111, Q112 | three legs and a wide one | the wide leg | **down** | ☐ |
| Q202 | three legs and a wide one | the wide leg | **up** | ☐ |
| Q201 | two legs and a metal plate | the metal plate | **up** | ☐ |
| U108, U111, U112, U113, U202 | chip | the dot at pin 1 | **upper left** | ☐ |
| U201 | chip | the dot at pin 1 | **lower right** | ☐ |
| U102, U103 | chip with four legs | the dot at pin 1 | **upper right** | ☐ |
| S101 | three switches | the number 1 | **upper left** | ☐ |
| J121, J122 | small socket | the four small legs | **down** | ☐ |
| J123, J124 | white socket with three pins | the wall with two slots | **right** | ☐ |
| J101, J102, J103, J201 | green plug | the opening, over the edge | **up** | ☐ |
| J104, J107 | green plug | the opening, over the edge | **right** | ☐ |
| J105, J106, J108, J202 | green plug | the opening, over the edge | **down** | ☐ |

<!-- made end -->

The band of a diode and the green mark of a lamp are the cathode. The black half on top of a round can is minus, and the
print on the board shows plus. The bar of the yellow block C136 is plus. Resistors, ceramic capacitors, the suppressor
D130 and the fuses have no direction. The test points and holes stay empty.

**Look at three parts twice: Q201, U106 and S101.** The assembler has its own drawing of every case, which may lie
differently from ours. Our placement file already holds the difference. Three open tools
([Fabrication-Toolkit](https://github.com/bennymeg/Fabrication-Toolkit),
[JLCKicadTools](https://github.com/matthewlai/JLCKicadTools), [KiBot](https://github.com/INTI-CMNB/KiBot)) and an [open
library](https://github.com/CDFER/JLCPCB-Kicad-Library) with the assembler's drawings agree on the transistors, the
chips and the cans. For Q201 and U106 they do not agree, and of S101 the library only holds a sister. We chose the more
likely way. Nothing was checked against JLCPCB itself. So expect that a few parts are drawn turned by 90 or 180 degrees,
or a little beside their place. Often all parts with the same kind of case are turned the same way.

If a part is turned, write its name and the right way into the remark field of the order, for example: "Please turn U201
by 180 degrees. Pin 1 must lie at the dot that is printed on the board." The page itself says that its preview is only a
help and that the placement is checked by people some hours after the order. A [page of the
maker](https://github.com/JLCPCB/JLCPCB-SMT-Assembly-Components-orientation-fix) says the same: its engineers put turned
parts right and write when something is unclear. Check their picture the same way before you say yes.

### What they may ask

| Question | Answer |
| --- | --- |
| "Are the polarities and placements correct?" with a picture | Compare every red dot once more. Then: "Yes, please go on", or the names of the parts that are wrong and where pin 1 has to be |
| "The print does not show the direction of part X" | Send the drawing: "Pin 1 is at the red dot. For diodes and lamps the dot is the cathode, for capacitors plus" |
| "Part X is out of stock. May we fit Y?" | Look at the column "Substitute" of the parts list. If Y meets what stands there: yes. If it says "ask first": no, wait |
| "What is the order of the layers?" | "From above: F_Cu, In1_Cu, In2_Cu, B_Cu" |
| "There are four slots inside the board" | "Yes, they are meant to be there. Please mill them. They are for cable ties" |
| "The plugs stand 0.3 mm over the edge" | "Yes, that is meant. Please fit them as drawn" |
| "The parts with pins through the board need soldering by hand" | "Yes, please fit them. The price page names that fee" |
| "The board needs Standard assembly" | Yes, if you accept the extra cost: the high end of [the price](#price) |

### Price

What two and five fitted boards cost at JLCPCB. Each board carries both halves, so two boards are two of each. The first
number is the likely one, the numbers in brackets are the lowest and the highest that the sources allow.

<!-- made: price -->

| What | 2 fitted boards | 5 fitted boards | Where the number comes from |
| --- | --- | --- | --- |
| Parts of both halves | $46 (46 to 55) | $109 (109 to 131) | catalog.yaml, 22 Dec 2026. Without the Teensy and the plugs on the cables |
| Five bare boards, the smallest number they make | $55 (25 to 110) | $55 (25 to 110) | estimated. No price for this size was found. A [comparison](https://pcbsync.com/pcb-prototype-services-comparison/) names $90 for ten boards of 100 × 80 mm with 4 layers, together as large as five of ours. JLCPCB raised its prices in [June](https://jlcpcb.com/news/jlcpcb-pcb-pricing-notice) and [August 2026](https://jlcpcb.com/news/jlcpcb-fr4-pcb-price-adjustment-august2026) |
| Setup and stencil | $10 (10 to 34) | $10 (10 to 34) | [price page](https://jlcpcb.com/help/article/pcb-assembly-price): Economic $8.18 + $1.50. High: Standard $25.56 + $8.66 |
| Loading fee, Extended parts soldered by the machine | $32 (32 to 64) | $32 (32 to 64) | price page: $3.07 for each type. Reported as halved since 19 Dec 2025, not verified |
| Loading fee, Extended parts with pins through the board | $20 (0 to 40) | $20 (0 to 40) | one [buyer](https://z2amiller.github.io/pedalfx/docs/JLCPCBA.html) says that these carry no fee, not verified |
| Solder joints of the machine | $2 | $5 | price page |
| Soldering by hand, for everything with pins through the board | $9 | $16 | price page |
| **Together** | **$173 (123 to 314)** | **$247 (197 to 400)** | without shipping, duty and tax |
| For one fitted board | $86 (61 to 157) | $49 (39 to 80) |  |

<!-- made end -->

The biggest unknown is the bare board: no price for this size could be read. The page shows it before you pay anything.

### Shipping and duty

Both come on top of the table, and both change often. Look at the numbers that the page shows on the day you order.

- **Shipping:** buyers in the United States paid $27 for five fitted boards in 2025
  ([one order](https://forum.pedalpcb.com/threads/jlcpcb-and-tariffs.25071/post-326725)), and $32.70 for five bare ones.
- **Duty, United States:** several trade pages say that boards from China cost **37.5 %** of their value when parts are
  fitted, and 12.5 % when they are bare, since 24 July 2026 ([MCL](https://www.mclpcb.com/?p=8498),
  [ourpcb](https://www.ourpcb.com/blog/china-us-pcb-tariffs-2026)). Some of the exclusions end on 9 January 2027
  ([notice of the trade office](https://public-inspection.federalregister.gov/2026-22925.pdf), read through search
  results), so an order after that day may cost more. The trade pages belong to board makers, and they do not agree in
  every detail. For private buyers JLCPCB [collects the duty with the
  order](https://jlcpcb.com/help/article/us-tariff-policy-faq), so the page shows it.
- **Example:** two boards for $175 with $30 for shipping and $66 for duty come to about $270.
- **Other countries:** your own value added tax and duty. In the European Union there is value added tax from the first
  euro on.

## A maker in the United States

**[CircuitHub](https://circuithub.com)** fits best. It solders in South Deerfield, Massachusetts, makes one board or a
thousand, and [has the bare boards made](https://docs.circuithub.com/getting-started/where-we-operate) in the United
States when you need them fast. It reads the KiCad files themselves and shows a price before you order. **No price could
be read for this board.** A blog of a board maker says that fitted boards from the United States cost two to five times
as much as from China: that would be about $350 to $900 for two (estimated).

1. Put these files of this folder into one zip: `TR-E-101-102.kicad_pro`, `TR-E-101-102.kicad_sch`,
   `controller.kicad_sch`, `supervisor.kicad_sch`, `TR-E-101-102.kicad_pcb`, `TR-E-101-102.kicad_dru`, `fp-lib-table`,
   `sym-lib-table` and the folder `library`.
   [This](https://docs.circuithub.com/importing-a-project/files-required-for-import) is what they need. Gerber files
   alone are not enough for them.
2. Make an account, upload the zip and choose the number of fitted boards.
3. The page looks for every part by its maker's part number. Parts that an American supplier does not have: take the
   substitute from our parts list. The plugs of Cixi Kefa will be among them. Take the ones of Phoenix Contact instead,
   on the board **and** on the cables: their pins sit at the same places.
4. Choose 4 layers, 1.6 mm, green, lead-free, 1 oz copper outside, as in the table above.
5. Compare their preview with our drawing, as [above](#check-the-preview).

**Others that make small numbers in the United States:**
[Sierra Circuits](https://www.protoexpress.com/products/turnkey-pro/) (2 to 100 fitted boards),
[Screaming Circuits](https://www.screamingcircuits.com) and
[AdvancedPCB](https://advancedpcb.com/en-us/solutions/pcb-assembly/). Give them the zip with the Gerber files, the parts
list, the placement file and the drawing.

## When the boards arrive

Test every board before it goes into a box. That takes about an hour and a half (estimated). Write the values down: the
second board must show nearly the same ones.

**You need:**

| Tool | For |
| --- | --- |
| Lab supply with two outputs, 0 to 30 V, whose current limit can be set to 0.1 A | steps 3 to 7. It is the one tool that keeps a fault from doing damage |
| Multimeter with a continuity beeper | steps 2 to 7 |
| Magnifying glass, or a phone that takes sharp pictures from near | step 1 |
| The ten plugs for the cables, 1 m of wire 0.5 mm² (20 AWG) and a small screwdriver, blade 0.4 × 2.5 mm | steps 3 to 7 |
| One 1.5 V cell, AA or AAA | step 3 |
| The Teensy, a USB cable with data wires, a computer with the [Arduino IDE](https://www.arduino.cc/en/software) and [Teensyduino](https://www.pjrc.com/teensy/td_download.html) | step 6 |

**Safety**

- **Only 5 V and 24 V from the lab supply.** The 48 V supply stays off and away from the table.
- Set voltage and current limit first, switch the output off, connect the wires, look at them again, then switch on.
- Work on wood or paper, not on metal. Touch something that is earthed before you take a board out of its bag.
- If something smells, smokes or gets too hot to touch: output off. Then go to
  [When a value is wrong](#when-a-value-is-wrong).

This picture shows where everything is:

![Terminals, test points and lamps](../../docs/guide/images/boards/map.svg)

### Step 1. Look

1. Compare the board with [the picture](order/TR-E-101-102-A-top.png). Is any place empty? The picture shows J121, J122,
   C136, F101, F102, F121, F122 and F201 as bare pads, because KiCad has no model of these parts. On the board they must
   be there.
2. Go along every chip with the magnifying glass. No ball and no bridge of solder between two pins.
3. Compare the dots, bands and marks with the drawing once more. This is the last chance before power.
4. Turn the board over. Every pin that goes through the board has a shiny cone of solder.
5. Push each cable plug into its place on the board. Each fits, and the row of poles is as long as the socket.
6. **The board will be shaken when the robot walks:** put a drop of silicone at the foot of the three tall cans C201,
   C202 and C203, on two sides each, and let it dry for a day. Do it only after all tests, if you want to be able to
   send the board back.

### Step 2. Measure without power

Nothing is plugged in, no Teensy. Put the red tip to the terminal that the table names first. Wait until the number
stands still: some capacitors have to fill up first.

**The supervisor, TR-E-102:**

<!-- made: ohms-102 -->

| Tips at | The meter shows | What it measures |
| --- | --- | --- |
| 24V and 0V | 1.65 kΩ to 24.7 kΩ | R221 and R222 |
| HB and 0V | 4.04 kΩ to 23.5 kΩ | R201 and R202 |
| PERMIT and 0V | 3.98 kΩ to 11.2 kΩ | R203 and R204 |
| VSUP and 0V | 4.8 kΩ to 5 kΩ | R213 and R214 |
| VBUS and 0V | 4.8 kΩ to 5 kΩ | R215 and R216 |
| K2- and 0V | 980 Ω to 261 kΩ | R212 and R211, beside Q202 and D204 |

<!-- made end -->

**The controller, TR-E-101,** all three switches of S101 on:

<!-- made: ohms-101 -->

| Tips at | The meter shows | What it measures |
| --- | --- | --- |
| VBUS and 0V_VBUS | 3.5 kΩ to 5.2 kΩ | R105 |
| CAN0_0V and 0V | 1.57 Ω to 15.3 Ω | F114 |
| SERVO_EN and 0V_EN | more than 19.7 kΩ | D171 blocks the way to STOP |
| CAN0_H and CAN0_L | 119 Ω to 137 Ω | R171 and F111, the switch beside 0 on |
| CAN1_H and CAN1_L | 119 Ω to 137 Ω | R172 and F112, the switch beside 1 on |
| CAN2_H and CAN2_L | 119 Ω to 137 Ω | R173 and F113, the switch beside 2 on |

<!-- made end -->

Then switch S101 off, all three, and set the meter to its beeper:

| Tips at | Right is |
| --- | --- |
| 0V and 0V2 of the same half | beeps |
| 0V of the controller and 0V of the supervisor | silent. The halves are joined only by the wires of the box |
| Any two neighboring terminals of a plug | silent, on all ten plugs. Some meters beep at up to 150 Ω, and then a switch of S101 that is still on makes them beep between `_H` and `_L` |
| 24V and 0V, 5V and 0V, on both halves | silent, or one short beep while a capacitor fills up |

### Step 3. The supervisor on its own

1. First output: 24.0 V, limit 0.1 A. Second output: 5.0 V, limit 0.15 A. Both off.
2. Wire J201: first output plus to `24V`, minus to `0V`. Second output plus to `5V`, minus to `0V2`.
3. Switch both on. **Right when** neither output runs into its limit, and the lamps 24V and 5V light.
4. Black tip of the meter to test point TP210, red tip to one test point after the other. The table gives the lowest and
   the highest voltage that a good board can show when the supply is up to 5 % off. "Under 0.2" means anything from -0.2
   to 0.2 V. TP201 has the narrowest limits, because the limit for too much voltage is made from it. Then do columns B
   to E.

| Column | What you join |
| --- | --- |
| A | only the two supplies |
| B | a wire from `PERMIT` to `5V` |
| C | the 1.5 V cell: plus to `VSUP` and to `VBUS`, minus to `0V`. No wire at `PERMIT` |
| D | a wire from `PERMIT` and one from `VSUP` to `5V`. No cell |
| E | a wire from `PERMIT` and one from `VBUS` to `5V`. Nothing at `VSUP` |

<!-- made: bench-102 -->

| Place | Name | A | B | C | D | E |
| --- | --- | --- | --- | --- | --- | --- |
| TP201 | VREF | 2.47 to 2.52 | 2.47 to 2.52 | 2.47 to 2.52 | 2.47 to 2.52 | 2.47 to 2.52 |
| TP202 | REF40 | 0.89 to 0.97 | 0.89 to 0.97 | 0.86 to 0.93 | 0.89 to 0.97 | 0.89 to 0.97 |
| TP203 | BUS80 | under 0.2 | under 0.2 | 0.88 to 1.36 | under 0.2 | 3.66 to 4.31 |
| TP204 | SUP80 | under 0.2 | under 0.2 | 0.88 to 1.36 | 3.66 to 4.31 | under 0.2 |
| TP205 | EN34 | under 0.2 | under 0.2 | 2.90 to 4.54 | under 0.2 | under 0.2 |
| TP206 | RES | under 0.2 | under 0.2 | under 0.2 | under 0.2 | under 0.2 |
| TP207 | EN12 | under 0.2 | 4.15 to 4.88 | under 0.2 | 0.02 to 0.70 | 0.02 to 0.70 |
| TP208 | V24 | 21.88 to 25.71 | 21.88 to 25.71 | 21.88 to 25.71 | 21.88 to 25.71 | 21.88 to 25.71 |
| TP209 | V5 | 4.57 to 5.38 | 4.57 to 5.38 | 4.57 to 5.38 | 4.57 to 5.38 | 4.57 to 5.38 |
| lamp | 24V | **on** | **on** | **on** | **on** | **on** |
| lamp | 5V | **on** | **on** | **on** | **on** | **on** |
| lamp | PERMIT | off | **on** | off | off | off |
| lamp | K3 | off | off | off | off | off |
| lamp | K2 | off | off | **on** | off | off |
| supply | 5V, at most | 0.10 A | 0.10 A | 0.10 A | 0.10 A | 0.10 A |
| supply | 24V, at most | 0.05 A | 0.05 A | 0.05 A | 0.05 A | 0.05 A |

<!-- made end -->

Columns D and E are the proof that too much voltage takes the permit away, whether it comes from the supply (`VSUP`) or
from the drives (`VBUS`). The lamp PERMIT must stay **off** in both. TP207 shows about 0.3 V then, and up to 0.7 V is
still a good chip. **No later test finds a fault in only one of the two,** because in the box both voltages rise
together.

**Now the guard against 48 V on the 24 V side.** Take every wire but the two supplies off. Set the limit of the first
output to 0.5 A. Turn its voltage up slowly. Between 26.5 and 28.5 V the voltage must fall to about 1 V all at once, and
the supply runs into its limit. That is right: Q201 has joined 24 V with 0 V, so that every coil in the box would drop.
Switch the output off within ten seconds and back to 24.0 V. When you switch it on again, everything works as before. If
nothing has happened at 29 V, turn back: this board must not go into a box.

### Step 4. The controller without its Teensy

1. Take the plug off J201. Wire J101: second output (5.0 V, limit 0.1 A) plus to `5V`, minus to `0V`.
2. Switch on. **Right when** the lamps 5V and 3V3 light. TEENSY 3V3 and HEARTBEAT stay dark.
3. Black tip to TP116. Measure the test points of column A in the table of step 5.
4. For column B set the first output to 24.0 V, limit 0.1 A. Join its plus with `STOP` and with `FB`, its minus with
   `0V2`.

**Do not go on before column A and B are right.** The Teensy costs more than any other part, and a wrong voltage at its
sockets kills it.

### Step 5. The controller with its Teensy

1. Load the test program while the Teensy is still out of the board: open
   [`board_test/board_test.ino`](board_test/board_test.ino) in the Arduino IDE, choose the board "Teensy 4.1" and the
   USB type "Serial", and press upload.
2. **Then cut the thin trace between the pads VIN and VUSB on the underside of the Teensy** with a sharp knife.
   Otherwise the board can push current into the USB socket of the computer. From now on the USB cable alone does not
   feed the Teensy.
3. Both outputs off. Hold the Teensy over its two sockets. **Its USB socket lies over the frame with the print "USB", at
   the edge of the board.** Now compare the four corners before you press: the names that are printed on the Teensy are
   the ones printed on the board, GND and VIN beside the USB socket, 32 and 33 at the other end. Then push it in. All 48
   pins sit in holes, none beside them. It also fits the other way round, and one hole beside its place. Then 5 V reach
   a pin that is made for 3.3 V, and that can kill the Teensy. Nothing else on the board breaks from it (calculated).
4. Hold it with a cable tie through the two slots beside the sockets. Pull it only so tight that the Teensy does not
   bend.
5. Set the limit of the 5 V output to 0.5 A. Switch on. The lamp TEENSY 3V3 lights now too.
6. Connect the USB cable. Open the serial monitor. The program prints a list of letters. Everything is off after a
   start.
7. Measure column C. Then join `STOP` and `FB` with 24 V again, and send `p`, `s`, `b` and once more `b`. Now the
   heartbeat stands still at its high level. Measure column D.

| Column | State |
| --- | --- |
| A | 5 V, no Teensy |
| B | 5 V, no Teensy, 24 V on `STOP` and `FB` |
| C | with the Teensy, right after its start, nothing on `STOP` and `FB` |
| D | with the Teensy, 24 V on `STOP` and `FB`, after the letters p, s, b, b |

<!-- made: bench-101 -->

| Place | Name | A | B | C | D |
| --- | --- | --- | --- | --- | --- |
| TP101 | 5V_IO | 4.59 to 5.40 | 4.59 to 5.40 | 4.57 to 5.38 | 4.57 to 5.38 |
| TP102 | VIN | 4.59 to 5.40 | 4.59 to 5.40 | 4.31 to 5.10 | 4.31 to 5.10 |
| TP103 | 3V3T | under 0.2 | under 0.2 | 3.18 to 3.39 | 3.18 to 3.39 |
| TP104 | 3V3X | 3.20 to 3.40 | 3.20 to 3.40 | 3.20 to 3.40 | 3.20 to 3.40 |
| TP105 | 3V3S | under 0.2 | under 0.2 | 3.18 to 3.39 | 3.18 to 3.39 |
| TP106 | VCL | 2.72 to 2.92 | 2.72 to 2.92 | 2.72 to 2.92 | 2.72 to 2.92 |
| TP107 | P2 | under 0.2 | under 0.2 | 3.18 to 3.39 | under 0.2 |
| TP108 | P3 | under 0.2 | under 0.2 | 3.18 to 3.39 | under 0.2 |
| TP109 | P14 | under 0.2 | under 0.2 | under 0.2 | under 0.2 |
| TP110 | P15 | under 0.2 | under 0.2 | under 0.2 | under 0.2 |
| TP111 | P24 | under 0.2 | under 0.2 | 3.18 to 3.39 | 3.18 to 3.39 |
| TP112 | P25 | under 0.2 | under 0.2 | 3.18 to 3.39 | 3.18 to 3.39 |
| TP113 | P26 | under 0.2 | under 0.2 | 3.18 to 3.39 | 3.18 to 3.39 |
| TP114 | P27 | under 0.2 | under 0.2 | 3.18 to 3.39 | 3.18 to 3.39 |
| TP115 | SERVO_N | under 0.2 | under 0.2 | under 0.2 | 21.98 to 25.81 |
| J102.1 | terminal 3V3_CUR | under 0.2 | under 0.2 | 3.18 to 3.39 | 3.18 to 3.39 |
| J105.1 | terminal HB | under 0.2 | under 0.2 | under 0.2 | 3.16 to 3.37 |
| J105.3 | terminal PERMIT | under 0.2 | under 0.2 | under 0.2 | 3.16 to 3.37 |
| J107.1 | terminal SERVO_EN | under 0.2 | under 0.2 | under 0.2 | 21.98 to 25.81 |
| lamp | 5V | **on** | **on** | **on** | **on** |
| lamp | TEENSY 3V3 | off | off | **on** | **on** |
| lamp | 3V3 | **on** | **on** | **on** | **on** |
| lamp | HEARTBEAT | off | off | off | off |
| supply | 5V, at most | 0.05 A | 0.05 A | 0.20 A | 0.20 A |

<!-- made end -->

`SERVO_EN` shows nearly 24 V in column D because no servo converter is joined. In the robot, 4.7 kΩ at the converter
pull it down to about 4 V.

### Step 6. Let the program test the rest

Send one letter after the other in the serial monitor.

| Letter | Join before | Right is |
| --- | --- | --- |
| `i` | nothing on `STOP` and `FB`, then 24 V on each | "stop asked" and "open" without 24 V, "24 V" with it. All four T say "open" |
| `x` | nothing at J125 | PASS |
| `w` | an I2C sensor with a Qwiic plug at IMU or TOUCH, if you have one | PASS for that socket, FAIL for the empty one |
| `c` | on J104 all three `_H` with each other, and all three `_L` with each other. S101: the switches beside 0 and 1 on, the one beside 2 off | three times PASS |
| `a` | the load-cell amplifier at J103, if you have it | PASS |
| `r`, `g` | a lamp of the box between 24 V and `LAMP_R` or `LAMP_G` | the lamp follows the letter |
| `1`, `2` | 5 V on `LIGHT_5V`, a strip of WS2812B lights at LIGHT 1 or LIGHT 2 | red, green, blue, off |
| `f` | the fan, once it is in the box | its speed changes: 20, 60, 100 % |

What you cannot join today, test later in the box. [Chapter 12](../../docs/guide/12-wire-the-leg.md) says when.

### Step 7. Both halves together

This proves that a program that hangs lets go of the power.

1. Both outputs off. Wire both halves: 24 V to J201 `24V`. 5 V to J201 `5V` and to J101 `5V`. Both minus to `0V` of J201
   and `0V` of J101. Then one wire from J105 `HB` to J202 `HB`, and one from J105 `PERMIT` to J202 `PERMIT`. Set the 24
   V output to 0.3 A and the 5 V output to 0.5 A.
2. Switch on, open the serial monitor. Send `p`. The lamp PERMIT lights. The lamp K3 stays dark.
3. Send `b`. The lamp HEARTBEAT and the lamp K3 light. Measure between `K3+` and `0V`: 19 to 24 V. In the box the coil
   of K3 pulls it down to about 12 V.
4. Leave the meter there and send `b` again. The heartbeat now stands still at its high level. **The voltage must fall
   all the time and pass 10 V within 5 seconds,** and the lamp K3 gets darker. In the box the coil empties the capacitor
   within 0.2 seconds.
5. Send `b` twice more. The heartbeat stands still at its low level this time. The voltage must fall again, faster.
6. Send `b` once more, and wait until the meter shows 19 V. Then send `p`. Without the permit the voltage must fall too.
7. Send `0`. Switch off.

If the voltage stays up in step 4, 5 or 6, this board must not go into a box.

A board that passes all seven steps is ready for the box. Write its number and the date on its back. Set S101 for the
place where the board will work: a switch is on when that CAN line ends at this board. For the leg that is the switch
beside 0, and the other two are off. Then load the robot's own program in place of the test program:
[chapter 7](../../docs/guide/07-flash-the-teensy.md).

## When a value is wrong

Switch off first. Then go through this list from top to bottom:

1. **Look at the supply.** Is it in its limit? Are plus and minus right? Measure at the plug, not at the supply.
2. **Measure again,** with the black tip on the test point 0V of the same half.
3. **Do the same with the second board.** The same wrong value on both boards means a mistake in the order or in the
   design: a part that was turned or mixed up. A wrong value on one board means a bad solder joint or a bad part.
4. **Look at the parts of that group** with the magnifying glass. [`boards.md`](../boards.md) lists every group with its
   parts and shows how they are joined. About thirty small parts have no name printed beside them, because there was no
   room. [The drawing](order/TR-E-101-102-A-drawing.pdf) shows all names.

| What you see | Look at |
| --- | --- |
| The supply runs into its limit at once | a part that is turned: D201 to D208 and C201 to C203 on the supervisor, D130 and U104 on the controller. A bridge of solder at the plug |
| Lamp 24V dark, 24 V at the terminal | F201 and D206. TP208 must show nearly 24 V |
| Lamp 5V dark, 5 V at the terminal | supervisor: Q203 and R235. Controller: Q101, Q102, U104. TP101 must show nearly 5 V |
| TP201 a few hundredths of a volt outside its limits | the meter, on its best range. Then U203: it must be a TL432B, whose voltage is right to 0.5 %. Other letters are less exact |
| TP201 much too high | U203 has an open pin, or it is missing. At 5 V: a bridge of solder over R208 |
| TP201 much too low | a bridge of solder at U203 or R210. R208 is another value |
| TP202 at about 1.6 V | R210 and R211 are mixed up |
| TP205 at 5 V, or the lamp K2 on, in column A | a bridge of solder between pins 2 and 3 of U202 |
| TP207 above 0.7 V in column D or E | an open pin or a bridge of solder at U202, pins 7 to 14 |
| TP207 at about 0.7 V in column B | D210 is turned round |
| TP106 at nearly 5 V | U107 has an open pin. **Do not plug in the Teensy** |
| TP104 at 0 V | U105 or its capacitor C136. Take everything off J121, J122 and J125 first |
| TEENSY 3V3 dark with the Teensy in | the Teensy sits one hole beside its place, or TP102 shows nothing: D132 |
| `c` says FAIL for one line | S101: two of the three switches must be on. Then the chip of that line, U111 to U113 |
| `c` says FAIL for all lines | `_H` and `_L` are mixed up in the plug |
| K3 stays dark in step 7, HEARTBEAT lights | the wires `HB` and `PERMIT`, then R205, R206, C201 and U201 |

**The same fault on both boards:** write to the maker with a sharp photo, the name of the part and our drawing. JLCPCB
wants to hear about faults soon after the parcel has arrived, so test in the first days.

## What each terminal survives

Simulated with the maker's limits of every part, not tried on a real board. **Yes** means: the voltage may stay on this
terminal for a minute, while the rest works and while it has no supply. No part passes the limit that its maker allows,
and everything works again when the wrong wire is gone. **-** means: not tried, because no wire of the box can bring
this voltage there. The last column names the part that comes nearest to its limit while the board has no supply. The
minus terminals (0V and all whose name begins with 0V) are not in the table: any plus on them is a short circuit of the
supply, and its fuse opens.

**The controller, TR-E-101:**

<!-- made: survives-101 -->

| Terminals | 24 V | 54 V | -5 V | -24 V | The part that comes nearest to its limit |
| --- | --- | --- | --- | --- | --- |
| 5V | yes | - | yes | yes | D130: 24 of 24 V |
| STOP, FB | yes | - | - | - | R101: 0.128 of 0.25 W |
| 3V3_CUR, 3V3_ADC | yes | - | - | - | U106: 24 of 40 V |
| IBUS, VBUS | yes | - | - | - | R106: 0.114 of 0.25 W |
| CS, MOSI, MISO, SCK, DRDY, HB, PERMIT | yes | - | - | - | R153: 0.418 of 0.5 W |
| CAN2_0V, CAN1_0V, CAN0_0V | yes | yes | - | - | F114: 54 of 60 V |
| CAN2_L, CAN2_H, CAN1_L, CAN1_H, CAN0_L, CAN0_H | yes | yes | - | - | U113: 54 of 70 V |
| LAMP_R, LAMP_G | yes | - | - | - | Q111: 24 of 42 V |
| FAN, SERVO_EN | yes | - | - | - | Q114: 24 of 60 V |
| T1, T2, T3, T4 | yes | - | - | - | R111: 0.0567 of 0.1 W |
| LIGHT_5V | yes | - | yes | yes | Q121: 16.5 of 20 V |
| NECK_1, NECK_2, NECK_3, TAIL_1, TAIL_2, TAIL_3, BACK_1, BACK_2, BACK_3 | yes | - | - | - | no part is joined with it |

<!-- made end -->

**The supervisor, TR-E-102:**

<!-- made: survives-102 -->

| Terminals | 24 V | 54 V | -5 V | -24 V | The part that comes nearest to its limit |
| --- | --- | --- | --- | --- | --- |
| 5V | yes | - | yes | yes | R208: 0.228 of 0.25 W |
| K3+ | yes | - | - | - | D202: 23.8 of 40 V backward |
| 24V | its own | Q201 fires | yes | yes | R234: 0.0902 of 0.1 W |
| K2- | yes | - | - | - | D204: 24 of 26 V backward |
| VSUP, VBUS | yes | - | - | - | R214: 0.0936 of 0.125 W |
| PERMIT, HB | yes | - | - | - | U201: 5.72 of 7 V |

<!-- made end -->

**One thing is open.** While the board has no supply, 24 V on one of the signal terminals drive up to 8 mA into the
Teensy's pin, and the Teensy is dark (calculated). The maker of its chip names no limit for a pin without supply. So
take a wrong wire off before you switch the 5 V on again.

**What the board does not stand:**

- 24 V on the I2C sockets, on the two light plugs or on the pins of J125. They are made for 3.3 V and 5 V, and their
  plugs do not fit anywhere else in the box.
- 48 V anywhere but on the CAN lines. No wire of the box brings 48 V to this board: they come through 100 kΩ.
- −24 V on `VSUP` or `VBUS` of the supervisor.
- 24 V between `CAN_H` and `CAN_L` of a line whose 120 Ω are on: the resistor gets up to 4 W until its fuse opens.
  Measure the 120 Ω after such an accident.
- 48 V on the `24V` terminal for longer than a few seconds. Q201 joins them with 0 V at once and holds on, and it gets
  hot. When the 48 V come from behind the first contactor, the box ends that by itself within 0.1 s. When they come from
  in front of it, **nothing ends it but you: switch the 48 V supply off.** [Why, and how the box keeps them
  away](../boards.md#when-48-v-touch-the-24-v-side).

## Change something

Everything is made from a few files by script. Do not draw in KiCad: the next run overwrites it.

| File | Holds |
| --- | --- |
| [`../boards.yaml`](../boards.yaml) | the circuit: parts, nets, terminals, test points, words about each group |
| [`parts.yaml`](parts.yaml) | types of parts: maker, part number, pins, limits, substitutes |
| [`pins.yaml`](pins.yaml) | which pin of a part has which number, with the data sheet it comes from |
| [`layout.yaml`](layout.yaml) | where each part sits, and the tracks that are laid by hand |
| [`drawing.yaml`](drawing.yaml) | where each part stands in the circuit drawing |
| [`prices.yaml`](prices.yaml), [`catalog.yaml`](catalog.yaml) | prices, and what the supplier's catalog said |

After a change:

```bash
python -m electrical.pcb.schematic          # writes the KiCad schematic
python -m electrical.pcb.board --route      # writes the board, tracks laid again: needs a C++ compiler, 3 minutes
python -m electrical.pcb.order --pictures   # writes everything in order/
python -m electrical.pcb.results            # simulates everything again: about an hour
python -m electrical.pcb.shorts             # tries every short circuit between neighbors: one to two hours
python -m electrical.pcb.shorts --stop      # joins every terminal with every other: does a stop still work? 10 minutes
python -m electrical.pcb.tables             # fills the tables in this page and in boards.md, draws their pictures
python -m electrical.pcb.check              # proves that all files say the same, and that every limit is kept
```

Then raise `REVISION` in [`project.py`](project.py), so that nobody mixes old and new files.

You need KiCad 9 with its Python and its libraries, ngspice, and Python 3.12 or newer with
`python -m pip install pyyaml numpy scipy matplotlib pillow pytest`. When KiCad does not lie in its usual place, set
`KICAD_CLI` to the path of `kicad-cli`, and `KICAD_PYTHON` to the Python that KiCad brings along.
