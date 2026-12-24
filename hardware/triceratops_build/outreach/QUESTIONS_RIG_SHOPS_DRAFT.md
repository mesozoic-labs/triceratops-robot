# Draft messages: four answers before the motor rig is ordered

24 Dec 2026. **Ready for the owner to send. Nobody has been contacted yet.** They belong to the
[order list of the motor rig](../../../cad/rig/README.md) and its [electronics](../../../electrical/rig/README.md).

The owner approved the list on 24 Dec 2026, up to $3,000 with tax and shipping (D83). These four answers can change its
price or make a part useless, so they come before the order. Every message stands alone and names no project, person or
organization.

| Message | To | Settles | If the answer is bad |
|---|---|---|---|
| M5, in [the other file](QUESTIONS_WIM_MYACTUATOR_DRAFT.md#m5-the-first-order-one-x4-and-one-x6-for-the-motor-rig-added-23-dec-2026-send-this-one-first) | MyActuator's shop in the US: sales@myactuator.us, copy to support@myactuator.us | Which X6 it ships, cables, firmware version | Do not order the X6-P20-50-E-L. By the maker's 3D model it fits the same plates, but it is a weaker motor, and its results would not count for the robot. Ask for the X6-P20-60-E, or look for another shop |
| R1 | ODrive Robotics: info@odriverobotics.com | When the clamp that burns braking energy can be bought again | Take the [substitute](../../../electrical/rig/README.md#if-the-clamp-cannot-be-bought) for $93. It is enough for the rig, but too small for the leg, which then needs its own |
| R2 | The maker, Phidgets: support@phidgets.com | Whether the load cell fits between arm and frame | Take another one of the right size. The dearest one that surely fits cost $235 |
| R3 | Two shops that cut metal with a laser and quote online, for example [SendCutSend](https://sendcutsend.com) and [OSH Cut](https://www.oshcut.com) | What the eight flat parts really cost. The list has an estimate of $123 to $302 | Above $300 leave out the brake, or have the aluminium parts quoted by a third shop |

**Where the addresses come from.** MyActuator's stand on its [contact page](https://myactuator.us/contact-us), which was
opened on 24 Dec 2026. ODrive's and Phidgets' come from search results of the same day for
[ODrive's forum](https://discourse.odriverobotics.com) and [phidgets.com](https://phidgets.com): their own pages could
not be opened from where this was written.

**Two of the four may answer themselves in a minute.** Look first whether the
[clamp's page](https://shop.odriverobotics.com/products/odrive-regeneration-clamp) still says "Sold out" for
PWR-CLMP1-ST, and whether the [load cell's page](https://www.phidgets.com/?prodid=1319) shows a drawing with its height.

**Afterwards** write the date and the answer into the table at the end. Ask again after two weeks.

**The limit.** The list comes to about $2,783 with tax and shipping, and the owner's limit is $3,000. If the answers
push it above that, ask the owner again before anything is ordered.

## R1. To ODrive Robotics: the regen clamp

```
Subject: Regen Clamp PWR-CLMP1-ST: when is it back in stock?

Hello. I would like to buy one Regen Clamp with screw terminals and its 2 ohm 50 W resistor (PWR-CLMP1-ST), and
probably a second one later in the year. Both your US and your EU shop showed it as sold out on 24 December 2026.
(1) When do you expect it back, and can I reserve one?
(2) Does the clamp still work while its input is open? In my circuit a contactor opens between the 48 V supply and
the clamp. For a moment the motor may still brake, and then only its own energy feeds the clamp.
(3) How large are the capacitors on the clamp?
Thank you.
```

## R2. To Phidgets: the load cell

```
Subject: Phidgets S-type load cell 50 kg, class C3 (FRC4163): dimensions

Hello. Before I order one FRC4163, could you send me its drawing or tell me these sizes?
(1) Height between the two faces with the threads. I need 60 to 88 mm.
(2) Width and thickness. I have room for 53 mm by 18 mm.
(3) Depth of the two M8 threads.
(4) Which wire has which color.
(5) Up to which temperature may it be used, and how far does its zero move for each degree? It hangs 11 to 16 cm
beside a motor of up to 80 °C for hours.
Thank you.
```

## R3. To two laser shops: a quote for the flat parts

**A shop that quotes online needs no message.** Upload the eight DXF files `TR-R-101` to `TR-R-122` from
[`machine/rig/`](../../../machine/rig/), in millimeters. For each one choose the material, the thickness and the number
of pieces from the table below, without coating. Shops in the US mostly offer inches: take 0.25 in for the plates and
0.187 in for the two spacers. **Never combine 1/4 in plates with 5 mm spacers:** the screws would hold too little. For
TR-R-113 add six M6 threads if the shop offers tapping. Write down the price with shipping, and do not order yet.

To any other shop send this message with the eight DXF files and the eight PDF drawings of the same names.

```
Subject: Quote for eight flat parts, ten pieces, cut from sheet

Hello. Please quote these parts. The DXF files are in millimeters at 1:1.

Part       Name             Pieces  Material             Thickness        Size in mm
TR-R-101   Drive plate X4   1       6061-T6 aluminium    6 mm or 1/4 in   165 x 165
TR-R-102   Drive plate X6   1       6061-T6 aluminium    6 mm or 1/4 in   165 x 165
TR-R-111   Spacer X4        2       6061-T6 aluminium    5 mm or 3/16 in  35.5 round
TR-R-112   Spacer X6        2       6061-T6 aluminium    5 mm or 3/16 in  55.5 round
TR-R-113   Face plate       1       6061-T6 aluminium    6 mm or 1/4 in   100 round
TR-R-114   Ring             1       6061-T6 aluminium    6 mm or 1/4 in   100 round
TR-R-121   Lever arm        1       6061-T6 aluminium    6 mm or 1/4 in   225 x 100
TR-R-122   Disc             1       mild steel           6 mm or 1/4 in   320 round

All edges deburred, both faces flat, no coating.
(1) How exact are your holes in 6 mm aluminium? The smallest ones are for M3 and M4 screws.
(2) TR-R-113 needs six M6 threads. Can you tap them, and what does that add?
(3) Would a water jet make better holes, and at what price?
(4) What does shipping cost, and how long does it take?
Thank you.
```

## Answers

| Message | Sent on | Answered on | Answer | Changed in the repository |
|---|---|---|---|---|
| M5 | | | | |
| R1 | | | | |
| R2 | | | | |
| R3, first shop | | | | |
| R3, second shop | | | | |

New prices go into [`cad/rig/prices.yaml`](../../../cad/rig/prices.yaml) and
[`electrical/rig/bill.yaml`](../../../electrical/rig/bill.yaml). `python -m cad.rig.check` then says whether the list
is still within the limit.
