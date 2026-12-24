# Parts, grams and prices of the head

**Status, December 2026: nothing is ordered, and nobody has asked a shop for a quote.** The parts come from the
drawing. The prices come from search results of 24 December 2026 or are estimated; the tables say which. The shops' own
pages could not be opened from where this was written. Check price, size and stock before you order.

All amounts are US dollars. All tables on this page are written by `python -m cad.head.build`.

The sum with boards and skin, and what a cheaper head leaves out, stand in the
[README](README.md#what-it-costs).

## What the parts of the head weigh

On the robot every gram counts. What moves with the head may weigh 1,204 g, skin, cables and lights included.
[CALCULATIONS.md](CALCULATIONS.md#weight) adds it up.

<!-- made by cad/head/build.py: grams -->

| Part of the unit | Grams, without skin, cables, lights and touch pads |
| --- | --- |
| moves with the head on the robot | 746 |
| foot of the neck with the nod's servo, stays at the port | 267 |
| only on the desk | 7,100 |

<!-- end: grams -->

## Parts to make

The number leads to the drawing of a metal or plywood part, or to the file for a printing service. More files for the
same part lie beside it: [machine/head](../../machine/head) has STEP and DXF,
[print/head/skeleton](../../print/head/skeleton) has 3MF. TR-H-113 is a tool for setting the clutches.

<!-- made by cad/head/build.py: made parts -->

| Number | Part | Quantity | Material | How | Grams each | Together about, US$ |
| --- | --- | --- | --- | --- | --- | --- |
| [TR-H-101](../../machine/head/TR-H-101_foot_plate.pdf) | Foot plate | 1 | S235 steel | laser cut, Sheet 2 mm | 74.3 | 17.60 |
| [TR-H-102](../../print/head/skeleton/TR-H-102_base_of_the_neck.step) | Base of the neck | 1 | PA12 nylon (MJF) | printed | 64.5 | 28.31 |
| [TR-H-103](../../print/head/skeleton/TR-H-103_cradle.step) | Cradle | 1 | PA12 nylon (MJF) | printed | 26.3 | 12.44 |
| [TR-H-104](../../machine/head/TR-H-104_yaw_plate.pdf) | Yaw plate | 1 | 6061-T6 aluminium | milled, Plate 6 mm | 27.2 | 45.00 |
| [TR-H-105](../../print/head/skeleton/TR-H-105_tube_block.step) | Tube block | 1 | PA12 nylon (MJF) | printed | 9.4 | 5.42 |
| [TR-H-106](../../machine/head/TR-H-106_roll_tube.pdf) | Roll tube | 1 | 6061-T6 aluminium | turned, Round bar 25 mm | 15.0 | 40.00 |
| [TR-H-107](../../print/head/skeleton/TR-H-107_cage_with_clutch_ring.step) | Cage with clutch ring | 1 | PA12 nylon (MJF) | printed | 7.8 | 4.74 |
| [TR-H-108](../../print/head/skeleton/TR-H-108_clutch_disc.step) | Clutch disc | 4 | PA12 nylon (MJF) | printed | 1.6 | 8.58 |
| [TR-H-109](../../print/head/skeleton/TR-H-109_clutch_lever.step) | Clutch lever | 2 | PA12 nylon (MJF) | printed | 2.6 | 5.13 |
| [TR-H-110](../../print/head/skeleton/TR-H-110_pitch_link.step) | Pitch link | 2 | PA12 nylon (MJF) | printed | 3.8 | 6.15 |
| [TR-H-111](../../print/head/skeleton/TR-H-111_yaw_link.step) | Yaw link | 2 | PA12 nylon (MJF) | printed | 1.5 | 4.23 |
| [TR-H-112](../../print/head/skeleton/TR-H-112_spring_hook.step) | Spring hook | 1 | PA12 nylon (MJF) | printed | 1.2 | 2.00 |
| [TR-H-113](../../print/head/skeleton/TR-H-113_test_arm.step) | Test arm | 1 | PA12 nylon (MJF) | printed | 10.8 | 5.97 |
| [TR-H-201](../../print/head/skeleton/TR-H-201_core_of_the_skull.step) | Core of the skull | 1 | PA12 nylon (MJF) | printed | 94.3 | 40.70 |
| [TR-H-202](../../print/head/skeleton/TR-H-202_hub_cap.step) | Hub cap | 1 | PA12 nylon (MJF) | printed | 10.4 | 5.82 |
| [TR-H-203](../../print/head/skeleton/TR-H-203_brake_pad.step) | Brake pad | 1 | TPU (MJF) | printed | 0.2 | 2.20 |
| [TR-H-301](../../print/head/skeleton/TR-H-301_jaw_frame.step) | Jaw frame | 1 | PA12 nylon (MJF) | printed | 35.4 | 16.21 |
| [TR-H-302](../../print/head/skeleton/TR-H-302_jaw_lever.step) | Jaw lever | 1 | PA12 nylon (MJF) | printed | 3.4 | 2.91 |
| [TR-H-303](../../print/head/skeleton/TR-H-303_jaw_link.step) | Jaw link | 1 | PA12 nylon (MJF) | printed | 0.8 | 1.83 |
| [TR-H-401](../../print/head/skeleton/TR-H-401_eye_bracket_left.step) | Eye bracket, left | 1 | PA12 nylon (MJF) | printed | 16.6 | 8.39 |
| [TR-H-402](../../print/head/skeleton/TR-H-402_eye_bracket_right.step) | Eye bracket, right | 1 | PA12 nylon (MJF) | printed | 16.6 | 8.39 |
| [TR-H-403](../../print/head/skeleton/TR-H-403_lid.step) | Lid | 2 | PA12 nylon (MJF) | printed | 3.0 | 5.47 |
| [TR-H-404](../../print/head/skeleton/TR-H-404_display_ring.step) | Display ring | 2 | PA12 nylon (MJF) | printed | 1.0 | 3.87 |
| [TR-H-405](../../print/head/skeleton/TR-H-405_lid_driver.step) | Lid driver | 2 | PA12 nylon (MJF) | printed | 1.2 | 3.97 |
| [TR-H-406](../../print/head/skeleton/TR-H-406_brow_shaft.step) | Brow shaft | 2 | PA12 nylon (MJF) | printed | 2.8 | 5.31 |
| [TR-H-407](../../print/head/skeleton/TR-H-407_brow_fork.step) | Brow fork | 2 | PA12 nylon (MJF) | printed | 1.5 | 4.23 |
| [TR-H-408](../../print/head/skeleton/TR-H-408_brow_crank.step) | Brow crank | 2 | PA12 nylon (MJF) | printed | 1.6 | 4.36 |
| [TR-H-409](../../print/head/skeleton/TR-H-409_brow_left.step) | Brow, left | 1 | TPU (MJF) | printed | 4.3 | 4.38 |
| [TR-H-410](../../print/head/skeleton/TR-H-410_brow_right.step) | Brow, right | 1 | TPU (MJF) | printed | 4.3 | 4.38 |
| [TR-H-601](../../machine/head/TR-H-601_base_plate.pdf) | Base plate | 1 | S235 steel | laser cut, Plate 6 mm or 1/4 inch | 5,977.9 | 66.64 |
| [TR-H-602](../../machine/head/TR-H-602_port_plate.pdf) | Port plate | 1 | 6061-T6 aluminium | laser cut, Plate 6 mm or 1/4 inch | 106.3 | 21.67 |
| [TR-H-603](../../machine/head/TR-H-603_cheek.pdf) | Cheek | 2 | plywood | laser cut, Birch plywood 6 mm or 1/4 inch | 112.3 | 30.74 |
| [TR-H-604](../../machine/head/TR-H-604_front_panel.pdf) | Front panel | 1 | plywood | laser cut, Birch plywood 6 mm or 1/4 inch | 40.9 | 12.75 |
| [TR-H-605](../../machine/head/TR-H-605_rear_panel.pdf) | Rear panel | 1 | plywood | laser cut, Birch plywood 6 mm or 1/4 inch | 47.5 | 11.26 |
| [TR-H-606](../../machine/head/TR-H-606_button_panel.pdf) | Button panel | 1 | 6061-T6 aluminium | laser cut, Sheet 3 mm or 1/8 inch | 101.7 | 13.39 |
| [TR-H-607](../../print/head/skeleton/TR-H-607_corner_block.step) | Corner block | 8 | PA12 nylon (MJF) | printed | 3.8 | 24.52 |
| [TR-H-608](../../print/head/skeleton/TR-H-608_voice_box.step) | Voice box | 1 | PA12 nylon (MJF) | printed | 71.6 | 31.27 |
| [TR-H-609](../../print/head/skeleton/TR-H-609_grille_with_name.step) | Grille with name | 1 | PA12 nylon (MJF) | printed | 20.4 | 9.99 |
| [TR-H-610](../../print/head/skeleton/TR-H-610_board_post.step) | Board post | 2 | PA12 nylon (MJF) | printed | 7.8 | 9.48 |

<!-- end: made parts -->

- **Nylon** means PA12 from the MJF process (HP Multi Jet Fusion), natural gray or dyed black. Glass-filled or
  "nylon-like" resin is something else.
- **TPU** is a soft plastic from the same process, about as soft as the sole of a shoe.
- Every metal part is flat with holes, or a plain turned part.

## Parts to buy

One line may cover several sizes that come in one order. A builder who has a box of metric screws and nuts at home needs
only a few of the first lines.

<!-- made by cad/head/build.py: prices -->

### Servos

| Needed | Order | Low | Likely | High | Price from | Note |
| --- | --- | --- | --- | --- | --- | --- |
| 1 × Servo ROBOTIS XC430-W240-T | 1 | 119.90 | 138.00 | 160.00 | records, 2026-12-24 | nod. Low: robotshop.com, out of stock on that day. An XL430-W250-T does not replace it: it bears 12.0 V and no more (maker) |
| 2 × Servo ROBOTIS XC330-M288-T | 2 | 206.78 | 206.78 | 240.00 | [read, 2026-12-24](https://www.robotshop.com/products/robotis-dynamixel-xc330-m288-t-smart-servo-actuator) | turn and tilt. Metal gears, two bearings at the horn. An XL330-M288-T has the same case and plug: see the cheaper version |
| 3 × Servo ROBOTIS XL330-M288-T | 3 | 82.47 | 84.00 | 105.00 | records, 2026-12-24 | jaw and two brows. Low: $27.49 each at robotis.us, the price of its sister below |
| 2 × Servo ROBOTIS XL330-M077-T | 2 | 54.98 | 54.98 | 108.38 | [read, 2026-12-24](https://www.robotis.us/dynamixel-xl330-m077-t) | lids. Sold out there on that day. High: $54.19 each from a dealer on ebay.com. With an XL330-M288-T a lid needs 0.4 s to shut instead of 0.2 s (calculated) |
| together |  | 464.13 | 483.76 | 613.38 |  |  |

### Eyes

| Needed | Order | Low | Likely | High | Price from | Note |
| --- | --- | --- | --- | --- | --- | --- |
| 2 × Half ball, clear acrylic, Ø38.1 (1 1/2 inch), flat side polished | 1 pack of 2 | 8.00 | 23.34 | 30.00 | [read, 2026-12-24](https://www.ebay.com/itm/201609963243) | Plasticraft Products. Clear cast acrylic, solid, 1 1/2 inch, polished. Low: older list price of another shop, not verified |
| 2 × Round display 1.28 inch, 240 x 240, GC9A01, with board (Waveshare 1.28inch LCD Module) | 2 | 25.06 | 29.98 | 34.18 | [read, 2026-12-24](https://www.switch-science.com/products/7347) | Waveshare 1.28inch LCD Module, the one without touch. Boards of other makers with the same chip have other outlines and do not fit the ring. Low: lcsc.com. High: walmart.com |
| 1 × Clear glue for displays (LOCA), cures under UV light, a tube of 5 ml or more | 1 tube of 5 ml, TP-2500 or like it | 5.59 | 7.58 | 15.00 | [read, 2026-12-24](https://www.walmart.com/ip/18797422945) | With $1.99 for shipping. It cures in sunlight or under a UV lamp |
| together |  | 38.65 | 60.90 | 79.18 |  |  |

### Screws, bearings, springs and small things

| Needed | Order | Low | Likely | High | Price from | Note |
| --- | --- | --- | --- | --- | --- | --- |
| 24 × Socket head screw M3 × 10, ISO 4762, 12.9 | 1 pack of 100 | 6.19 | 6.19 | 20.79 | [read, 2026-12-24](https://www.zoro.com/zoro-select-m3-050-socket-head-cap-screw-socket-black-oxide-steel-10-mm-length-100-pk-m070000300010/i/G1830011/) | Any strength from 8.8 up will do for all M3 and M4 |
| 12 × Socket head screw M3 × 12, ISO 4762, 12.9 | 1 pack of 100 | 6.65 | 6.65 | 10.00 | records, 2026-12-24 |  |
| 5 × Socket head screw M3 × 16, ISO 4762, 12.9<br>4 × Flat head screw M3 × 10, hex socket, ISO 10642, 10.9 | small packs | 6.00 | 13.00 | 25.00 | estimated, 2026-12-24 | 100 flat ones of M3 × 8 cost $5.79 at zoro.com, G2650466 |
| 3 × Socket head screw M4 × 10, ISO 4762, 12.9<br>2 × Socket head screw M4 × 20, ISO 4762, 12.9<br>1 × Socket head screw M4 × 35, ISO 4762, 12.9<br>1 × Set screw M4 × 6, flat end, ISO 4026 | packs of 4 to 10 | 10.00 | 20.00 | 32.00 | estimated, 2026-12-24 | Ten M4 × 12 cost $7.89 at zoro.com, G702508580 |
| 4 × Shoulder screw, shoulder 6 × 12, thread M5, ISO 7379, 12.9 | 1 pack of 5 | 2.69 | 13.45 | 20.00 | [read, 2026-12-24](https://www.zoro.com/zoro-select-shoulder-screw-m5-080-thr-sz-95-mm-thr-lg-12-mm-shoulder-lg-alloy-steel-5-pk-m071110600012/i/G0830304) | Shoulder screw, ground shoulder of 6 mm. The page shows $2.69; whether for one or for five is not clear, here for one |
| 1 × Shoulder screw, shoulder 8 × 25, thread M6, ISO 7379, 12.9 | 2, not sold singly | 5.79 | 12.98 | 22.29 | [read, 2026-12-24](https://www.zoro.com/ampg-shoulder-screw-m6-x-1-thr-sz-11mm-thr-lg-25-mm-shoulder-lg-alloy-steel-str700m8x25/i/G0749255) |  |
| 28 × Self-tapping screw for plastic M2 × 6, pan head | 1 pack of 100 | 5.00 | 9.99 | 12.00 | [read, 2026-12-24](https://www.walmart.com/ip/48414508) | Self-tapping, pan head. Each servo comes with some of them (maker), too few for all |
| 20 × Self-tapping screw for plastic M2 × 12, pan head<br>10 × Self-tapping screw for plastic M2.6 × 5, pan head | small packs | 6.00 | 14.00 | 22.00 | estimated, 2026-12-24 | Self-tapping, pan head |
| 57 × Nut M3, ISO 4032<br>10 × Nut M4, ISO 4032<br>29 × Nut M5, ISO 4032<br>1 × Nut M6, ISO 4032<br>2 × Thin nut M5, ISO 4035 | 1 pack of 100 M3, small packs of the others | 10.00 | 18.00 | 32.00 | estimated, 2026-12-24 | 100 nuts M3 cost $3.39 at zoro.com, G6083515. The two thin M5 are jam nuts, DIN 439. They come only in packs |
| 2 × Washer M3, 200 HV<br>14 × Washer M5, 200 HV<br>4 × Large washer M3, ISO 7093<br>1 × Shim 8 × 14 × 1, DIN 988 | small packs | 8.00 | 15.00 | 25.00 | estimated, 2026-12-24 | ISO 7093 is the large washer, 9 mm across. DIN 988 is a shim ring |
| 34 × Disc spring 8 × 3.2 × 0.3, DIN 2093 | 3 packs of 12 | 15.00 | 27.00 | 50.00 | [estimated, 2026-12-24](https://www.mcmaster.com/metric-belleville-springs) | Seen there without a price: 3.2 inside, 8 outside, 0.3 thick, 0.55 high, 12 in a pack. Take them for the size, not for the word Belleville |
| 12 × Disc spring 8 × 3.2 × 0.2, DIN 2093 | 1 pack of 25 | 12.65 | 12.65 | 25.00 | [read, 2026-12-24](https://www.zoro.com/spec-disc-spring-steel-id-0126-in-pk10-bd0080200032/i/G2978967/) |  |
| 10 × Ball bearing 693ZZ, 3 × 8 × 4 | 1 pack of 10 | 4.80 | 12.45 | 23.00 | [read, 2026-12-24](https://www.ebay.com/itm/375528098228) |  |
| 2 × Ball bearing F686ZZ, 6 × 13 × 5, flange 15 | 1 pack of 10 | 13.04 | 13.49 | 21.38 | [read, 2026-12-24](https://www.walmart.com/ip/173193341) | Two are needed. High: two from EZO at zoro.com |
| 2 × Ball bearing 688ZZ, 8 × 16 × 5 | 1 pack of 10 | 4.50 | 4.50 | 29.99 | [read, 2026-12-24](https://dfrobot.com/product-807.html) | Two are needed |
| 2 × Ball bearing 6704-2RS, 20 × 27 × 4 | 2 | 11.98 | 11.98 | 29.00 | [read, 2026-12-24](https://vxb.com/products/mr6704-2rs-ball-bearing-double-sealed-bore-dia-20m) | 20 × 27 × 4, sold for bicycles |
| 4 × Pot magnet, neodymium, 16 × 5, countersunk hole for M3, about 45 to 50 N | 4 | 11.00 | 11.00 | 20.79 | [read, 2026-12-24](https://kjmagnetics.com/mm-a-16-neodymium-countersunk-mounting-magnet) | 16 × 5, 11 lb. Its hole is meant for a small countersunk screw; that M3 fits was not verified. High: 16 pieces for M3 at totalelement.com |
| 1 × Tension spring 5/16 × 2 inch, wire 0.041 (7.9 × 50.8 × 1.04), stainless, with hooks | 1 pack of 3 | 11.85 | 11.85 | 15.00 | [read, 2026-12-24](https://www.zoro.com/midwest-fastener-516-x-0041-x-2-18-8-stainless-steel-extension-springs-3pk-38813/i/G902516873) | Midwest Fastener 38813. Its ends were not shown: it needs a hook or a loop at both |
| 1 × Tension spring 5 × 22 × 0.4 with hooks | 1 box of small tension springs | 5.00 | 9.00 | 15.00 | [estimated, 2026-12-24](https://www.homedepot.com/p/327599350) | Not critical: any one of about 5 × 22 with a wire of 0.4 that pulls 0.5 to 2 N. That box of 84 costs $5.97, its sizes are not stated |
| 1 × Foam tape, one side sticky, 10 mm wide, about 1 mm thick, 1 m<br>16 × Cable tie 2.5 × 100<br>1 × Cord, polyester or nylon, 2 mm, 0.3 m: the lanyard<br>1 × Elastic cord 3 mm, 0.5 m: holds the collar in its groove | 1 roll, 1 pack, 1 m each | 8.00 | 16.00 | 28.00 | estimated, 2026-12-24 |  |
| together |  | 164.14 | 259.18 | 478.24 |  |  |

### Bought parts of the stand

| Needed | Order | Low | Likely | High | Price from | Note |
| --- | --- | --- | --- | --- | --- | --- |
| 21 × Socket head screw M5 × 20, ISO 4762, 12.9 | 1 pack of 100 | 12.25 | 12.25 | 19.29 | [read, 2026-12-24](https://www.zoro.com/i/G0690383/) | Take 12.9: one of them is the stop pin of the nod |
| 6 × Flat head screw M5 × 20, hex socket, ISO 10642, 10.9<br>4 × Button head screw M5 × 10, ISO 7380, 10.9 | 1 pack each | 9.00 | 13.00 | 20.00 | [estimated, 2026-12-24](https://zoro.com/zoro-select-m5-080-socket-head-cap-screw-black-oxide-steel-20-mm-length-100-pk-m074000500020/i/G1816827) | 100 of the first cost $5.95 there. Four of the second hold the foot plate, on the stand or on the robot |
| 1 × Stop button, red mushroom 40, latches, two breaking contacts (IDEC YW1B-V4E02R) | 1 | 11.68 | 16.00 | 27.78 | [estimated, 2026-12-24](https://uk.rs-online.com/web/p/emergency-stop-push-buttons/1682546) | Low: octopart.com, currency not stated. £12.61 at RS in Britain |
| 1 × Start button, green, one closing contact (IDEC YW1B-M1E10G) | 1 | 6.40 | 10.00 | 20.00 | [estimated, 2026-12-24](https://octopart.com/part/idec/YW1B-M1E10G) | Low: octopart.com, currency not stated. €9.17 with tax at buerklin.com in Germany |
| 1 × Loudspeaker Dayton Audio DMA45-4, 1.5 inch, 4 ohm, flange 46 × 46 | 1 | 19.95 | 19.95 | 25.00 | [read, 2026-12-24](https://www.parts-express.com/Dayton-Audio-DMA45-4-1-1-2-Dual-Magnet-Aluminum-Cone-Full-Range-Driver-4-Ohm-295-580) |  |
| 1 × Voice board Seeed ReSpeaker Lite (USB, two microphones, amplifier) | 1 | 24.90 | 24.90 | 29.12 | [read, 2026-12-24](https://www.seeedstudio.com/ReSpeaker-Lite-p-5928.html) | The kind without the XIAO controller is enough |
| 1 × Small USB hub with a cable, three sockets or more, at most 100 × 40 × 20 | 1 | 6.39 | 9.99 | 31.40 | [read, 2026-12-24](https://www.walmart.com/ip/1840320867) | Any small one with three free sockets |
| 4 × Rubber foot, self-adhesive, Ø22 × 10 | 1 pack | 5.00 | 10.00 | 17.00 | [estimated, 2026-12-24](https://uk.rs-online.com/web/p/anti-slip-pads/0236470) | Self-adhesive, about 22 × 10. Six cost £9.60 at RS in Britain |
| together |  | 95.57 | 116.09 | 189.59 |  |  |

### Everything in this folder

|  | Low | Likely | High |
| --- | --- | --- | --- |
| Servos | 464 | 484 | 613 |
| Eyes | 39 | 61 | 79 |
| Screws, bearings, springs and small things | 164 | 259 | 478 |
| Bought parts of the stand | 96 | 116 | 190 |
| Printed parts, skeleton | 126 | 205 | 397 |
| Printed parts, stand | 46 | 75 | 145 |
| Metal and plywood parts, skeleton | 54 | 103 | 200 |
| Metal and plywood parts, stand | 99 | 156 | 258 |
| together | 1,088 | 1,460 | 2,361 |

<!-- end: prices -->
