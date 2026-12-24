# 12. Wire the leg

**Status, December 2026: designed, calculated and simulated. Not approved for purchase, not bought, not built.** The
circuit board TR-E-101-102 with controller and supervisor is designed, and nobody has ordered one yet. How to order it
and how to test it stands in [`electrical/pcb/README.md`](../../electrical/pcb/README.md). Without it you can build and
wire the box, but not finish this chapter.

**What you will have at the end:** a steel box that feeds the three drives of the leg, two red buttons that cut this
power whatever any program does, and the cables on the leg. Every stop has been tested ten times before a drive gets
power.

![Block diagram of the leg with its electronics box](images/wiring/blocks-leg.svg)

**Cost:** the lists `box` and `leg` in [`electrical/bill.yaml`](../../electrical/bill.yaml). [Chapter
10](10-order-the-leg.md) orders them.

**Why it is built this way:** [`electrical/README.md`](../../electrical/README.md).

| Part | What you do | Time (estimated) |
| --- | --- | --- |
| [A](#part-a-the-box) | Box: holes, rails, modules | 1 day |
| [B](#part-b-wire-the-box) | 17 steps of wiring in the box | 2 days |
| [C](#part-c-cables-into-the-box) | Cables of buttons, supplies and sensors | 3 hours |
| [D](#part-d-tests-before-power) | Tests with the meter, no power | 2 hours |
| [E](#part-e-first-power-without-drives) | First power without drives, every stop | 3 hours |
| [F](#part-f-the-harness-of-the-leg) | Harness of the leg | 4 hours |
| [G](#part-g-first-power-with-drives) | First power with drives | 1 hour |

**Before you start:** the tests on the motor rig are finished (chapters 4 to 9), the leg is built ([chapter
11](11-build-the-leg.md)), and each of its drives has its own number on the CAN line ([chapter
8](08-set-up-the-drives.md)). All drives leave the factory with the same number. Three of them on one cable then
answer at the same time.

**Parts from the motor rig:** a part with the same ID in the rig's list does the same job, sometimes from another
maker. When you are done with the rig, take it over if it meets what stands behind `need` in
[`bill.yaml`](../../electrical/bill.yaml).

## Safety

- **Read the [rules](../../electrical/README.md#rules-for-everyone-who-works-on-it) first.** They are nine short
  points.
- **Mains voltage, the voltage of a wall outlet, can kill.** Never open the two supplies. Pull their mains plugs
  before you work on a wire that leads to them.
- **48 V welds rings and tools to wires.** No rings, no watch. Cover what you do not work on.
- **The bus capacitor stays charged.** Before you touch anything: supplies off, BUS LIVE dark, and less than 5 V
  measured between XD1 and XD0.
- **The leg breaks fingers.** From part G on nobody reaches into the leg or stands closer than 1 m while the supply is
  on.
- **Not alone.** From part E on a second person is in the room and knows the red buttons.

## Tools

| Tool | Size | For |
| --- | --- | --- |
| Drill, step drill or hole saws | 3, 3.2, 4.3, 5.3, 6.5, 8 mm, and 12.5, 16.5, 20.5, 22.5 mm | plate, rails, walls of the box |
| Center punch, half-round file, small hacksaw | | holes, DIN rail |
| Wire stripper | 24 to 14 AWG | |
| Crimp tool for ferrules | 0.25 to 2.5 mm² | every stranded wire in a terminal |
| Crimp tool for insulated lugs | up to 2.5 mm² | earth lugs, diode bridge, capacitor |
| Soldering iron, solder, hot-air gun | | plugs, resistors, modules |
| Screwdrivers | PH1, PH2, flat 2.5, 3.5 and 5.5 mm | |
| Wrenches | 7 and 10 mm, and an adjustable one that opens to 30 mm | M4, M6, glands, CAN socket |
| Multimeter | with a beeper, reads 0.1 Ω | `METER` |
| Two test leads with clips | | hands free for measuring |

You also need heat-shrink tube, cable ties, numbers for the wires, heat paste and masking tape (`SLEEVE-SET`).

## How to read the pictures and tables

- **`K1: 3`** means terminal 3 of part K1. The names of the parts are in the first picture of part A. The names of the
  terminals are printed on the parts. **F** is the big feed terminal of a distribution block.
- **If your part has other names on it, stop.** Look into its data sheet, find the terminal that does the same, and
  write the new name into the table before you connect anything.
- **0 V and earth are two things.** 0 V is the minus side of the supplies. Earth, in the US called ground, is the
  third pin of the mains plug and all metal that somebody can touch. The two meet at one point only, through wire 104.
- **Every wire has a number.** Put it on both ends.
- **Lengths** have something in hand. Lay the wire first, then shorten it.
- **Ends:** a stranded wire gets a ferrule where it goes into a terminal. Strip it as long as the metal part of the
  ferrule, push the ferrule on until no copper shows, crimp, and tug. Where the table says something else, do that.
- **Two wires in one terminal:** contactors and lamps have room for two ferrules side by side. At the stop relay both
  wires go into one twin ferrule.
- **The pictures are maps.** Your wires may take other ways. Keep the thick red and black ones 20 mm away from the
  thin green ones, and let them cross at right angles.

<!-- table: colors -->
| Color | Meaning |
| --- | --- |
| red | 48 V, plus |
| black | 0 V of the 48 V side, and the links from the other 0 V blocks to the star point |
| brown | 24 V, plus |
| blue | 24 V, minus |
| orange | 5 V |
| grey | 0 V of the logic |
| yellow | stop circuit, channel 1 |
| white | stop circuit, channel 2 |
| violet | start and feedback of the stop circuit, coils |
| green | signals of the Teensy |
| pink | 3.3 V |
| green-yellow | earth and frame |
<!-- end -->

**After each step of part B and C** go down its table with the meter: less than 0.3 Ω between both ends of every wire.
Then tug at both ends. A wire that moves gets a new ferrule. This takes a minute and saves an evening.

## Part A. The box

### A1. Lay everything out

![Where everything sits on the mounting plate](images/wiring/box-layout.svg)

The box stands on a long side, with its door hinged at the bottom. The contactors must stand upright: with a DC coil
they work properly only in this position (maker).

1. Take the mounting plate out of the box and lay it on the table, the long side toward you. Write "UP" on its upper
   edge.
2. Lay all parts on it as in the picture. The sizes in the picture are rounded, so your parts may need a few
   millimeters more or less. Every terminal must be reachable with a screwdriver.
3. Mark the holes for the rails and modules through the parts. Mark the four holes of the plate TR-E-103.
4. Drill 4.3 mm for M4 and 3.2 mm for M3. Deburr both sides.

**Right when** everything lies on the plate without touching, nothing stands over its edge, and the holes at its
corners stay free. The picture shows the space that the parts need. Your plate may be larger.

### A2. Holes in the walls

![Holes in the four walls](images/wiring/box-holes.svg)

**Before you drill,** hold each part against its place with the mounting plate inside: a gland needs room for its nut
on the inside. Measure the thread of each part. The sizes below are the usual ones.

<!-- table: holes -->
| Hole | Wall | Size | Along the mounting plate | In front of it | For |
| --- | --- | --- | --- | --- | --- |
| A | left | 20.5 mm | 60 mm below the upper edge | 60 mm | M20 gland, supply lead |
| B | left | 6.5 mm | 116 mm below the upper edge | 40 mm | M6 earth stud |
| C | left | 12.5 mm | 160 mm below the upper edge | 60 mm | M12 gland, 24 V adapter |
| D | left | 12.5 mm | 195 mm below the upper edge | 60 mm | M12 gland, wire to the frame |
| E | left | 4 × 4.3 mm | 292 mm below the upper edge | 70 mm | fan, four holes, 71.5 mm apart, around this point |
| F | right | 20.5 mm | 47 mm below the upper edge | 60 mm | M20 gland, OUT-A |
| G | right | 20.5 mm | 92 mm below the upper edge | 60 mm | M20 gland, OUT-B |
| H | right | 16.2 mm | 140 mm below the upper edge | 60 mm | M12 socket, CAN |
| J | right | 20 mm | 178 mm below the upper edge | 60 mm | rubber grommet, USB |
| K | right | 16.5 mm | 213 mm below the upper edge | 45 mm | M16 gland, emergency stop |
| L | right | 16.5 mm | 213 mm below the upper edge | 77 mm | M16 gland, second stop switch |
| M | right | 16.5 mm | 213 mm below the upper edge | 109 mm | M16 gland, load cell |
| N | right | 16.5 mm | 213 mm below the upper edge | 141 mm | M16 gland, thermistors |
| P | upper | 22.3 mm | 28 mm from the left edge | 130 mm | START button |
| Q | upper | 22.3 mm | 74 mm from the left edge | 130 mm | red lamp |
| R | upper | 22.3 mm | 120 mm from the left edge | 130 mm | green lamp |
| S | upper | 8 mm | 166 mm from the left edge | 130 mm | BUS LIVE lamp |
<!-- end -->

The tools of the list make all of these holes: 16.5 mm is right for H too, 20.5 mm for J, and 22.5 mm for P, Q and R.

1. Put masking tape on the walls, mark the centers and punch them.
2. Drill 3 mm first, then open the holes with the step drill. Work from outside. Hold the box in a vise or have
   somebody hold it.
3. Deburr both sides and vacuum out all chips. One chip under a board is a short circuit.

### A3. The plate TR-E-103

The resistors, the diode bridge and the thermal switch get warm. They sit on an aluminium plate that stands 15 mm in
front of the mounting plate, in the wind of the fan.

![Aluminium plate TR-E-103 with its parts](images/wiring/tr-e-103.svg)

1. Lay R1 to R4, D1 and TH1 on the plate as in the picture and mark their holes. Drill 3.2 mm for M3, 4.3 mm for M4
   and 5.3 mm for M5. Deburr, and wipe the plate clean.
2. **Check TH1:** meter from each of its legs to its metal back. It must show OL. If it does not, put the insulating
   pad under it and the sleeve on its screw (`TO220-PAD`).
3. Put a thin layer of heat paste under each part and screw it down.
4. Put the mounting plate on two pieces of wood, so that you reach its back. Mount TR-E-103 on it with the 15 mm
   spacers and four screws M4 × 30 from behind. Put a toothed washer between nut and aluminium, so that both plates
   are joined.

**Right when** each resistor sits flat, and the meter shows less than 0.5 Ω from TR-E-103 to a bare spot of the
mounting plate.

### A4. Rails and parts

The mounting plate still lies on the table, because the nuts sit behind it.

1. Saw the rail into 332, 162 and 114 mm. Deburr. Screw each piece down at both ends, the long one in the middle too.
2. Clip on the parts in the order of the picture, with an end stop at both ends of each row.
3. **K3 and K5 look alike. K3 has the 12 V coil, K5 the 24 V coil.** Write "K3 12 V" and "K5 24 V" on relays and
   sockets now.
4. Put a fuse of 15 A into F1, F2 and F3, and one of 3 A into F4. They must be marked 80 V, F4 may have 32 V.
5. Screw nylon standoffs to the plate and put U1, U2, U5 and U6 on them. U1 and U5 come off again when you solder
   their wires, so one screw each is enough for now.
6. The circuit board TR-E-101-102 gets eight standoffs and eight screws of nylon, without washers, because copper
   begins beside its holes. Its left half is SUP in the pictures, its right half IO.
7. Put the capacitor C1 into its ring clamp, terminals up.

**Right when** no part moves when you push it, and nothing touches the back of the board.

### A5. The mounting plate goes into the box

1. Scrape the paint off around hole B, inside and outside, in a ring as wide as a toothed washer.
2. Put the screw M6 × 25 through it from outside, with a toothed washer on each side of the wall, and tighten the nut.
   This is the earth stud **PE**. The ring lugs go on it inside, with a toothed washer between them and the second nut
   on top.
3. Do the same at the door: use its own earth stud, or drill 6.5 mm near the hinge and use an M6 screw. Its wire comes
   in step 02.
4. Put the mounting plate into the box, with a toothed washer under each of its nuts. Hold it by its edges, not by the
   parts.
5. Measure from the PE stud to a bare spot of the mounting plate and of each wall: less than 0.5 Ω. If it is more,
   there is paint under a washer.
6. Now come the parts in the walls. Before, they would have been in the way. Screw the fan to the left wall on 15 mm
   spacers, with the four screws M4 × 50 from outside. The arrow on its housing points into the box.
7. Put START, the two lamps and the BUS LIVE lamp into the upper wall, the CAN socket X3 and the glands into the side
   walls. The grommet comes in step 16, with its cable.

**Right when** the door closes, and no part in a wall touches one on the plate.

### A6. Prepare the modules

Do this before you wire them. Later you cannot reach them well.

| Module | Do | Right when |
| --- | --- | --- |
| Circuit board TR-E-101-102 | Test it on the table first, [step 1 to 7 of its page](../../electrical/pcb/README.md#when-the-boards-arrive). Then set S101, the block with three small switches: the one beside **0** on, those beside 1 and 2 off | the test is passed, and the meter shows 119 to 137 Ω between CAN0_H and CAN0_L |
| Teensy | The test of the board has already asked you to cut the thin trace between the two pads marked VIN and VUSB on its underside. Without the cut the box and the computer feed each other. After it a USB cable alone no longer feeds the Teensy. So load the program of [chapter 7](07-flash-the-teensy.md) while it sits on the board on your table, with 5 V from the lab supply. Then take the Teensy out of its sockets | OL between the pads |
| Stop relay KS | With no power on it, open the small cover on its front and set three switches. **mode:** two channels with detection of shorts across contacts, monitored start with falling edge. **n = 5** and **t = 0.3 s**: a delay of 1.5 s. Take each position from the tables in its manual, because nobody here has seen this relay yet. Its terminal blocks can be pulled off: write the names of the terminals on each block, and draw a line across block and relay | all three switches as in the manual. Parts E3 and E4 prove it |
| Load-cell amplifier U5 | Compare its print with the names in step 18. VDD may be called 3V3 or AVDD, MOSI DIN, MISO DOUT. A+ and A− are the inputs AIN0 and AIN1. If there is no E+ and E−, join them with VDD and GND | every name found |
| Fan | Cut off its plug. Usual colors: yellow +5 V, black 0 V, blue speed, green not used. Compare with the maker's sheet | |
| 24 V adapter | Pull its mains plug. Cut off the small plug, strip the wires and keep them apart. Plug it in, measure which wire is plus, and pull the mains plug again. Mark plus brown and minus blue | 23.3 to 24.7 V |
| CAN socket X3 | Measure which of its five wires belongs to which contact, and mark them 1 to 5. Cut off 2 and 3 and cover the ends | below 0.3 Ω each |

## Part B. Wire the box

Both supplies are unplugged and stay so until part E. The Teensy is not in its socket.

U1 and U5 come off their standoffs whenever you solder a wire to them. Each gets all its screws when its last wire is
on: U1 after step 15, U5 after step 18.

### Step 01. 48 V main path

![Step 01](images/wiring/step-01.svg)

<!-- table: step-01 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 106 | F1: 2 | K1: 1 | 14 AWG red | 250 mm |  |
| 107 | K1: 2 | K1: 3 | 14 AWG red | 200 mm |  |
| 108 | K1: 4 | K1: 5 | 14 AWG red | 200 mm |  |
| 109 | K1: 6 | K2: 1 | 14 AWG red | 250 mm | K1: 6 also takes 119, K2: 1 also takes 129 |
| 110 | K2: 2 | K2: 3 | 14 AWG red | 200 mm |  |
| 111 | K2: 4 | K2: 5 | 14 AWG red | 200 mm |  |
| 112 | K2: 6 | U1: IP+ | 14 AWG red | 250 mm | U1: solder, K2: 6 also takes 122 |
| 113 | U1: IP- | U2: IN+ | 14 AWG red | 150 mm | U1: solder |
| 115 | U2: OUT+ | XD1: F | 14 AWG red | 200 mm |  |
<!-- end -->

- **Wire 106 gets a second skin:** a 6 mm heat-shrink tube over its whole length, up to both terminals. Wires 101 and
  106 are the only ones in the box that carry 48 V before START. If one of them touches a 24 V wire, nothing in the box
  ends that ([why](../../electrical/boards.md#when-48-v-touch-the-24-v-side)). So lay both apart from all other wires.
- The wire goes through all three contacts of each contactor, one after the other. Three short arcs go out sooner than
  one.
- **IN and OUT of the clamp must not be swapped,** nor plus and minus. It does not survive that.
- U1: solder wires 112 and 113 while the module is off its standoffs. Both carry the whole current of the drives, so
  the solder must flow through the holes.

### Step 02. 0 V star point and earth

![Step 02](images/wiring/step-02.svg)

<!-- table: step-02 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 104 | PE: b | XD0: 1 | 14 AWG green-yellow | 350 mm | PE: ring lug M6 |
| 114 | U2: IN- | XD0: 2 | 14 AWG black | 250 mm |  |
| 116 | U2: OUT- | XD0: 3 | 14 AWG black | 200 mm |  |
| 137 | PE: d | DOOR: stud | 14 AWG green-yellow | 700 mm | PE: ring lug M6, DOOR: ring lug M6 |
| 204 | XD3: 1 | XD0: 9 | 14 AWG black | 350 mm |  |
| 406 | XD4: 1 | XD0: 10 | 14 AWG black | 300 mm |  |
<!-- end -->

- Wire 104 is the only joint between 0 V and earth. There must be no other one.
- Leave the feed terminal F of XD0 and XD3 free. The supplies come there in step 20.

### Step 03. Brake resistor and bus capacitor

**A capacitor that is connected the wrong way round bursts.** The stripe on its side marks minus.

![Step 03](images/wiring/step-03.svg)

<!-- table: step-03 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 117 | U2: BR1 | R2: 1 | 14 AWG red | 550 mm | R2: solder |
| 118 | U2: BR2 | R2: 2 | 14 AWG red | 500 mm | R2: solder |
| 127 | XD1: 1 | C1: + | 14 AWG red | 200 mm | C1: ring lug M5 |
| 128 | C1: - | XD0: 5 | 14 AWG black | 250 mm | C1: ring lug M5 |
<!-- end -->

- R2 gets hot. No wire may touch it.
- It does not matter which end of R2 gets which wire.

### Step 04. Precharge path

![Step 04](images/wiring/step-04.svg)

<!-- table: step-04 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 119 | K1: 6 | K5: 11 | 14 AWG red | 300 mm | K1: 6 also takes 109 |
| 120 | K5: 14 | K5: 21 | 14 AWG red | 100 mm |  |
| 121 | K5: 24 | R1: 1 | 14 AWG red | 600 mm | R1: solder |
| 122 | R1: 2 | K2: 6 | 14 AWG red | 400 mm | R1: solder, K2: 6 also takes 112 |
<!-- end -->

- START fills the capacitors through this path first. The current runs through two contacts of K5 and through R1.

### Step 05. Bleeders and diode bridge

![Step 05](images/wiring/step-05.svg)

<!-- table: step-05 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 123 | R1: 2 | R3: 1 | 14 AWG red | 100 mm | R1: solder, R3: solder |
| 124 | R3: 2 | R4: 2 | 16 AWG black | 200 mm | R3: solder, R4: solder |
| 125 | R4: 2 | XD0: 8 | 16 AWG black | 450 mm | R4: solder |
| 126 | XD1: 4 | R4: 1 | 14 AWG red | 650 mm | R4: solder |
| 129 | K2: 1 | D1: + | 14 AWG red | 500 mm | D1: blade 6.3 mm, K2: 1 also takes 109 |
| 130 | D1: - | XD0: 4 | 14 AWG black | 500 mm | D1: blade 6.3 mm |
<!-- end -->

- D1 has four blades. The corner with the cut edge is **+**, the opposite one is **−**. The two marked **~** stay
  empty: put a piece of heat-shrink tube over them.
- D1 protects against a swapped supply. It hangs behind K1, on K2: 1. The wrong way round it is a short circuit. Tests
  C7 and C8 find that.

### Step 06. Outputs

![Step 06](images/wiring/step-06.svg)

<!-- table: step-06 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 131 | XD1: 2 | F2: 1 | 14 AWG red | 150 mm |  |
| 132 | XD1: 3 | F3: 1 | 14 AWG red | 150 mm |  |
| 133 | F2: 2 | X1: + | 14 AWG red | 600 mm | X1: solder |
| 134 | XD0: 6 | X1: - | 14 AWG black | 600 mm | X1: solder |
| 135 | F3: 2 | X2: + | 14 AWG red | 600 mm | X2: solder |
| 136 | XD0: 7 | X2: - | 14 AWG black | 600 mm | X2: solder |
<!-- end -->

- **Push the wires through the glands F and G before you solder the sockets on.** A socket does not fit through a
  gland.
- Use the sockets with the hidden contacts (`XT60-F`). They carry voltage, so nobody may be able to touch them. Plus
  and minus are molded into the plastic.
- Put a heat-shrink tube over each soldered contact. Close both sockets with their caps.
- **A gland does not hold two loose wires.** Shrink 50 mm of tube around each pair where its gland grips it, a second
  one over it if the pair is still too thin, and tighten the gland. Pull: nothing may move.

### Step 07. 24 V

![Step 07](images/wiring/step-07.svg)

<!-- table: step-07 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 203 | F4: 2 | XD2: F | 20 AWG brown | 200 mm |  |
| 205 | XD2: 1 | KS: A1 | 20 AWG brown | 300 mm |  |
| 206 | XD3: 2 | KS: A2 | 20 AWG blue | 400 mm |  |
| 207 | XD2: 2 | U4: +Vin | 20 AWG brown | 200 mm |  |
| 208 | XD3: 3 | U4: -Vin | 20 AWG blue | 250 mm |  |
| 209 | XD2: 3 | SUP: 24V | 18 AWG brown | 350 mm |  |
| 426 | XD3: 7 | SUP: 0V2 | 18 AWG blue | 300 mm |  |
<!-- end -->

- Each half of the circuit board has two 0 V terminals, 0V and 0V2. Both must be connected. With one of them missing, a
  broken wire could keep a relay on.

### Step 08. 5 V and 0 V of the logic

![Step 08](images/wiring/step-08.svg)

<!-- table: step-08 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 401 | U4: +Vout | XV: 1 | 20 AWG orange | 250 mm | XV: bare, 11 mm |
| 402 | XV: 2 | IO: 5V | 24 AWG orange | 250 mm | XV: bare, 11 mm |
| 403 | XV: 3 | SUP: 5V | 24 AWG orange | 200 mm | XV: bare, 11 mm |
| 405 | U4: -Vout | XD4: F | 20 AWG grey | 350 mm |  |
| 407 | XD4: 2 | IO: 0V | 20 AWG grey | 350 mm |  |
| 408 | XD4: 3 | SUP: 0V | 18 AWG grey | 250 mm |  |
| 427 | XD4: 12 | IO: 0V2 | 20 AWG grey | 250 mm |  |
<!-- end -->

- XV is a lever connector: no ferrule, open the lever, push 11 mm of bare wire in until it stops, close.

### Step 09. Relay K3 and coil line A

![Step 09](images/wiring/step-09.svg)

<!-- table: step-09 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 210 | SUP: K3+ | TH1: 1 | 20 AWG violet | 350 mm | TH1: solder |
| 211 | TH1: 2 | K3: A1 | 20 AWG violet | 300 mm | TH1: solder |
| 212 | K3: A2 | XD3: 4 | 20 AWG blue | 350 mm |  |
| 213 | XD2: 4 | K3: 31 | 20 AWG brown | 250 mm |  |
| 214 | K3: 34 | KS: 37 | 20 AWG violet | 250 mm |  |
| 215 | KS: 38 | K1: A1 | 20 AWG violet | 350 mm |  |
| 216 | K1: A2 | XD3: 5 | 20 AWG blue | 350 mm |  |
<!-- end -->

- On many contactors the terminal A2 exists twice, above and below. They are the same. Use the one that lies better.
- **Wire 215 must never reach K1: 1,** where 48 V stand before START. Tie it to wire 216 close to the contactor. Then
  it stays away, even when it slips out of K1: A1.
- TH1: solder, and put a tube over each leg.

### Step 10. Coil line B

![Step 10](images/wiring/step-10.svg)

<!-- table: step-10 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 217 | XD2: 5 | K3: 41 | 20 AWG brown | 250 mm |  |
| 218 | K3: 44 | KS: 47 | 20 AWG violet | 250 mm |  |
| 219 | KS: 48 | K5: 31 | 20 AWG violet | 500 mm | KS: 48 also takes 227, both in one twin ferrule |
| 227 | KS: 48 | KS: 23 | 20 AWG violet | 100 mm | KS: 48 also takes 219, both in one twin ferrule |
| 228 | KS: 24 | K5: 34 | 20 AWG violet | 500 mm | K5: 34 also takes 229 |
| 229 | K5: 34 | K2: A1 | 20 AWG violet | 200 mm | K5: 34 also takes 228, K2: A1 also takes 220 |
| 220 | K2: A1 | K5: A1 | 20 AWG violet | 250 mm | K2: A1 also takes 229 |
| 221 | K5: A2 | XD3: 6 | 20 AWG blue | 250 mm |  |
| 222 | K2: A2 | SUP: K2- | 20 AWG violet | 500 mm |  |
<!-- end -->

- This line holds itself. START closes KS 23-24, K5 pulls in, and then its contact 31-34 keeps K5 and K2 on. Once K5
  has let go, the line stays dead until the next START.
- At KS: 48 the wires 219 and 227 share a twin ferrule. Wire 227 is a short bridge along the lower edge of the relay.

### Step 11. The two channels of the stop circuit

![Step 11](images/wiring/step-11.svg)

<!-- table: step-11 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 301 | KS: S11 | XS: 1 | 20 AWG yellow | 450 mm |  |
| 306 | XS: 3 | K3: 11 | 20 AWG yellow | 400 mm |  |
| 307 | K3: 14 | KS: S12 | 20 AWG yellow | 150 mm | KS: S12 also takes 315, both in one twin ferrule |
| 308 | KS: S21 | XS: 4 | 20 AWG white | 450 mm |  |
| 313 | XS: 6 | K3: 21 | 20 AWG white | 400 mm |  |
| 314 | K3: 24 | KS: S22 | 20 AWG white | 150 mm |  |
<!-- end -->

- Yellow is channel 1, white is channel 2. They must not be swapped or joined anywhere. The stop relay notices a joint
  and refuses to start.

### Step 12. START and the feedback loop

![Step 12](images/wiring/step-12.svg)

<!-- table: step-12 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 315 | KS: S12 | S2: 3 | 20 AWG violet | 450 mm | KS: S12 also takes 307, both in one twin ferrule |
| 316 | S2: 4 | K1: 21 | 20 AWG violet | 350 mm |  |
| 317 | K1: 22 | K2: 21 | 20 AWG violet | 250 mm |  |
| 318 | K2: 22 | K5: 41 | 20 AWG violet | 250 mm |  |
| 319 | K5: 42 | KS: S34 | 20 AWG violet | 400 mm |  |
<!-- end -->

- This line runs through 21-22 of both contactors and 41-42 of K5. If one of them is stuck, START does nothing. Use
  exactly these contacts.
- Wire 315 goes into the same twin ferrule as wire 307.

### Step 13. Stop request, contactor feedback, heartbeat, permit

![Step 13](images/wiring/step-13.svg)

<!-- table: step-13 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 320 | XD2: 7 | KS: 13 | 20 AWG brown | 300 mm |  |
| 321 | KS: 14 | IO: STOP | 24 AWG green | 500 mm |  |
| 322 | XD2: 8 | K1: 13 | 20 AWG brown | 400 mm |  |
| 323 | K1: 14 | K2: 13 | 20 AWG violet | 250 mm |  |
| 324 | K2: 14 | IO: FB | 24 AWG green | 500 mm |  |
| 410 | IO: HB | SUP: HB | 24 AWG green | 100 mm |  |
| 411 | IO: PERMIT | SUP: PERMIT | 24 AWG green | 150 mm |  |
<!-- end -->

- Wires 321 and 324 carry 24 V. **They belong to STOP and FB, never to another terminal of the board.**

### Step 14. Lamps and fan

![Step 14](images/wiring/step-14.svg)

<!-- table: step-14 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 223 | XD2: 6 | H1: X1 | 20 AWG brown | 600 mm | H1: X1 also takes 224 |
| 224 | H1: X1 | H2: X1 | 20 AWG brown | 300 mm | H1: X1 also takes 223 |
| 225 | H1: X2 | IO: LAMP_R | 24 AWG green | 1000 mm |  |
| 226 | H2: X2 | IO: LAMP_G | 24 AWG green | 950 mm |  |
| 404 | XV: 4 | FAN1: + | 24 AWG orange | 650 mm | XV: bare, 11 mm, FAN1: splice |
| 409 | XD4: 4 | FAN1: - | 24 AWG grey | 750 mm | FAN1: splice |
| 412 | IO: FAN | FAN1: PWM | 24 AWG green | 750 mm | FAN1: splice |
<!-- end -->

- Solder the three fan wires and cover them. The green one stays open: cut it short and put a tube over it.

### Step 15. Current sensor

![Step 15](images/wiring/step-15.svg)

<!-- table: step-15 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 421 | IO: 3V3_CUR | U1: VCC | 24 AWG pink | 600 mm | U1: solder |
| 422 | IO: 0V_CUR | U1: GND | 24 AWG grey | 600 mm | U1: solder |
| 423 | U1: OUT | IO: IBUS | 24 AWG green | 550 mm | U1: solder |
<!-- end -->

- A terminal FAULT, if your module has one, stays empty.

### Step 16. CAN and USB

![Step 16](images/wiring/step-16.svg)

<!-- table: step-16 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 418 | IO: CAN0_H | X3: 4 | C11, black | 300 mm | X3: own wire |
| 419 | IO: CAN0_L | X3: 5 | C11, grey | 300 mm | X3: own wire |
| 420 | XD4: 10 | X3: 1 | C11, brown | 450 mm | X3: own wire |
| 424 | IO: USB | U6: device | USB cable | 300 mm | IO: plug, U6: plug |
| 425 | U6: host | PC: USB | USB cable | 2000 mm | U6: plug, PC: plug |
<!-- end -->

- Wires 418, 419 and 420 are the socket's own wires, with the numbers from A6. Twist 418 and 419 with each other up to
  20 mm before the module.
- Cable 425 goes through the hole J: first the plug through the bare hole, then cut the grommet open on one side, lay
  it around the cable and press it in. Do not plug the cable into the computer yet.

### Step 17. Voltage sense wires and the BUS LIVE lamp

![Step 17](images/wiring/step-17.svg)

<!-- table: step-17 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 431 | XD1: 6 | R6: 1 | leg of R6 |  | tube over the bare leg |
| 432 | R6: 2 | IO: VBUS | 24 AWG green | 450 mm | R6: solder |
| 433 | XD1: 7 | R7: 1 | leg of R7 |  | tube over the bare leg |
| 434 | R7: 2 | SUP: VBUS | 24 AWG green | 450 mm | R7: solder |
| 435 | D1: + | R8: 1 | leg of R8 |  | tube over the bare leg |
| 436 | R8: 2 | SUP: VSUP | 24 AWG green | 350 mm | R8: solder |
| 437 | XD1: 5 | R5: 1 | leg of R5 |  | tube over the bare leg |
| 438 | R5: 2 | H3: A | 24 AWG green | 550 mm | R5: solder, H3: solder |
| 439 | H3: K | XD4: 11 | 24 AWG grey | 600 mm | H3: solder |
<!-- end -->

- **The resistor sits right at the 48 V terminal, with its own leg in the terminal.** Behind it the thin wire is
  harmless. Without it the wire would burn.
- Cut one leg of the resistor to 12 mm and clamp it. Solder the wire to the other leg. Put one tube over all bare
  metal.
- R8 is soldered to the plus blade of D1. R5 is the one with 10 kΩ, the other three have 100 kΩ. Measure each before
  you use it.
- H3: the long leg is A, the short one K.

### Step 18. Load-cell amplifier and measuring terminals

![Step 18](images/wiring/step-18.svg)

<!-- table: step-18 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 441 | IO: 3V3_ADC | U5: VDD | 24 AWG pink | 200 mm | U5: solder |
| 442 | IO: 0V_ADC | U5: GND | 24 AWG grey | 200 mm | U5: solder |
| 443 | IO: CS | U5: CS | 24 AWG green | 250 mm | U5: solder |
| 444 | IO: MOSI | U5: MOSI | 24 AWG green | 250 mm | U5: solder |
| 445 | IO: MISO | U5: MISO | 24 AWG green | 250 mm | U5: solder |
| 446 | IO: SCK | U5: SCLK | 24 AWG green | 250 mm | U5: solder |
| 447 | IO: DRDY | U5: DRDY | 24 AWG green | 300 mm | U5: solder |
| 451 | IO: T1 | XM: 1 | 24 AWG green | 400 mm |  |
| 452 | IO: T2 | XM: 2 | 24 AWG green | 400 mm |  |
| 453 | IO: T3 | XM: 3 | 24 AWG green | 400 mm |  |
| 454 | IO: T4 | XM: 4 | 24 AWG green | 400 mm |  |
| 455 | U5: E+ | XM: 5 | 24 AWG pink | 250 mm | U5: solder |
| 456 | U5: E- | XM: 6 | 24 AWG grey | 250 mm | U5: solder |
| 457 | U5: A+ | XM: 7 | 24 AWG green | 250 mm | U5: solder |
| 458 | U5: A- | XM: 8 | 24 AWG white | 250 mm | U5: solder |
<!-- end -->

- Keep wires 455 to 458 together and away from red and black wires. They carry a few thousandths of a volt.

## Part C. Cables into the box

<!-- table: cables-leg -->
| Cable | What it is | Made from |
| --- | --- | --- |
| C01 | Supply lead | three 14 AWG silicone wires, tied together |
| C02 | Cable of the 24 V adapter | the adapter's own cable, its plug cut off. Measure which wire is plus, mark plus brown and minus blue |
| C03 | Emergency-stop cable | 4 × 0.75 mm², PVC sheath |
| C04 | Cable of the second stop switch | 4 × 0.75 mm², PVC sheath |
| C05 | USB cables | one inside the box to the Teensy, one from the isolator to the computer |
| C09 | Load-cell cable | comes with the load cell |
| C10 | Thermistor leads | the sensors' own leads, made longer with 24 AWG twisted pair |
| C11 | The CAN socket's own wires | the socket comes with five wires, 0.5 m long. Usual colors: 1 brown, 2 white, 3 blue, 4 black, 5 grey. Not verified: measure |
| C23 | Leg harness | silicone wires of the leg in a braided sleeve, the CAN pair twisted |
| C24 | Leg CAN lead | bought cable with a molded M12 plug, cut to 1.85 m |
<!-- end -->

**First give the box its place.** The lengths of the cables are made for this one:

- beside the leg stand, with its right wall toward the leg and at most 1 m from the top bar of the spine,
- where no part of the leg can touch it in any position,
- the two supplies to its left, at most 1 m away,
- 400 mm free in front of it, because its door opens downward.

Screw it to a wall or to a heavy board. A pull at a cable must not tip it.

For each cable: push it through its gland, remove 200 mm of the outer sheath, and tighten the gland on the sheath, not
on the cores. C01 and C10 are loose wires: shrink 50 mm of tube around all of them where the gland grips, as in step
06. The same helps a cable that is too thin for its gland. Tug at each cable. It must not move.

### Step 19. The two stop buttons

![Step 19](images/wiring/step-19.svg)

<!-- table: step-19 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 302 | XS: 1 | S0: 11 | C03, brown | 3000 mm |  |
| 303 | S0: 12 | XS: 2 | C03, blue | 3000 mm |  |
| 309 | XS: 4 | S0: 21 | C03, black | 3000 mm |  |
| 310 | S0: 22 | XS: 5 | C03, grey | 3000 mm |  |
| 304 | XS: 2 | S1: 11 | C04, brown | 3000 mm |  |
| 305 | S1: 12 | XS: 3 | C04, blue | 3000 mm |  |
| 311 | XS: 5 | S1: 21 | C04, black | 3000 mm |  |
| 312 | S1: 22 | XS: 6 | C04, grey | 3000 mm |  |
<!-- end -->

1. Each button has two contacts, 11-12 and 21-22. Both must open when you press. A type with one closing contact
   (13-14) is the wrong one.
2. If the cores have numbers instead of colors: 1 is brown, 2 blue, 3 black, 4 grey. A cable with a green-yellow core
   does not belong here. That color is for earth only.
3. Each button's box gets an M20 gland, so that a pull at the cable never reaches the contacts.
4. Mount the first button where the person at the computer reaches it without getting up, the second one on the
   opposite side of the stand. Neither of them may be within reach of the leg.

### Step 20. Supplies and earth

**Both supplies are unplugged from the mains, and wire 101 and 102 are not connected to PS1 before part E.**

![Step 20](images/wiring/step-20.svg)

<!-- table: step-20 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 101 | PS1: + | F1: 1 | 14 AWG red | 1500 mm | PS1: to fit the supply |
| 102 | PS1: - | XD0: F | 14 AWG black | 1500 mm | PS1: to fit the supply |
| 103 | PS1: EARTH | PE: a | 14 AWG green-yellow | 1500 mm | PS1: to fit the supply, PE: ring lug M6 |
| 201 | PS2: + | F4: 1 | C02, brown | 1200 mm | PS2: own cable |
| 202 | PS2: - | XD3: F | C02, blue | 1200 mm | PS2: own cable |
| 105 | PE: c | FRAME: stud | 14 AWG green-yellow | 2500 mm | PE: ring lug M6, FRAME: ring lug M6 |
<!-- end -->

1. If the supply has a metal bridge between its minus and its earth terminal, take it off. 0 V meets earth in the box
   already.
2. **Wire 101 gets a second skin inside the box,** as wire 106 has in step 01: a 6 mm heat-shrink tube from the gland up
   to F1. No other wire crosses it or is tied to it.
3. The frame of the leg stand gets the earth wire 105: ring lug, a toothed washer on each side, screw M6, tight.
4. Measure from the PE stud to the frame: less than 0.5 Ω.

### Step 21. Load cell and thermistors

![Step 21](images/wiring/step-21.svg)

<!-- table: step-21 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 471 | XM: 5 | BT1: E+ | C09, red | 2000 mm | BT1: own cable |
| 472 | XM: 6 | BT1: E- | C09, black | 2000 mm | BT1: own cable |
| 473 | XM: 7 | BT1: S+ | C09, green | 2000 mm | BT1: own cable |
| 474 | XM: 8 | BT1: S- | C09, white | 2000 mm | BT1: own cable |
| 475 | XD4: 9 | BT1: SH | C09, grey | 2000 mm | BT1: own cable |
| 461 | XM: 1 | RT1: 1 | 24 AWG green | 2000 mm | RT1: splice |
| 462 | XD4: 5 | RT1: 2 | 24 AWG grey | 2000 mm | RT1: splice |
| 463 | XM: 2 | RT2: 1 | 24 AWG green | 2000 mm | RT2: splice |
| 464 | XD4: 6 | RT2: 2 | 24 AWG grey | 2000 mm | RT2: splice |
| 465 | XM: 3 | RT3: 1 | 24 AWG green | 2000 mm | RT3: splice |
| 466 | XD4: 7 | RT3: 2 | 24 AWG grey | 2000 mm | RT3: splice |
| 467 | XM: 4 | RT4: 1 | 24 AWG green | 2000 mm | RT4: splice |
| 468 | XD4: 8 | RT4: 2 | 24 AWG grey | 2000 mm | RT4: splice |
<!-- end -->

1. **Load cell:** take the colors from its own sheet. In the table stand the usual ones. Without a load cell the
   terminals XM: 5 to 8 stay empty and everything else works.
2. **Thermistors:** 1 on the plate of the roll drive, 2 on that of the pitch drive, 3 on that of the flexion drive,
   each under the head of a screw that is there already. Do not put the ring between drive and plate. Number 4 hangs
   free in the air, 200 mm beside the leg.
3. Measure each thermistor before you connect it: 8 to 13 kΩ between 20 and 30 °C.

## Part D. Tests before power

Nothing has power, and the Teensy is still out. This is the part that finds wiring mistakes for free.

**First with eyes and fingers.** Each of these wires has a double, so that one loose screw does no harm. That is also
why no measurement notices when one of them is missing. See that each is there, and tug at both of its ends:

<!-- table: doubles -->
| Wire | From | To | Type |
| --- | --- | --- | --- |
| 114 | U2: IN- | XD0: 2 | 14 AWG black |
| 116 | U2: OUT- | XD0: 3 | 14 AWG black |
| 204 | XD3: 1 | XD0: 9 | 14 AWG black |
| 406 | XD4: 1 | XD0: 10 | 14 AWG black |
| 407 | XD4: 2 | IO: 0V | 20 AWG grey |
| 408 | XD4: 3 | SUP: 0V | 18 AWG grey |
| 426 | XD3: 7 | SUP: 0V2 | 18 AWG blue |
| 427 | XD4: 12 | IO: 0V2 | 20 AWG grey |
<!-- end -->

**Then with the meter.** Do every row, in this order, and write down what you read.

1. Mains plugs of both supplies out. Nothing on OUT-A, OUT-B and the CAN socket. USB cable not in the computer.
2. Fuses and relays in their sockets. Both stop buttons released.
3. **Pull the terminal blocks off the stop relay KS,** with the wires in them. Measure on the bare metal of the
   blocks: on their screws, or inside the openings that face the relay. Otherwise you measure the electronics of the
   relay too, and many rows look wrong.
4. Hold the two probes together. The meter shows its own error, 0.1 to 0.3 Ω. Take it off every small value.
5. **Do not use an insulation tester.** Its 250 V destroys the electronics. "OL" on the multimeter is what we look
   for: no connection.

<!-- table: cold-box -->
| Test | Do first | One probe on | Other probe on, one after the other | Right | If not, look at |
| --- | --- | --- | --- | --- | --- |
| C1 | PS1: EARTH is still the loose end of wire 103 | PE: a | DOOR: stud, FRAME: stud, PS1: EARTH | below 0.5 Ω | wires 103, 105, 137, toothed washers |
| C2 |  | PE stud | bare spots of the mounting plate, of each wall and of TR-E-103 | below 0.5 Ω | toothed washers, paint under them |
| C3 |  | XD0: F | PE: a, XD3: F, XD4: F, U2: IN-, U2: OUT-, C1: -, D1: -, X1: -, X2: - | below 0.5 Ω | steps 02, 03, 05, 06 |
| C4 |  | XD0: F | IO: 0V, SUP: 0V, U1: GND, U5: GND, X3: 1 | below 0.5 Ω | steps 07, 08, 15, 16, 18 |
| C5 | Take wire 104 off the PE stud. Put it back after the test | XD0: F | PE: a | OL or above 100 kΩ | a 0 V wire touches metal, or an insulating washer is missing |
| C6 |  | F1: 1 | K1: 1 | below 0.5 Ω | step 01, fuse F1 |
| C7 | Red probe on K2 | K2: 1 | XD0: F | OL or above 50 kΩ | D1 the wrong way round |
| C8 | Set the meter to diode test | XD0: F, red probe | K2: 1, black probe | 0.8 to 1.3 V | D1, wires 129, 130 |
| C9 |  | K1: 1 | K1: 6 | OL or above 1 MΩ | K1 is stuck, or wires 106 to 109 |
| C10 |  | K2: 1 | K2: 6 | OL or above 50 kΩ | K2 is stuck, or wires 109 to 112, 119 to 122 |
| C11 | Push K1 in with a screwdriver, at the small slide in its front | F1: 1 | U2: IN+, XD1: F | OL or above 50 kΩ | a wire goes around K2: steps 01, 03, 04 |
| C12 | Let K1 go. Push K2 in | F1: 1 | U2: IN+, XD1: F | OL or above 50 kΩ | a wire goes around K1: steps 01, 03, 04 |
| C13 | K2 still pushed in. Red probe on XD1. Wait until the number stands still | XD1: F | U2: IN+ | 1.3 to 2.3 kΩ | a wire goes around the clamp, which then never burns anything: steps 01, 03 |
| C14 | Red probe on U2. Wait until the number stands still | U2: IN+ | XD0: F | 450 Ω to 1.1 kΩ | R3, steps 01, 05 |
| C15 | Red probe on XD1. The number must climb for half a minute, while C1 fills | XD1: F | XD0: F | 900 Ω to 1.1 kΩ | C1 or the clamp the wrong way round, R4. No climbing: wires 127, 128 |
| C16 |  | XD1: F | U2: OUT+, X1: +, X2: + | below 0.5 Ω | wire 115, step 06, fuses F2, F3 |
| C17 | Take F1 to F4 out | XD1: F | X1: +, X2: + | OL or above 1 MΩ | a wire goes around F2 or F3 |
| C18 | F1 to F4 still out | F1: 1 | K1: 1 | OL or above 1 MΩ | a wire goes around F1 |
| C19 | F1 to F4 still out. Put them back after this test | F4: 1 | XD2: F | OL or above 900 Ω | a wire goes around F4 |
| C20 |  | U2: BR1 | U2: BR2 | 1.8 to 2.4 Ω | R2, step 03 |
| C21 |  | K5: 24 | K2: 6 | 20.5 to 24 Ω | R1, step 04 |
| C22 |  | K1: A1 | K1: A2 | 85 to 130 Ω | wires 215, 216 |
| C23 |  | K2: A1 | K2: A2 | 85 to 130 Ω | wires 220, 222, 229 |
| C24 |  | K5: A1 | K5: A2 | 500 to 700 Ω | K5 sits in its socket, wires 220, 221 |
| C25 |  | SUP: K3+ | K3: A2 | 120 to 160 Ω | K3 (12 V type) in its socket, TH1, wires 210, 211 |
| C26 |  | XS: 1 | XS: 3 | below 1 Ω | step 19. Both stop switches must be closed |
| C27 |  | XS: 4 | XS: 6 | below 1 Ω | step 19 |
| C28 | Press the emergency stop | XS: 1 | XS: 3 | OL or above 1 MΩ | S0: contact 11-12, wires 302, 303 |
| C29 | Press the emergency stop | XS: 4 | XS: 6 | OL or above 1 MΩ | S0: contact 21-22, wires 309, 310 |
| C30 | Release it. Open the second stop switch S1 | XS: 1 | XS: 3 | OL or above 1 MΩ | S1: contact 11-12, wires 304, 305 |
| C31 | S1 still open | XS: 4 | XS: 6 | OL or above 1 MΩ | S1: contact 21-22, wires 311, 312 |
| C32 | Close S1 again | XS: 1 | XS: 4, XD2: F, XD0: F | OL or above 1 MΩ | the two channels touch each other or something else |
| C33 |  | XS: 4 | XD2: F, XD0: F | OL or above 1 MΩ | as C32 |
| C34 |  | KS: S11 | KS: S12 | OL or above 1 MΩ | K3 11-14 is stuck, or a wire is on 12 |
| C35 |  | KS: S21 | KS: S22 | OL or above 1 MΩ | K3 21-24 is stuck, or a wire is on 22 |
| C36 |  | KS: S12 | KS: S34 | OL or above 1 MΩ | START is stuck |
| C37 | Hold START | KS: S12 | KS: S34 | below 1 Ω | step 12: wires on 21-22 of K1 and K2, 41-42 of K5 |
| C38 | Hold START and push K1 in | KS: S12 | KS: S34 | OL or above 1 MΩ | wires 316, 317 are not on 21 and 22 of K1 |
| C39 | Hold START and push K2 in | KS: S12 | KS: S34 | OL or above 1 MΩ | wires 317, 318 are not on 21 and 22 of K2 |
| C40 | Pull K5 out of its socket and hold START. Put K5 back | KS: S12 | KS: S34 | OL or above 1 MΩ | wires 318 and 319 are not on 41 and 42 of K5 |
| C41 |  | XD2: F | K3: 34, K3: 44 | OL or above 1 MΩ | K3 is stuck, or wires 213, 214, 217, 218 |
| C42 |  | K3: 34 | K1: A1 | OL or above 1 MΩ | a wire goes around KS 37-38: wires 214, 215 |
| C43 |  | K3: 44 | KS: 23, K5: 31 | OL or above 1 MΩ | a wire goes around KS 47-48: wires 218, 219, 227 |
| C44 |  | KS: 48 | K2: A1 | OL or above 1 MΩ | K5 is stuck, or the wires 219 and 228 are swapped |
| C45 |  | KS: 48 | KS: 23, K5: 31 | below 0.5 Ω | step 10, wires 219, 227 |
| C46 |  | KS: 24 | K5: 34, K2: A1, K5: A1 | below 0.5 Ω | step 10, wires 220, 228, 229 |
| C47 |  | KS: 14 | IO: STOP | below 0.5 Ω | wires 321 and 324 are swapped |
| C48 |  | K2: 14 | IO: FB | below 0.5 Ω | wires 321 and 324 are swapped |
| C49 |  | X3: 4 | X3: 5 | 118 to 140 Ω | S101: the switch beside 0, wires 418, 419 |
| C50 |  | XD0: F | X3: 4, X3: 5 | OL or above 5 kΩ | a CAN wire is on G |
| C51 | Red probe on XD2 or XV. Wait until the number stands still | XD0: F | XD2: F, XV: 1 | OL or above 100 Ω | a short: take half of the wires off XD2 or XV and measure again |
| C52 |  | XD2: F | K2: 1, XD1: F, XV: 1 | OL or above 900 Ω | 24 V, 48 V and 5 V touch |
| C53 |  | XV: 1 | K2: 1, XD1: F, Teensy socket: 3V3a | OL or above 900 Ω | 5 V, 48 V and 3.3 V touch |
| C54 | Red probe on the second point. Choose the range by hand: 20 to 60 kΩ | XD0: F | IO: VBUS, SUP: VBUS, SUP: VSUP | 4.2 to 5 kΩ | R5 is where R6, R7 or R8 belongs: do not switch 48 V on |
| C55 |  | F1: 1 | XD2: F, XV: 1, XD0: F, PE: a, K2: 1 | OL or above 1 MΩ | wire 101 or 106 touches something. Do not go on: nothing in the box ends this short |
<!-- end -->

**If a value is wrong,** do not go on. The last column says where to look. When you have found it, start again with
row C1.

**When every row is right,** push the terminal blocks back onto KS, each to its own mark. Look twice. A block in the
wrong place brings 24 V to a contact that does not stand it.

## Part E. First power without drives

Look, listen and smell. If anything gets hot, smells or crackles: pull both mains plugs, then think.

**One hand.** Clip the black probe to its place, and use the red one with one hand.

### E1. 24 V alone

1. PS1 stays unplugged. Teensy out. USB cable not in the computer.
2. Plug in the 24 V adapter. The stop relay's power lamp lights, its lamps In1 and In2 stay dark, and the fan stands
   still or turns slowly, depending on its make. If the relay shows a fault, its switch "mode" still stands where the
   maker left it: pull the adapter and set it as in A6.
3. Measure:

<!-- table: live-A -->
| Test | One probe on | Other probe on, one after the other | Right | If not, look at |
| --- | --- | --- | --- | --- |
| V1 | XD2: F | XD3: F | 23.3 to 24.7 V | adapter, F4, step 20 |
| V2 | KS: A1 | KS: A2 | 23.3 to 24.7 V | wires 205, 206 |
| V3 | XV: 1 | XD4: F | 4.9 to 5.2 V | U4: turn its screw, or it is overloaded |
| V4 | IO: 5V | IO: 0V | 4.8 to 5.2 V | wires 402, 407 |
| V5 | Teensy socket: GND1 | Teensy socket: 2, 3, 14, 15, 24, 25, 26, 27, 3V3a | below 0.3 V | Do not put the Teensy in. A wire brings 5 or 24 V to its socket |
| V6 | SUP: 5V | SUP: 0V | 4.8 to 5.2 V | wires 403, 408 |
| V7 | SUP: 24V | SUP: 0V | 23 to 24.7 V | wire 209 |
| V8 | test point TP201 (VREF) | test point TP210 (0V) | 2.47 to 2.52 V | the supervisor board. Do not go on |
| V9 | test point TP202 (REF40) | test point TP210 (0V) | 0.85 to 0.96 V | the supervisor board. Do not go on |
| V10 | K3: A1 | K3: A2 | below 0.5 V | the supervisor board. K3 must be off without a Teensy |
| V11 | FAN1: + | FAN1: - | 4.8 to 5.2 V | wires 404, 409 |
<!-- end -->

4. Pull wire 412 out of terminal FAN of the controller board. The fan runs at full speed. Put the wire back.
5. Try the lamps: put one end of a short wire into a free terminal of XD3 (0 V) and touch terminal LAMP_R of the
   controller board with the other end. The red lamp lights. With LAMP_G it is the green one. If they are swapped,
   change wires 225 and 226.

**V5 decides whether the Teensy lives.** Do not put it in before every value in this row is right.

### E2. The Teensy

1. Pull the adapter. Wait 10 seconds.
2. Put the Teensy into its sockets. **Its USB socket points to the edge of the board that is marked USB.** It also fits
   the other way round, and that can kill it. A cable tie through the two slots beside the sockets holds it.
3. Plug the adapter in. Measure from `3V3_CUR` to `0V_CUR` on the board: 3.2 to 3.4 V. If not, pull the adapter at
   once and go through V5 again.
4. The green lamp blinks. If it stays dark, the Teensy has no program yet: [chapter 7](07-flash-the-teensy.md) says
   how to flash it inside the box.
5. Connect the computer through the USB isolator and ask the board what it sees: `python3 firmware/check_board.py`.
   Nothing moves. The first line must say `Teensy at`, not `VIRTUAL board at`. No other program may use the board at
   that moment.

| Line | Right | If not, look at |
| --- | --- | --- |
| Stop requested | yes | wires 320, 321 |
| Contactor | open, permit no | wires 322 to 324 |
| Bus voltage | below 1 V | wires 431, 432 |
| Bus current | between −2 and 2 A. The zero of the sensor is not exact | wires 421 to 423 |
| Load cell | a number, or "none" if you have connected no load cell | wires 441 to 447, 455 to 458 |
| Thermistors | four times the temperature of the room, within 3 °C. "none" is an open wire | wires 451 to 454, step 21 |

6. **Press START. Nothing may happen,** because no profile is chosen yet.
7. Choose the profile `leg`, in the Python environment of [chapter 6](06-set-up-the-computer.md):

   ```bash
   python -m trike_bench watch --profile leg
   ```

   You hear one click: K3. The green lamp stays on, In1 and In2 light, and the fan turns slowly. The program shows once
   a second what the board sees. **Let it run from here to the end of part E.** The board gives its permit only as long
   as this program runs: when it ends, or the computer goes to sleep, K3 lets go and the power goes off. "Choose the
   profile again" means below: end the program with Ctrl+C, unless it has ended by itself, and start it again.

**If K3 does not click,** measure V25 below and look at heartbeat, permit and TH1.

### E3. 48 V

1. Set the bench supply with its output off and nothing connected: 48.0 V, current limit **1 A**, over-voltage
   protection 52 V. Switch it off and pull its mains plug.
2. Connect wires 101, 102 and 103 to it. **Look twice:** red on plus, black on minus.
3. Plug it in and switch its output on. No click, BUS LIVE stays dark. Measure:

<!-- table: live-B -->
| Test | One probe on | Other probe on, one after the other | Right | If not, look at |
| --- | --- | --- | --- | --- |
| V21 | K1: 1 | XD0: F | 47.5 to 48.5 V | F1, step 01. About −48 V: 101 and 102 are swapped. Switch off, then swap them. K1 has kept it away from the rest |
| V22 | K1: 6 | XD0: F | below 1 V | K1 is stuck. Switch off |
| V23 | XD1: F | XD0: F | below 1 V | K1 and K2 are bridged. Switch off |
| V24 | SUP: VSUP | SUP: 0V | below 0.1 V | wire 129 is on K1: 1 instead of K2: 1, or K1 is stuck. Switch off |
| V25 | K3: A1 | K3: A2 | 10.5 to 13.2 V | K3 must be the 12 V type. No voltage: heartbeat, permit, TH1 |
<!-- end -->

4. Hold START down for two seconds. **Nothing may click yet.** If it does, the switch "mode" of the stop relay is set
   to the wrong kind of start: a stuck button could then start the leg. Let go of START: **two clicks,** less than a
   second apart. BUS LIVE lights, and the supply shows about 0.1 A (0.05 to 0.3 A).
5. Measure:

<!-- table: live-C -->
| Test | One probe on | Other probe on, one after the other | Right | If not, look at |
| --- | --- | --- | --- | --- |
| V31 | XD1: F | XD0: F | 47.3 to 48.5 V | step 01, the clamp's green lamp |
| V32 | X1: + | X1: - | 47.3 to 48.5 V | F2, step 06 |
| V33 | X2: + | X2: - | 47.3 to 48.5 V | F3, step 06 |
| V34 | test point TP109 (P14) | test point TP116 (0V) | 2.27 to 2.39 V | R6 and R105. Above 3 V: switch off at once |
| V35 | SUP: VBUS | SUP: 0V | 2.19 to 2.29 V | R7, wires 433, 434 |
| V36 | K1: A1 | K1: A2 | 23 to 24.7 V | wires 213 to 216 |
| V37 | K2: A1 | K2: A2 | 21.5 to 24 V | wires 217 to 222, 227 to 229 |
| V38 | IO: STOP | XD4: F | 23 to 24.7 V | wires 320, 321 |
| V39 | IO: FB | XD4: F | 23 to 24.7 V | wires 322 to 324 |
| V40 | SUP: VSUP | SUP: 0V | 2.19 to 2.29 V | R8, wires 129, 435, 436 |
<!-- end -->

6. Read the line of the program that is still running: `stop line closed`, `contactor CLOSED`, `bus` 47 to 49 V. If the
   stop line reads open, look at V38. If the contactor reads open, look at V39. If these two wires are swapped, nothing
   shows it here, because both carry 24 V now. Tests C47 and C48 of part D tell them apart.

**If you hear only one click,** the bus does not fill, or the board does not see the supply. Press the stop button at
once: R1 gets hot otherwise. Look for a short on the bus, and at R8 and the wires 119 to 122, 129, 221, 435 and 436.

**If the lamp 24V on the circuit board goes dark while the 48 V supply runs into its limit,** pull both mains plugs at
once. 48 V have touched the 24 V side somewhere. The board has then joined 24 V with 0 V, so that every relay lets go,
and the part that does this, Q201, gets hot within seconds. Find the place before you switch anything on again.

### E4. Every stop

In this chapter the power goes off about 1.5 s after a stop, because the relay waits for the leg to sit down. When
drives are working, the Teensy ends this wait as soon as the leg sits.

The program from E2 goes on running. Its line has to follow: the stop line opens with the button, the contactor a moment
later. If the line ends with `STOPPED`, the board has found a fault and says which one. Then end the program, find the
reason, and start it again.

| | Do | Right |
| --- | --- | --- |
| 1 | Press the first stop button | In1 and In2 go dark at once. The contactors open about 1.5 s later, 1.8 s at the latest. BUS LIVE is almost dark 2 s after that |
| 2 | Release it. Wait 5 s | nothing starts |
| 3 | Press START | two clicks |
| 4 | Do 1 to 3 **ten times** | the same each time |
| 5 | Do 1 to 3 ten times with the second stop button alone | the same each time |
| 6 | Hold one button down and press START. Then the other button | nothing starts |
| 7 | With a clock: press a stop and measure XD1 to XD0 | below 10 V within 2 s after the click |
| 8 | Power on. Pull the 24 V adapter | both contactors open at once. When 24 V comes back, nothing starts. The Teensy has started anew: choose the profile again |
| 9 | Power on. Switch the output of the bench supply off, wait until BUS LIVE is dark, and switch it on | the bus comes back by itself. That is right here, because no drive has a command. After a power cut with working drives it stays off until somebody clears the fault and presses START |
| 10 | Power on. Press the small button on the Teensy, which stops its program | K3 and both contactors open within 0.3 s. Pull the adapter and plug it in again, then choose the profile again |
| 11 | Power on. Take a short insulated wire with two bare ends and touch XS: 3 and XS: 6 with them for a moment. The ends of the two channels meet there | both contactors open within 1.8 s. The relay remembers the short: take the wire away, pull the adapter for a minute, choose the profile, then START works again |

**If only one of the lamps In1 and In2 goes out in row 1,** one contact of this button does not open or its two wires
touch. Do not go on: the second channel is there for the day when the first one fails.

**If the contactors open at once in row 1,** the stop relay is set to 0 s, or K5 does not hold itself. Look at wires
219 and 229 and at contact 31-34 of K5.

**If the power stays on in row 11,** the switch "mode" of the stop relay is set to "without detection of shorts". A
squeezed cable of a stop button could then go unnoticed.

**If the power stays on in any other row,** pull both mains plugs and go through steps 09 to 13.

### E5. Three more tests

**Heartbeat stuck.** The watchdog must want a beat, not just a voltage.

1. Everything off, both mains plugs out. Take wire 410 out of terminal HB of the supervisor board and tape its end.
   Put a short piece of wire from HB to terminal 5V of the same board.
2. Switch 24 V on, choose the profile. **K3 must stay silent, In1 and In2 dark.**
3. Everything off. Take the short wire out, put wire 410 back, tug at it.

**Hot plate.** The thermal switch TH1 opens the line of K3 before a resistor sets something on fire. This test needs
no 48 V.

1. PS1 off and its mains plug out, BUS LIVE dark. 24 V on, choose the profile: In1 and In2 light.
2. Press the thermometer onto the plate TR-E-103, close to TH1. Blow hot air on the plate beside it, on a low setting,
   not on TH1 itself and not on wires. This takes a few minutes.
3. Between 80 and 90 °C K3 clicks, and In1 and In2 go dark. **If they still light at 95 °C, stop.** Wires 210 and 211
   touch, or TH1 does not lie flat on the plate.
4. Let it cool. K3 clicks again, and both lamps light.

**Over-voltage.** No drive is connected, and nothing else on the bus minds 54 V.

1. Plug PS1 in again. Set its over-voltage protection to 56 V, 48 V, limit 1 A. Output on, press START.
2. Turn the voltage up slowly, about 0.2 V per second, and watch the meter between XD1 and XD0. Between 52.9 and 53.9
   V the contactors must open. **If they open later or not at all, turn back and switch off.** The supervisor board is
   broken. The Teensy opens them too, at its own limit of 54 V: then the program's line ends with `STOPPED`.
3. Set 48.0 V and **52 V** protection again. Write on the supply: "48 V, limit 15 A, protection 52 V".

### E6. Close the box

Tie the wires in bundles. Vacuum. Close the door and lock it. The box runs with a closed door only, except for tests.

## Part F. The harness of the leg

**One plug of each drive stays empty.** Each drive has two equal plugs on opposite sides. They are probably joined
inside, so the empty one can carry 48 V. It gets a cover, always.

### F1. Compare the plug

Do this with one plug (`XT30-2P2-F`) and one drive before you solder the others. The type is read from the maker's 3D
models. The rig's plugs have told you already whether it is right. If not,
[`can.md`](../../electrical/can.md#the-plug-on-the-drives) says what to measure.

![Which contact is which](images/wiring/plugs.svg)

**The X6 is turned half a turn against the X4.** Go by the shape: the flat end is VCC, the end with the cut corners is
GND.

### F2. Make the harness (step 23)

![Step 23](images/wiring/step-23.svg)

<!-- table: step-23 -->
| Wire | From | To | Type | Cut to | Ends, if not a plain ferrule |
| --- | --- | --- | --- | --- | --- |
| 611 | P23: + | JP: 1 | 14 AWG red | 1500 mm | P23: solder, JP: bare, 11 mm |
| 612 | P23: - | JN: 1 | 14 AWG black | 1500 mm | P23: solder, JN: bare, 11 mm |
| 613 | JP: 2 | P17: VCC | 16 AWG red | 300 mm | JP: bare, 11 mm, P17: solder |
| 614 | JN: 2 | P17: GND | 16 AWG black | 300 mm | JN: bare, 11 mm, P17: solder |
| 615 | JP: 3 | P18: VCC | 16 AWG red | 300 mm | JP: bare, 11 mm, P18: solder |
| 616 | JN: 3 | P18: GND | 16 AWG black | 300 mm | JN: bare, 11 mm, P18: solder |
| 617 | JP: 4 | P19: VCC | 16 AWG red | 550 mm | JP: bare, 11 mm, P19: solder |
| 618 | JN: 4 | P19: GND | 16 AWG black | 550 mm | JN: bare, 11 mm, P19: solder |
| 619 | P24: 4 | P17: CANH | C24, white | 1850 mm | P24: molded, P17: solder |
| 620 | P24: 5 | P17: CANL | C24, blue | 1850 mm | P24: molded, P17: solder |
| 621 | P17: CANH | P18: CANH | 24 AWG white | 350 mm | P17: solder, P18: solder |
| 622 | P17: CANL | P18: CANL | 24 AWG blue | 350 mm | P17: solder, P18: solder |
| 623 | P18: CANH | P19: CANH | 24 AWG white | 400 mm | P18: solder, P19: solder |
| 624 | P18: CANL | P19: CANL | 24 AWG blue | 400 mm | P18: solder, P19: solder |
| 625 | P19: CANH | R10: 1 | leg of R10 |  |  |
| 626 | P19: CANL | R10: 2 | leg of R10 |  |  |
<!-- end -->

1. Cut all wires and number both ends. Twist each pair of white and blue wires, about one turn per 20 mm.
2. **M12 lead C24:** cut it to 1.85 m, the plug stays on. Remove 60 mm of the sheath. Measure from pins 4 and 5 of the
   plug to the cores and mark them. Cut off the shield, the red and the black core and put a tube over the ends.
3. **Plugs P17, P18, P19:** two white wires go into the CANH contact and two blue ones into CANL. Twist their ends
   together, tin them, cut them to 3 mm, and solder. Slide a tube over each contact before you solder, and shrink it
   afterwards. **No strand may stick out:** 48 V lies 2 mm away.
4. **P19 gets the end resistor R10** between CANH and CANL, with a tube around it.
5. **Joints JP and JN:** one lever connector for the three red wires and the thick one, one for the black ones. Bare
   11 mm, no ferrule.
6. **Sleeve:** wires 617, 618, 623 and 624 go together to the flexion drive, wires 615, 616, 621 and 622 to the pitch
   drive. Pull a braided sleeve over each bundle and shrink a tube over its ends.
7. **Strain relief:** 15 mm behind each plug a cable tie holds all wires of the bundle, so that the solder never feels
   a pull.

### F3. Measure it, away from the leg

<!-- table: cold-leg -->
| Test | Do first | One probe on | Other probe on, one after the other | Right | If not, look at |
| --- | --- | --- | --- | --- | --- |
| H1 |  | P23: + | P17: VCC, P18: VCC, P19: VCC | below 0.5 Ω | joint JP, solder in the plugs |
| H2 |  | P23: - | P17: GND, P18: GND, P19: GND | below 0.5 Ω | joint JN, solder in the plugs |
| H3 |  | P23: + | P23: - | OL or above 1 MΩ | a strand bridges the contacts of a plug |
| H4 |  | P24: 4 | P17: CANH, P18: CANH, P19: CANH | below 0.8 Ω | splices of the white wires |
| H5 |  | P24: 5 | P17: CANL, P18: CANL, P19: CANL | below 0.8 Ω | splices of the blue wires |
| H6 |  | P24: 4 | P24: 5 | 115 to 125 Ω | R10 in the plug P19 |
| H7 |  | P24: 4 | P23: +, P23: - | OL or above 1 MΩ | CAN touches power in a plug |
| H8 |  | P24: 5 | P23: +, P23: - | OL or above 1 MΩ | CAN touches power in a plug |
| H9 |  | P24: 1 | P23: +, P23: -, P24: 4, P24: 5 | OL or above 1 MΩ | the shield touches a core: cut it back and shrink a tube over it |
| H10 | Plug P24 into the box. No drive on the harness | X3: 4 | X3: 5 | 57 to 66 Ω | one end resistor is missing or there are three |
<!-- end -->

### F4. Lay it on the leg

The clips, the slack at each joint and the order are in the last assembly step of [chapter 11](11-build-the-leg.md).
**Do not push a plug into a drive yet,** even if that step says so. Let each plug hang beside its drive. It goes in
during part G, one drive at a time, after you have measured it. In addition:

1. JP and JN sit behind the top bar of the spine, tied to it. All spare length lies there, in one flat loop.
2. Where the bundle moves, no wire is bent tighter than a radius of 25 mm (estimated, eight times the thickness of one
   wire). The CAN lead C24 does not move. Its radius is at least 60 mm.
3. Swing each joint by hand from stop to stop. **Right when** nothing gets tight, rubs on an edge or hangs into a gap
   that closes.
4. Cover the free plug of each drive.
5. Look at all moving places again after the first hour of running, then every ten hours. A stiff spot or a broken
   strand means a new harness. Push each drive plug with a finger at the same time: only friction holds it, and it
   must sit against its stop.

## Part G. First power with drives

**Take the pins out that lock the joints. The leg hangs or stands on its stand and rests on its stops. Nobody is
closer than 1 m.**

1. Supply off. Plug P23 into **OUT-A** and P24 into the CAN socket. OUT-B stays closed. No drive is plugged in yet.
2. Supply on, limit 1 A. START. Measure at each of the plugs P17, P18 and P19: red probe on VCC, black on GND: **+47
   to +48.5 V.** If the meter shows minus, stop: that plug is wired the wrong way round and would destroy the drive.
3. Press a stop button, supply off. Wait until BUS LIVE is dark, and measure less than 5 V.
4. Measure at each drive, before its plug goes in: from the metal housing to VCC of its free plug more than 100 kΩ.
   From VCC to GND no short circuit.
5. Plug in the roll drive alone. Supply on, START. Search for drives as in [chapter 8](08-set-up-the-drives.md): the
   computer must find this one and no other. The drive makes no sound and does not move.
6. Repeat 3 to 5 with the pitch drive added, then with the flexion drive. The current of the supply grows a little
   each time. Write it down. The bus current on the computer must grow too. If it falls, wires 112 and 113 are swapped
   at the current sensor U1.
7. Set the current limit to **15 A**. Check once more: 48.0 V, protection 52 V.
8. Press each stop button once. The contactors open within 1.8 s.

**If a drive is not found:** wrong number, or CANH and CANL swapped in its plug. With power off the line must have 57
to 66 Ω between contacts 4 and 5.

The stop with a leg that sits down first comes in [chapter 13](13-zero-and-test-the-leg.md), when the drives know
their zero position. Then the power goes off 1.1 to 1.3 s after the button.

## Check before you go on

| Check | Pass |
| --- | --- |
| Rows C1 to C55, V1 to V40 and H1 to H10 | every value written down and inside its limits |
| Each stop button, ten times | In1 and In2 dark at once, contactors open within 1.8 s, no restart by itself |
| START without a profile | nothing happens |
| Heartbeat held at 5 V | K3 stays off |
| Program of the Teensy stopped | contactors open within 0.3 s |
| Hot plate | In1 and In2 go dark between 80 and 90 °C |
| Over-voltage | contactors open between 52.9 and 53.9 V |
| Supply | 48.0 V, limit 15 A, protection 52 V |
| CAN line, power off, drives plugged in | 57 to 66 Ω |
| Free plug of every drive | covered |
| Wires 410 and 104 | back in their places, tight |
| Box | closed and locked, no tool inside |

Which tests to repeat before each session, each month and each half-year is in
[`stop_circuit.md`](../../electrical/stop_circuit.md#tests-to-repeat). Hang a copy beside the box.
