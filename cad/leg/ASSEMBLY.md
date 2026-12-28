# How the leg goes together

The order of assembly of the left hind leg, with the parts of each step. `python -m cad.leg.build` writes this page from
[steps.py](steps.py): change it there. **Nobody has built a leg yet.**

Buy and measure first: [README.md](README.md#before-you-order-measure-the-drives) says how. A right leg goes together as
in a mirror, with the parts that have an R behind their number.

What is new in a picture is blue. Pictures and torques come from the model. No torque has been tried.

**Tools:** hex keys 1.5, 2, 2.5, 3 and 5 mm, the 2.5 mm one also with a blade of 120 mm or more; torque screwdriver 0.8
to 3 N·m; torque wrench 8 to 10 N·m; vise with smooth jaws, or an arbor press; light hammer, flat piece of steel to
press dowels against; caliper, feeler gauge, straight edge, sharp knife; flat pliers and side cutters; eye protection;
punch 2.5 mm to push pins out again.

**For every step:**

- Put one small drop of medium (blue) threadlocker on every screw, unless the list says no. Keep it away from bushings
  and from plastic.
- Tighten screws that lie in a circle crosswise and in two rounds: first to half the torque, then to the full torque.
  Then go round once more with the full torque: short screws lose part of their pull while the faces settle.
- Where two metal faces are screwed together, keep them clean and dry: no grease. Their friction carries most of the
  load.
- A dowel sits tight in one part only. Press it in with a vise, or tap it in lightly, while that part lies alone on the
  bench. **Never hammer on anything that is bolted to a drive.** The blows go through its bearings and gears.
- In the other parts the dowels slide in by hand. Put a small drop of the same threadlocker into each of these holes
  first, unless the step says that they stay dry. It takes the last bit of play and keeps the dowel from walking out.
- If one of three dowels does not go into the hub of a drive by hand, do not force it and do not drill. Turn the hub by
  a third of a turn and try again: its holes repeat. If nothing helps, the third dowel may stay out at the two hub discs
  TR-L-206: by calculation two carry the load there, together with the friction of the screws. The crank TR-L-401 needs
  all three.
- Press a lined bushing in with a vise and smooth jaws, straight and in one go, with a flat piece of metal on it. Its
  lining runs dry: no grease, no oil, no glue inside. Try its pin at once: it should go in by hand, turn easily and not
  rattle. If it sticks or rattles, press the bushing out again with a bolt that just fits through the bore. Take the
  spare one of that size: they differ by a few hundredths of a millimeter.

## Step 1: Lower link with its knee pin and the rod

![Lower link with its knee pin and the rod](../../docs/guide/images/leg/step-01.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 1 | `TR-L-501` | Lower link, box |  |  |
| 1 | `SHAFT-HARD-8H6x40` | Hardened and ground steel shaft 8 mm h6, cut to 40 ±0.2 mm, both ends chamfered |  |  |
| 1 | `SHAFT-HARD-6H6x16` | Hardened and ground steel shaft 6 mm h6, cut to 16 ±0.2 mm, both ends chamfered |  |  |
| 1 | `TR-L-403` | Rod |  |  |
| 2 | `BUSH-PTFE-6x8x10` | PTFE composite plain bushing 6 × 8 × 10 mm, steel or bronze back, static limit 250 N/mm² (ISO 3547: SKF PCM 060810 E or the same size of another maker) |  |  |
| 1 | `TR-L-502` | Lower link, cover |  |  |
| 9 | `ISO10642-M3x8-10.9` | Flat-head screw M3 × 8, class 10.9, heads on TR-L-502 | 1 N·m | yes |
| 1 | `RETAINER-STRONG` | Retaining compound for shafts, strong kind, smallest bottle |  |  |
| 1 | `THREADLOCK-MEDIUM` | Threadlocker, medium strength (undone with hand tools), smallest bottle |  |  |
| 1 | `BUSH-PTFE-6x8x10` | The spare one: PTFE composite plain bushing 6 × 8 × 10 mm, steel or bronze back, static limit 250 N/mm² (ISO 3547: SKF PCM 060810 E or the same size of another maker) |  |  |

1. Clean the knee pin, a piece of hardened shaft 8 × 40 mm, and its bore in the lower link TR-L-501 with alcohol. Put
   strong retaining compound on the middle of the pin and push it in until 11.2 mm stand out on the closed side of the
   link: measure it. Let it set for the time on the bottle.
1. Press a lined bushing 6 × 8 × 10 mm into each eye of the rod TR-L-403. It is shorter than the eye: both of its ends
   lie 0.8 mm deep. The piece of hardened shaft 8 × 20 mm, which later sits in the crank, just fits into the eye. Push
   the last bit with it and measure.
1. Push the 6 × 16 mm pin into the end of the link's arm until it meets the bottom, with a drop of threadlocker. Lay one
   eye of the rod on it.
1. Lay the cover TR-L-502 on top: it goes over the knee pin first. Its blind hole is a little larger than the rod's pin
   and gets a drop of threadlocker too.
1. Put in all nine flat-head screws, then tighten them.

**Check before you go on:**

- The cover lies flat on the box all the way round.
- The knee pin stands out 11 mm on both sides, ±0.3 mm.
- The rod falls by its own weight.

## Step 2: Foot, ankle springs and sole

![Foot, ankle springs and sole](../../docs/guide/images/leg/step-02.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 1 | `TR-L-601` | Foot |  |  |
| 2 | `BUSH-PTFE-6x8x8` | PTFE composite plain bushing 6 × 8 × 8 mm, steel or bronze back, static limit 250 N/mm² (ISO 3547: SKF PCM 060808 E or the same size of another maker) |  |  |
| 2 | `DIN2098-1.25x10x29.5` | Compression spring, wire 1.25 mm, mean diameter 10 mm, 5.5 active coils, free length 29.5 mm, 4.51 N/mm (DIN 2098) |  |  |
| 1 | `SHAFT-HARD-6H6x32` | Hardened and ground steel shaft 6 mm h6, cut to 32 ±0.2 mm, both ends chamfered |  |  |
| 1 | `ISO4029-M3x4-45H` | Set screw M3 × 4 with cup point, hex socket |  |  |
| 1 | `TR-L-603` | Sole |  |  |
| 1 | `BUSH-PTFE-6x8x8` | The spare one: PTFE composite plain bushing 6 × 8 × 8 mm, steel or bronze back, static limit 250 N/mm² (ISO 3547: SKF PCM 060808 E or the same size of another maker) |  |  |
| 2 | `CABLE-TIE-2.5x150` | Cable tie, 2.5 mm wide, 150 mm or longer |  |  |
| 1 | `GLUE-CYANOACRYLATE` | Superglue, smallest tube |  |  |

1. Press or glue the two lined bushings 6 × 8 × 8 mm into the ears of the foot TR-L-601, flush on both sides. If they
   slide in, use a drop of superglue on the outside only. Try the 6 × 32 mm pin in both now: later two springs are in
   the way.
1. Wear eye protection. Lead a thin cable tie through each ankle spring and back along its outside. Pull it tight with
   pliers until the spring is 16 mm long (about 60 N, as if you lift 6 kg).
1. Lay both springs into the trough of the foot, one at each end, the lock of the tie on top.
1. Put the tongue of the lower link between the two springs. Push the 6 × 32 mm pin through one ear, the link and the
   other ear until it is flush with both. Turn the small set screw at the rear edge of the link against the pin: 0.9
   N·m, with a drop of threadlocker.
1. Cut both cable ties and pull them out.
1. Pull the sole TR-L-603 over the foot, first over one end and then over the other, like a shoe without laces.

**Check before you go on:**

- The springs bring the foot back: tilt it 5 degrees and let go. If it stays where it is, the pin sits too tight in its
  bushings. Take the foot off again, with eye protection on and a cloth over the springs, and put in the spare bushing.
- The foot swings about 20 degrees each way.
- The rim of the sole lies on the foot all the way round.

## Step 3: Knee drive on the outer plate of the upper link

![Knee drive on the outer plate of the upper link](../../docs/guide/images/leg/step-03.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 1 | `TR-L-301` | Upper link outer plate X4 |  |  |
| 1 | `BUSH-PTFE-8x10x8` | PTFE composite plain bushing 8 × 10 × 8 mm, steel or bronze back, static limit 250 N/mm² (ISO 3547: SKF PCM 081008 E or the same size of another maker) |  |  |
| 1 | `RMD-X4-P36-36-E-L` | Drive MyActuator RMD-X4-P36-36-E-L |  |  |
| 2 | `ISO8734-3x10` | Dowel pin 3 m6 × 10, hardened |  |  |
| 6 | `ISO4762-M3x8-12.9` | Socket head screw M3 × 8, class 12.9, heads on TR-L-301 | 1.4 N·m | yes |
| 1 | `BUSH-PTFE-8x10x8` | The spare one: PTFE composite plain bushing 8 × 10 × 8 mm, steel or bronze back, static limit 250 N/mm² (ISO 3547: SKF PCM 081008 E or the same size of another maker) |  |  |

1. Press a lined bushing 8 × 10 × 8 mm into the knee bore of the outer plate TR-L-301. On the inner side, where the
   pocketed face is, it ends flush with the plate. On the outside it stands out 2 mm.
1. Lay the drive on the table with its output up. Put the plate over it: one plug of the drive points to the hip end.
1. Push in the two 3 × 10 mm dowels by hand, then tighten the six screws.

**Check before you go on:**

- The output hub turns without touching the plate.
- The knee pin turns in the bushing by hand.

## Step 4: Crank on the knee drive

![Crank on the knee drive](../../docs/guide/images/leg/step-04.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 1 | `TR-L-401` | Crank X4 |  |  |
| 1 | `SHAFT-HARD-8H6x20` | Hardened and ground steel shaft 8 mm h6, cut to 20 ±0.2 mm, both ends chamfered |  |  |
| 3 | `ISO8734-3x10` | Dowel pin 3 m6 × 10, hardened |  |  |
| 4 | `ISO4762-M3x8-12.9` | Socket head screw M3 × 8, class 12.9, heads on TR-L-401 | 1.4 N·m | yes |

1. Clean the journal, a piece of hardened shaft 8 × 20 mm, and its bore in the crank TR-L-401. Glue it in with strong
   retaining compound until it meets the bottom: 10 mm stand out.
1. Press three 3 × 10 mm dowels into the back of the crank until 2.8 mm stand out. Not more: the holes in the drive are
   3 mm deep.
1. Turn the output by hand until the hub's hole pattern matches the crank: at zero the crank points to the front side of
   the link, square to it.
1. Set the crank on the hub by hand and tighten the four screws. Two holes in the hub stay empty: they lie under the
   crank's arm.

**Check before you go on:**

- The crank sits flat: no light between crank and hub.
- Seen from the side, the arm of the crank passes 1.5 mm above the plate.

## Step 5: Lower link and rod on the crank

![Lower link and rod on the crank](../../docs/guide/images/leg/step-05.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 2 | `THRUST-8x18x1.5-PLASTIC` | Thrust washer 8 × 18 × 1.5 mm of bearing plastic (igus GTM-0818-015 or alike) |  |  |
| 1 | `SHAFT-HARD-6H6x20` | Hardened and ground steel shaft 6 mm h6, cut to 20 ±0.2 mm, both ends chamfered |  |  |

1. Lay two plastic washers on the outer knee bushing.
1. Lay the lower link down with its pin in the bushing, and guide the free eye of the rod into the slot of the crank.
1. Push the 6 × 20 mm pin through crank and rod by hand until it meets the bottom, with a drop of threadlocker at its
   two ends. Keep the bushing in the rod clean.

**Check before you go on:**

- Swung by hand over its whole range, the crank passes the rod without touching it.

## Step 6: Stop blocks with their urethane rods

![Stop blocks with their urethane rods](../../docs/guide/images/leg/step-06.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 1 | `TR-L-306` | Upper link frame |  |  |
| 1 | `TR-L-304` | Stop block, straight knee |  |  |
| 4 | `PU-ROD-D10-95A` | Polyurethane rod, 10 mm, 90 to 95 Shore A, a piece 25.5 mm long, cut with a sharp knife |  |  |
| 1 | `THERMAL-PASTE` | Thermal paste without metal, smallest tube |  |  |

1. Put a thin film of thermal paste on both ends of the link frame TR-L-306 and of the block TR-L-304 and set them into
   their recesses in the outer plate, as in the picture. TR-L-304 goes to the front of the knee.
1. Cut four pieces of the urethane rod, 25.5 mm long, with a sharp knife. Lay one into each of the four grooves, its
   lower end in the round seat of the plate.

**Check before you go on:**

- Frame and block stand on the bottom of their recesses.
- The rods stand out of the grooves: 2.4 mm at the hip, rear side, 2.4 mm at the hip, front side, 2.5 mm behind the
  knee, 2.1 mm in TR-L-304, all ±0.2 mm.

## Step 7: Inner plate of the upper link

![Inner plate of the upper link](../../docs/guide/images/leg/step-07.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 2 | `THRUST-8x18x1.5-PLASTIC` | Thrust washer 8 × 18 × 1.5 mm of bearing plastic (igus GTM-0818-015 or alike) |  |  |
| 1 | `TR-L-302` | Upper link inner plate |  |  |
| 2 | `BUSH-PTFE-8x10x8` | PTFE composite plain bushing 8 × 10 × 8 mm, steel or bronze back, static limit 250 N/mm² (ISO 3547: SKF PCM 081008 E or the same size of another maker) |  |  |
| 4 | `ISO4762-M3x35-12.9` | Socket head screw M3 × 35, class 12.9, heads on TR-L-301 | 1.4 N·m | yes |
| 2 | `DIN988-8x14x0.1` | Shim ring 8 × 14 × 0.1 mm, DIN 988 |  |  |
| 1 | `DIN988-8x14x0.2` | Shim ring 8 × 14 × 0.2 mm, DIN 988 |  |  |

1. Press a lined bushing 8 × 10 × 8 mm into the knee bore of the inner plate TR-L-302, flush with its pocketed face.
   Press another one into the bore behind the crank until it stands out 1.2 mm on that face.
1. Lay the other two plastic washers on the lower link.
1. Put the inner plate on: journal and knee pin go into their bushings, frame, block and rods into their recesses.
1. Push the four long screws through from the outside. **Leave them loose.** Swing the knee over its whole range a few
   times: that puts the two plates in line. Then tighten the screws and swing it again.
1. Push the lower link outboard and inboard and measure the play along the knee pin with a feeler gauge. 0.1 to 0.3 mm
   is right. If it has more, open the plate again and lay a shim ring 8 × 14 mm of 0.1 or 0.2 mm between the two washers
   of one side.

**Check before you go on:**

- The knee swings freely from stop to stop without touching a plate.
- The knee has 0.1 to 0.3 mm of play along its pin.

## Step 8: Front guard and knee bumper

![Front guard and knee bumper](../../docs/guide/images/leg/step-08.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 1 | `TR-L-701` | Front guard |  |  |
| 2 | `ISO4762-M3x35-12.9` | Socket head screw M3 × 35, class 12.9, heads on TR-L-301 | 0.8 N·m | yes |
| 1 | `TR-L-705` | Knee bumper X4 |  |  |
| 1 | `CABLE-TIE-4.8x300` | Cable tie, 4.8 mm wide, 300 mm long |  |  |

1. Slide the front guard TR-L-701 in between the two plates from the front: its ears pass left and right of the rod.
1. Push two long M3 screws through from the outside. Tighten them only until the plates touch the plastic.
1. Pull the bumper TR-L-705 over the free end of the knee drive, its two openings over the connectors. Tie it down with
   a cable tie in its groove.

**Check before you go on:**

- The knee swings from stop to stop without touching a guard.
- Nothing that turns can be reached with a finger from the front.

## Step 9: Roll drive on the roll plate

![Roll drive on the roll plate](../../docs/guide/images/leg/step-09.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 1 | `TR-L-102` | Roll plate |  |  |
| 1 | `RMD-X4-P36-36-E-L` | Drive MyActuator RMD-X4-P36-36-E-L |  |  |
| 2 | `ISO8734-3x10` | Dowel pin 3 m6 × 10, hardened |  |  |
| 6 | `ISO4762-M3x8-12.9` | Socket head screw M3 × 8, class 12.9, heads on TR-L-102 | 1.4 N·m | yes |
| 2 | `ISO8734-3x20` | Dowel pin 3 m6 × 20, hardened |  |  |

1. Lay the roll plate TR-L-102 on a flat piece of steel with the counterbores up. Press the two 3 × 20 mm dowels in
   until they touch the steel. They will carry the stop blocks.
1. Lay the drive on the table with its output up. Put the plate over it, counterbores up, so that one connector points
   to the top.
1. Push in the two 3 × 10 mm dowels by hand, then tighten the six screws.

**Check before you go on:**

- The output hub turns without touching the plate.

## Step 10: Two roll stop blocks

![Two roll stop blocks](../../docs/guide/images/leg/step-10.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 1 | `TR-L-104` | Roll stop block, outward |  |  |
| 2 | `PU-ROD-D10-95A` | Polyurethane rod, 10 mm, 90 to 95 Shore A, a piece 13 mm long, cut with a sharp knife |  |  |
| 2 | `ISO10642-M3x20-10.9` | Flat-head screw M3 × 20, class 10.9, heads on TR-L-104 | 1 N·m | yes |
| 1 | `TR-L-105` | Roll stop block, inward |  |  |
| 2 | `ISO10642-M3x20-10.9` | Flat-head screw M3 × 20, class 10.9, heads on TR-L-105 | 1 N·m | yes |

1. Slide each block over its dowel, dry, on the front of the plate, open sides facing each other. TR-L-104 goes to the
   bottom, TR-L-105 to the top.
1. Put in its two flat-head screws from the front.
1. Glue a 13 mm long piece of the urethane rod into each groove with a drop of superglue, 0.5 mm away from the plate.

**Check before you go on:**

- The rods stand out: 2.8 mm in TR-L-104 and 2.4 mm in TR-L-105, ±0.2 mm.

## Step 11: Roll plate on the spine, spine on the stand

![Roll plate on the spine, spine on the stand](../../docs/guide/images/leg/step-11.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 1 | `TR-L-101` | Hip spine |  |  |
| 4 | `ISO8734-4x12` | Dowel pin 4 m6 × 12, hardened |  |  |
| 2 | `ISO4762-M4x12-12.9` | Socket head screw M4 × 12, class 12.9, heads on TR-L-102 | 3 N·m | yes |
| 4 | `ISO4762-M6x12-12.9` | Socket head screw M6 × 12, class 12.9, heads on TR-L-101 | 10 N·m | no |

1. Press the four 4 × 12 mm dowels into the two ends of the spine TR-L-101 until they meet the bottom: 6 mm stand out at
   the rear end, 5 mm at the front end.
1. Put the roll plate on the two dowels at the rear end. Tighten the two screws from behind.
1. Bolt the spine to the stand or the robot with the four M6 screws. Do this now: later the pitch drive hides their
   heads.

**Check before you go on:**

- The spine lies flat on the stand.
- The roll plate stands square to it.

## Step 12: Yoke frame

![Yoke frame](../../docs/guide/images/leg/step-12.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 1 | `TR-L-201` | Yoke rear wall |  |  |
| 1 | `TR-L-209` | Roll stop pad |  |  |
| 2 | `ISO10642-M4x10-10.9` | Flat-head screw M4 × 10, class 10.9, heads on TR-L-209 | 2 N·m | yes |
| 1 | `TR-L-203` | Pitch drive plate |  |  |
| 1 | `ISO4762-M3x6-12.9` | Socket head screw M3 × 6, class 12.9, head on TR-L-203 | 0.8 N·m | no |
| 1 | `TR-L-202` | Yoke front wall |  |  |
| 1 | `TR-L-205` | Yoke top plate |  |  |
| 4 | `ISO8734-3x12` | Dowel pin 3 m6 × 12, hardened |  |  |
| 7 | `ISO4762-M3x8-12.9` | Socket head screw M3 × 8, class 12.9, heads on TR-L-201 | 1.4 N·m | yes |
| 5 | `ISO4762-M3x12-12.9` | Socket head screw M3 × 12, class 12.9, heads on TR-L-202 | 1.4 N·m | yes |
| 4 | `ISO4762-M3x12-12.9` | Socket head screw M3 × 12, class 12.9, heads on TR-L-203 | 1.4 N·m | yes |

1. Screw the stop pad TR-L-209 to the nose of the rear wall TR-L-201 with its two flat-head screws, on the side that
   looks into the yoke. Its thick end lies at the tip of the nose and its edges are flush with the nose.
1. Put a screw M3 × 6 into the small thread of the drive plate TR-L-203, on the side without counterbores, finger-tight.
   It will hold thermistor 2. If you have that one already, put it under the screw now: later only an L-shaped key gets
   there.
1. Press the four 3 × 12 mm dowels into the edges of the drive plate until they meet the bottom. Spread a thin film of
   thermal paste on these two edges: the walls cool the drive, and the dowels, not the friction, carry the load here.
   Set the rear wall and the front wall TR-L-202 against it and put in their screws, loose.
1. Lay the top plate TR-L-205 against the drive plate and the rear wall and put in its screws, loose.
1. Stand the frame on its flat outer side, where the arm will sit, on a glass plate or a machine table. Tighten the
   walls first, then the top plate.

**Check before you go on:**

- The outer edges of rear wall and top plate form one flat face: a straight edge shows no gap over 0.05 mm.

## Step 13: Yoke frame on the roll drive

![Yoke frame on the roll drive](../../docs/guide/images/leg/step-13.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 1 | `TR-L-206` | Hub disc |  |  |
| 3 | `ISO8734-3x12` | Dowel pin 3 m6 × 12, hardened |  |  |
| 6 | `ISO4762-M3x12-12.9` | Socket head screw M3 × 12, class 12.9, heads on TR-L-201 | 1.4 N·m | yes |

1. Turn the output of the roll drive by hand until its hole pattern stands as in the picture.
1. Push the three 3 × 12 mm dowels through the hub disc TR-L-206 into the hub by hand: they hold the disc.
1. Move the frame in from the front onto the three dowels: the nose goes between the two rubber rods.
1. Tighten the six screws through the six holes in the front wall, with a long 2.5 mm key (blade 120 mm or more).

**Check before you go on:**

- The yoke swings by hand until the nose meets each rubber rod.

## Step 14: Front bulkhead and front stub axle

![Front bulkhead and front stub axle](../../docs/guide/images/leg/step-14.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 1 | `TR-L-103` | Front bulkhead |  |  |
| 1 | `BUSH-PTFE-10x12x8` | PTFE composite plain bushing 10 × 12 × 8 mm, steel or bronze back, static limit 250 N/mm² (ISO 3547: SKF PCM 101208 E or the same size of another maker) |  |  |
| 2 | `ISO4762-M4x12-12.9` | Socket head screw M4 × 12, class 12.9, heads on TR-L-103 | 3 N·m | yes |
| 1 | `IR-7x10x16` | Inner ring for needle roller bearings 7 × 10 × 16 mm, hardened and ground (INA or SKF IR 7X10X16, NTN 1R7X10X16) |  |  |
| 1 | `ISO4762-M6x20-12.9` | Socket head screw M6 × 20, class 12.9, head on IR-7x10x16 | 6 N·m | yes |
| 1 | `BUSH-PTFE-10x12x8` | The spare one: PTFE composite plain bushing 10 × 12 × 8 mm, steel or bronze back, static limit 250 N/mm² (ISO 3547: SKF PCM 101208 E or the same size of another maker) |  |  |

> [!WARNING]
> **The M6 × 20 screw of this step must have 12.9 on its head.** The box of the motor rig holds M6 × 20 screws marked
> 8.8. They look the same and hold two fifths less. This one holds an axle on which the leg hangs.

1. Press a lined bushing 10 × 12 × 8 mm into the front bulkhead TR-L-103: it stands out 0.5 mm on the flat side, which
   looks at the yoke, and 2.5 mm on the other.
1. Slide the bulkhead over the two dowels of the spine. They stay dry and have a little room. Put in its two screws,
   loose.
1. Push the stub axle, a bearing ring 7 × 10 × 16 mm, from the front through the bushing until it stands in its seat in
   the front wall. Put the M6 screw through it and tighten it.
1. Swing the yoke a few times: the bushing finds its place. Then tighten the two screws.

**Check before you go on:**

- The yoke swings freely from stop to stop. If it binds, loosen the two screws, swing it, and tighten again.

## Step 15: Pitch drive

![Pitch drive](../../docs/guide/images/leg/step-15.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 1 | `RMD-X4-P36-36-E-L` | Drive MyActuator RMD-X4-P36-36-E-L |  |  |
| 2 | `ISO8734-3x10` | Dowel pin 3 m6 × 10, hardened |  |  |
| 6 | `ISO4762-M3x8-12.9` | Socket head screw M3 × 8, class 12.9, heads on TR-L-203 | 1.4 N·m | yes |
| 1 | `TR-L-210` | Yoke outer arm |  |  |
| 1 | `BUSH-PTFE-10x12x8` | PTFE composite plain bushing 10 × 12 × 8 mm, steel or bronze back, static limit 250 N/mm² (ISO 3547: SKF PCM 101208 E or the same size of another maker) |  |  |
| 6 | `ISO4762-M3x12-12.9` | Socket head screw M3 × 12, class 12.9, heads on TR-L-210 | 1.4 N·m | yes |

1. Bring the drive in from below, between the yoke and the spine, one connector forward and down, the other one back and
   up. Lift it until the hub passes the plate.
1. Push in the two 3 × 10 mm dowels by hand from outboard, then tighten the six screws.
1. Press a lined bushing 10 × 12 × 8 mm into the outer arm TR-L-210: it stands out 1 mm on the pocketed side, which
   looks inward, and 2 mm outside.
1. Screw the arm to the outer edges of rear wall and top plate. **Leave its six screws loose** until the leg hangs.

**Check before you go on:**

- The output hub turns without touching the plate.
- The arm can still be pushed to and fro by a few tenths of a millimeter.

## Step 16: Leg on the pitch drive

![Leg on the pitch drive](../../docs/guide/images/leg/step-16.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 1 | `TR-L-206` | Hub disc |  |  |
| 3 | `ISO8734-3x12` | Dowel pin 3 m6 × 12, hardened |  |  |
| 1 | `IR-7x10x16` | Inner ring for needle roller bearings 7 × 10 × 16 mm, hardened and ground (INA or SKF IR 7X10X16, NTN 1R7X10X16) |  |  |
| 1 | `ISO4762-M6x25-12.9` | Socket head screw M6 × 25, class 12.9, head on IR-7x10x16 | 8 N·m | yes |
| 6 | `ISO4762-M3x12-12.9` | Socket head screw M3 × 12, class 12.9, heads on TR-L-302 | 1.4 N·m | yes |

> [!WARNING]
> **This is the longer of the two M6 screws, 25 mm, with 12.9 on its head.** The axle at the front has one of 20 mm.
> Here that one would hold on only half of its thread.

1. Turn the output of the pitch drive until its hole pattern stands as in the picture.
1. Push the three 3 × 12 mm dowels through the hub disc TR-L-206 into the hub by hand: they hold the disc.
1. Lift the leg from below between the drive plate and the outer arm, then push it inboard onto the three dowels.
1. Push the second stub axle from outside through the bushing of the arm until it stands in its seat in the outer plate.
   Turn its M6 screw in by hand. Now the leg hangs on its own.
1. Put in the six hub screws from outside, through the six holes in the outer plate. The arm hides some of them: swing
   the leg 30 degrees forward or backward, and each comes into view below the arm or behind one of its two holes.
   Tighten them in two rounds.
1. Tighten the M6 screw. Its tip now stands out 4 mm between the two plates of the leg: feel for it. Swing the leg to
   and fro a few times: the arm finds its place. Then tighten the six screws of the arm, starting next to the corner.

**Check before you go on:**

- The leg swings by hand from stop to stop, as freely as before the arm was tight.
- Pushing the foot sideways gives no knock at the hip.
- To take the leg off later, only this M6 screw and the six hub screws come out. If the stub axle does not follow by
  hand, a magnet pulls it.

## Step 17: Cable guide, cable bracket and two small screws

![Cable guide, cable bracket and two small screws](../../docs/guide/images/leg/step-17.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 1 | `TR-L-704` | Cable guide |  |  |
| 2 | `ISO4762-M3x8-12.9` | Socket head screw M3 × 8, class 12.9, heads on TR-L-704 | 0.8 N·m | yes |
| 1 | `TR-L-708` | Cable bracket |  |  |
| 2 | `ISO10642-M3x8-10.9` | Flat-head screw M3 × 8, class 10.9, heads on TR-L-708 | 0.8 N·m | yes |
| 1 | `ISO4762-M3x6-12.9` | Socket head screw M3 × 6, class 12.9, head on TR-L-102 | 0.8 N·m | no |
| 1 | `ISO4762-M3x6-12.9` | Socket head screw M3 × 6, class 12.9, head on TR-L-301 | 0.8 N·m | no |

1. Screw the cable guide TR-L-704 to the top plate of the yoke. Its short end hangs over the inner edge and points
   forward.
1. Screw the cable bracket TR-L-708 to the front bulkhead with its two flat-head screws. Its lid covers the stub axle.
1. Put a screw M3 × 6 into the small thread beside the roll drive, on the back of TR-L-102, and beside the knee drive,
   on the outside of TR-L-301, finger-tight. Each will hold one thermistor. No other screw has to be opened for that.

**Check before you go on:**

- The yoke swings from stop to stop and touches neither guide nor bracket.

## Step 18: Knee boot

![Knee boot](../../docs/guide/images/leg/step-18.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 1 | `HOOK-LOOP-20x300` | Hook-and-loop tape, 20 mm wide, self-adhesive, 300 mm of both sides |  |  |
| 1 | `TR-L-703` | Knee boot |  |  |

1. Stick hook-and-loop tape to the two long edges of the boot TR-L-703. Wrap it round the knee, wide end up, and close
   it at the back.
1. Leave a loose fold behind the knee.

**Check before you go on:**

- The knee bends to both stops. The fold moves outward, not between the plates.

## Step 19: Try the three zero pins

![Try the three zero pins](../../docs/guide/images/leg/step-19.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 3 | `ROD-GROUND-6H6x100` | Ground steel rod 6 mm h6, 100 mm long, both ends chamfered (silver steel or a loose-fit gauge pin) |  |  |

1. Do this before the leg is connected to any supply. Later the same pins hold the joints while the drives are told
   their zero.
1. Roll: push a 6 mm pin from behind through the hole beside the roll drive into the rear wall of the yoke.
1. Pitch: push the second pin from outboard through both plates of the upper link into the drive plate.
1. Knee: push the third pin from outboard through the arm of the outer plate below the knee into the lower link.
1. Now every joint stands at zero, within about 0.1 degrees. Pull all three pins out again.

**Check before you go on:**

- Each pin slides in by hand, without a hammer, while you swing the joint a little.
- Three pins lie on the table. A drive that moves while a pin is in bends the leg or breaks it.

## Step 20: Lay the harness

![Lay the harness](../../docs/guide/images/leg/step-20.png)

| Quantity | Part | What it is | Tighten to | Threadlocker |
| --- | --- | --- | --- | --- |
| 15 | `CABLE-TIE-2.5x150` | Cable tie, 2.5 mm wide, 150 mm or longer |  |  |

1. **Leave this step out for now.** The harness is made and measured in part F of [chapter
   12](../../docs/guide/12-wire-the-leg.md). Section F4 sends you back here. Read it before you go on.
1. **Do not push a plug into a drive.** A plug with two wires swapped destroys the drive at once. Every plug is measured
   first and goes in during part G of chapter 12, one drive at a time. Until then it hangs beside its drive.
1. Put a cover on the connector of each drive that stays empty, because it can carry 48 V: the upper one of the roll
   drive, the upper one of the pitch drive and the one of the knee drive that points to the knee.
1. Tie the lever connectors JP and JN to the bracket TR-L-708, one above the other, wires leaving outboard. One cable
   tie each.
1. Cable of the knee drive: 115 mm of free cable from the tie behind its plug to the outer end of the guide TR-L-704.
   Then through the guide. Then 105 mm of free cable down to the outboard saddle of the bracket. Two ties at each end of
   the guide and two at the saddle.
1. Cable of the pitch drive: 130 mm of free cable from the tie behind its plug, in a bow below the drive, up into the
   lower saddle of the bracket. Two ties.
1. Cable of the roll drive: from the lower edge of the bracket along the lower edge of the spine to the hole in the
   lower corner of the roll plate, one tie at each end, then to the lower connector of the drive. It does not move. The
   CAN lead C24 comes from outside to the same plug. Tie it to the same corner and bend it no tighter than 60 mm.
1. Fold what is left of the wires into one flat loop on the front of the bracket and tie it down. Tie the supply cable
   to the upper edge of the bracket.
1. Thermistors: number 1 under the small screw on TR-L-102, number 2 on TR-L-203, number 3 on TR-L-301, 0.8 N·m. An
   L-shaped key reaches all three. Lead their wires along the cable of the same drive.

**Check before you go on:**

- The free pieces are as long as stated, ±5 mm.
- Swing each joint by hand from stop to stop. The three free pieces stay in wide bows, nowhere tighter than a radius of
  25 mm. Nothing gets tight, rubs on an edge or hangs into a gap that closes.
- Three plugs hang free, three connectors have a cover.
