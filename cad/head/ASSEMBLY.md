# Order of assembly

**Status, December 2026: worked out on the computer. Nobody has built one.** The guide with a picture for every step
will be made from this page. Until then the page is for people who design, check, or want to try.

> **Everything on this page is done without power. Pull the supply out first.** The open head has gaps that pinch, and
> it moves without warning when it has power. The balance spring is tight: wear glasses when you hook it in or out.

How do we know that it goes together? `python -m cad.head.order` takes the drawn head apart, from the last piece back to
the first, and stops where something is stuck:

- Each piece has to come out on a straight way, or around one corner.
- A hex key or a screwdriver has to reach every screw, with room to turn it.
- Every nut has to sit so that it cannot turn. No wrench is needed.
- What you set or open later has to be within reach on the finished head.

What the computer does not know: how tight a printed seat is, how a cable behaves, how much patience you have.

## Before the first screw

1. **Give every servo its number** while it still lies on the table:
   [firmware/head](../../firmware/head/README.md#give-new-servos-their-numbers). Write the number on its case.
2. **Leave the horns where they are when the servos come.** Put disc, crank or driver on so that the mark on the horn
   stands in the middle of its turn when the joint is at zero, give or take 30°. The program finds the exact angle at
   the hard stops.
3. **Press the bearings in by hand,** square, with the flat side of a block of wood. Their seats have small ribs that
   give way. A bearing that needs a hammer sits crooked.
4. **Put every nut into its pocket** and pull it down with a screw of the same size from the other side. Take that screw
   out again.
5. **Set the four clutches that have a disc** before their levers go in: [how](README.md#set-the-clutches).
6. **Glue the lenses to their displays** a day before: [how](README.md#eyes-lids-and-brows).

Tools: hex keys 2, 2.5, 3 and 4 mm, a small cross-head screwdriver, tweezers for the nuts, a luggage scale.

## How to read the tables

Each line is a piece that you put together on the table. Its parts go on in the order in which they stand there. A
number in bold is a piece from a line above, and goes on as a whole. "4 × M3 × 10" are four screws M3 with a length of
10 mm. The last column names the hex keys, "cross-head" is the screwdriver.

## Neck

<!-- made by cad/head/build.py: neck -->

| Piece | What | Goes on, in this order | Hex key, mm |
| --- | --- | --- | --- |
| Ne1 | Servo of the nod. Set its clutch first. Comes in from the right | Servo ROBOTIS XC430-W240-T, TR-H-108 Clutch disc, 4 × screw M2.6 × 5 for plastic, TR-H-109 Clutch lever, 3 × Nut M3, 6 × Disc spring 8 × 3.2 × 0.3, M3 × 16 | 2.5, cross-head |
| Ne2 | Base. Four magnets hold it on the foot plate | TR-H-102 Base of the neck, Nut M5, 4 × Nut M3, 2 × Ball bearing F686ZZ, 4 × Pot magnet, 4 × flat head M3 × 10, **Ne1**, 6 × screw M2.6 × 5 for plastic | 2, cross-head |
| Ne3 | Yaw plate with the servo of the turn. Set its clutch first. Comes down on the cradle | TR-H-104 Yaw plate, Servo ROBOTIS XC330-M288-T, 4 × screw M2 × 12 for plastic, TR-H-108 Clutch disc, 4 × screw M2 × 6 for plastic, TR-H-109 Clutch lever, 3 × Nut M3, 6 × Disc spring 8 × 3.2 × 0.3, M3 × 16 | 2.5, cross-head |
| Ne4 | Tube block. From above | TR-H-105 Tube block, Nut M6, Nut M4 |  |
| Ne5 | Left yaw link. From below | TR-H-111 Yaw link, 2 × Ball bearing 693ZZ |  |
| Ne6 | Right yaw link. From below | TR-H-111 Yaw link, 2 × Ball bearing 693ZZ |  |
| Ne7 | Cradle. Comes down between the arms of the base | TR-H-103 Cradle, Nut M5, 2 × Nut M3, Nut M5, 2 × Nut M3, Nut M4, 2 × Ball bearing 688ZZ, Shim 8 × 14 × 1, **Ne3**, **Ne4**, M4 × 10, 2 × M3 × 10, shoulder screw 8 × 25, **Ne5**, **Ne6**, 2 × M3 × 10, Large washer M3, 4 × Disc spring 8 × 3.2 × 0.3, M3 × 12, Large washer M3, 4 × Disc spring 8 × 3.2 × 0.3, M3 × 12 | 2.5, 3, 4 |
| Ne8 | Upper pitch link. From the right | TR-H-110 Pitch link, 2 × Ball bearing 693ZZ |  |
| Ne9 | Lower pitch link. From the front | TR-H-110 Pitch link, 2 × Ball bearing 693ZZ |  |
| Ne10 | Spring hook. From above, the spring goes in last | TR-H-112 Spring hook, Nut M4 |  |
| Ne11 | Neck | TR-H-101 Foot plate, 4 × button head M5 × 10, **Ne2**, **Ne7**, 2 × shoulder screw 6 × 12, M5 × 20, **Ne8**, **Ne9**, 2 × M3 × 10, Large washer M3, 4 × Disc spring 8 × 3.2 × 0.3, M3 × 12, Large washer M3, 4 × Disc spring 8 × 3.2 × 0.3, M3 × 12, **Ne10**, M4 × 35, M4 × 20 | 2.5, 3, 4 |

<!-- end: neck -->

- **The axle of the turn** comes from below, through both bearings and the yaw plate. Its nut sits in the tube block.
- **The pivot screws** come from outside, through the bearings of the base into the nuts of the cradle. Then the stop
  pin, from the left. Before the links go on, try the nod: it has to swing freely from stop to stop.
- **The spring comes last.** Let its screw out as far as it goes. Hook the spring in at the front, then at the rear.
  Turn the screw in until the spring begins to pull. [Set it](README.md#without-power) when the head is
  complete.

## Skull

<!-- made by cad/head/build.py: skull -->

| Piece | What | Goes on, in this order | Hex key, mm |
| --- | --- | --- | --- |
| Sk1 | Cage. Set its clutch first. Goes in from above, before the servo of the tilt | TR-H-107 Cage with clutch ring, 2 × Nut M3, TR-H-108 Clutch disc, 2 × Disc spring 8 × 3.2 × 0.2, 2 × Disc spring 8 × 3.2 × 0.3, M3 × 16 | 2.5 |
| Sk2 | Tube. Slides in from the rear, through the ring of the cage | TR-H-106 Roll tube, 2 × Ball bearing 6704-2RS |  |
| Sk3 | Hub cap. From below | TR-H-202 Hub cap, 4 × Nut M3, Nut M4, TR-H-203 Brake pad |  |
| Sk4 | The left brow on its shaft. Slides in from outside | TR-H-406 Brow shaft, Nut M3, TR-H-409 Brow, left, Washer M3, M3 × 12 | 2.5 |
| Sk5 | The left fork. From inside, on the end of the shaft | TR-H-407 Brow fork, Nut M3 |  |
| Sk6 | The right brow on its shaft. Slides in from outside | TR-H-406 Brow shaft, Nut M3, TR-H-410 Brow, right, Washer M3, M3 × 12 | 2.5 |
| Sk7 | The right fork. From inside, on the end of the shaft | TR-H-407 Brow fork, Nut M3 |  |
| Sk8 | Servo of the jaw. Set its clutch first. Comes in from below | Servo ROBOTIS XL330-M288-T, TR-H-108 Clutch disc, 4 × screw M2 × 6 for plastic, TR-H-302 Jaw lever, 2 × Nut M3, 6 × Disc spring 8 × 3.2 × 0.2, M3 × 16 | 2.5, cross-head |
| Sk9 | Frame of the jaw. From below | TR-H-301 Jaw frame, Nut M4, 2 × Nut M3, Nut M4, 3 × Nut M3 |  |
| Sk10 | Link of the jaw. From the front | TR-H-303 Jaw link, 2 × Ball bearing 693ZZ |  |
| Sk11 | Servo of the lid. Horn at zero first | Servo ROBOTIS XL330-M077-T, TR-H-405 Lid driver, 4 × screw M2 × 6 for plastic | cross-head |
| Sk12 | Lens on its display. Clear glue, no bubbles. Goes in tipped by 25° | Half ball, Round display 1.28 inch |  |
| Sk13 | The left eye. Comes in from outside. The lid snaps on last | TR-H-401 Eye bracket, left, 2 × Nut M3, **Sk11**, screw M2 × 12 for plastic, **Sk12**, 2 × Nut M3, TR-H-404 Display ring, 2 × M3 × 10, TR-H-403 Lid | 2.5, cross-head |
| Sk14 | Servo of the lid. Horn at zero first | Servo ROBOTIS XL330-M077-T, TR-H-405 Lid driver, 4 × screw M2 × 6 for plastic | cross-head |
| Sk15 | Lens on its display. Clear glue, no bubbles. Goes in tipped by 25° | Half ball, Round display 1.28 inch |  |
| Sk16 | The right eye. Comes in from outside. The lid snaps on last | TR-H-402 Eye bracket, right, 2 × Nut M3, **Sk14**, screw M2 × 12 for plastic, **Sk15**, 2 × Nut M3, TR-H-404 Display ring, 2 × M3 × 10, TR-H-403 Lid | 2.5, cross-head |
| Sk17 | Skull | TR-H-201 Core of the skull, 2 × Nut M3, Thin nut M5, 2 × Nut M4, 7 × Nut M3, Thin nut M5, 2 × Nut M4, 5 × Nut M3, **Sk1**, Servo ROBOTIS XC330-M288-T, 4 × screw M2 × 12 for plastic, 4 × screw M2 × 6 for plastic, **Sk2**, **Sk3**, 4 × M3 × 12, M3 × 16, set screw M4 × 6, Servo ROBOTIS XL330-M288-T, 3 × screw M2 × 12 for plastic, **Sk4**, **Sk5**, TR-H-408 Brow crank, 4 × screw M2 × 6 for plastic, 2 × Disc spring 8 × 3.2 × 0.2, 2 × Disc spring 8 × 3.2 × 0.3, M3 × 12, Servo ROBOTIS XL330-M288-T, 3 × screw M2 × 12 for plastic, **Sk6**, **Sk7**, TR-H-408 Brow crank, 4 × screw M2 × 6 for plastic, 2 × Disc spring 8 × 3.2 × 0.2, 2 × Disc spring 8 × 3.2 × 0.3, M3 × 12, **Sk8**, 4 × screw M2 × 12 for plastic, **Sk9**, 2 × shoulder screw 6 × 12, 2 × M4 × 10, **Sk10**, 2 × M3 × 10, Head board, 4 × M3 × 10, **Sk13**, 2 × M3 × 10, **Sk16**, 2 × M3 × 10 | 2, 2.5, 3, cross-head |

<!-- end: skull -->

- **The servo of the tilt** is screwed to the mast from the front. Its horn meets the disc that already sits in the
  front ring of the cage: four small screws join them, through the ring from behind.
- **The tube** needs no force. If it does not slide through the rear ring of the cage, open the clamp of that ring.
- **The lids** snap on two axles. Bend the rear arm of the bracket back by a millimeter.

## Head and neck together

1. **Plug the cable into the servo of the turn,** into its right socket, while the neck is still open. Later the hub
   covers it.
2. Turn the screw of the tube block out of its nut and pull it back by 16 mm. It stays in its hole. Further in, it lies
   in a groove of the tube: that keeps the head from sliding off, even with a loose screw.
3. Lead the cables through the tube, one after the other: first the one of the nod's servo, then USB, then the neck
   cable.
4. Slide the tube into its block from the front. The two claws of the cage go over the front end of the yaw plate at the
   same time.
5. Push the screw of the tube block back in and tighten it, with the head straight. The long end of the key stands up
   through the opening in the roof, on the left beside the board.
6. Tie the three cables together at the front end of the tube, at the fin behind it, and at the post of the base, with
   106 mm between fin and post.
7. Lead the cable of the turn's servo past the right claw and tie it to the right arm of the cage, from outside.

## Stand

<!-- made by cad/head/build.py: stand -->

| Piece | What | Goes on, in this order | Hex key, mm |
| --- | --- | --- | --- |
| St1 | Voice box with the front | TR-H-608 Voice box, 6 × Nut M5, Voice board Seeed ReSpeaker Lite, Loudspeaker Dayton Audio DMA45-4, TR-H-604 Front panel, TR-H-609 Grille with name, 2 × Washer M5, 2 × M5 × 20 | 4 |
| St2 | Top | TR-H-602 Port plate, TR-H-606 Button panel, TR-H-607 Corner block, 2 × Nut M5, TR-H-607 Corner block, 2 × Nut M5, TR-H-607 Corner block, 2 × Nut M5, TR-H-607 Corner block, 2 × Nut M5, TR-H-607 Corner block, 2 × Nut M5, TR-H-607 Corner block, 2 × Nut M5, 6 × flat head M5 × 20, Stop button, Start button | 3 |
| St3 | Stand | TR-H-601 Base plate, 4 × Rubber foot, TR-H-610 Board post, 2 × Nut M5, 2 × Nut M3, TR-H-610 Board post, 2 × Nut M5, 2 × Nut M3, 2 × TR-H-607 Corner block, 4 × Nut M5, 4 × M5 × 20, Stand board, 4 × M3 × 10, Small USB hub with a cable, **St1**, 2 × M5 × 20, TR-H-605 Rear panel, **St2**, TR-H-603 Cheek, Washer M5, M5 × 20, Washer M5, M5 × 20, Washer M5, M5 × 20, Washer M5, M5 × 20, Washer M5, M5 × 20, Washer M5, M5 × 20, TR-H-603 Cheek, Washer M5, M5 × 20, Washer M5, M5 × 20, Washer M5, M5 × 20, Washer M5, M5 × 20, Washer M5, M5 × 20, Washer M5, M5 × 20 | 2.5, 4 |

<!-- end: stand -->

The buttons come in two pieces: the head goes in from above, the contacts snap on from below.

## What you reach later

The skin is off, the head stands on its stand, and the supply is unplugged:

| You want to | It is behind |
| --- | --- |
| set the clutches of nod and turn, all four brakes on their links, the balance spring | nothing |
| set the clutch of the jaw | nothing: open the mouth by about 12°, the key goes through the hole in the front plate |
| set the clutch of a brow | nothing |
| set the clutch or the brake of the tilt | the left eye: two screws M3 from below. Somebody has to push the mouth open as far as it goes, then the key fits past the jaw |
| take the head off its neck | nothing. Unplug neck cable, USB and the nod's servo at the board, unplug the cable of the turn's servo at its upper end, and undo the ties at fin and tube. Hold the head straight: the key stands up through the opening in the roof, on the left beside the board. The screw of the tube block comes out of its nut and 16 mm back. The cables slide out of the tube |
| take the head off the stand | nothing: pull it up, unplug two cables |
