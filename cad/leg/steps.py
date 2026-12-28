# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The order of assembly: what to do at each step, and every screwed joint with its screw, torque and threadlocker.

`assembly.py` gives each item the number of its step. `table` says what lies on the bench at that moment: sub-assemblies
are built one after the other and joined later, so a screw only has to be reached past the parts of its own
sub-assembly. Torques are calculated in `strength.py` and have not been tried on a real joint.
"""

from __future__ import annotations

from dataclasses import dataclass

from cad.common.fasteners import Screw

from . import model as M
from .layout import FREE_CABLE


@dataclass(frozen=True)
class Step:
    key: str
    title: str
    table: str                              # the sub-assembly this step works on
    do: tuple[str, ...]
    check: tuple[str, ...]
    joins: str = ""                         # a sub-assembly that is finished and becomes part of this one
    careful: str = ""                       # stands above the instructions in a box of its own


@dataclass(frozen=True)
class Joint:
    """All screws in the holes of one kind in one part."""

    screw: Screw
    step: str
    torque: float                           # N·m
    locker: bool = True                     # medium threadlocker, the blue kind that a hand tool can undo
    x6: Screw | None = None                 # the screw to use there if the knee has an X6
    group: str = ""                         # moves with this group instead of the holder's
    note: str = ""

    def screw_for(self, assembly) -> Screw:
        return self.x6 if self.x6 and assembly.drives["knee"] == "X6" else self.screw


# Holds for every step; chapter 11 prints it before step 1.
ALWAYS = (
    "Put one small drop of medium (blue) threadlocker on every screw, unless the list says no. Keep it away from "
    "bushings and from plastic.",
    "Tighten screws that lie in a circle crosswise and in two rounds: first to half the torque, then to the full "
    "torque. Then go round once more with the full torque: short screws lose part of their pull while the faces "
    "settle.",
    "Where two metal faces are screwed together, keep them clean and dry: no grease. Their friction carries most of "
    "the load.",
    "A dowel sits tight in one part only. Press it in with a vise, or tap it in lightly, while that part lies alone "
    "on the bench. **Never hammer on anything that is bolted to a drive.** The blows go through its bearings and "
    "gears.",
    "In the other parts the dowels slide in by hand. Put a small drop of the same threadlocker into each of these "
    "holes first, unless the step says that they stay dry. It takes the last bit of play and keeps the dowel from "
    "walking out.",
    "If one of three dowels does not go into the hub of a drive by hand, do not force it and do not drill. Turn the "
    "hub by a third of a turn and try again: its holes repeat. If nothing helps, the third dowel may stay out at the "
    "two hub discs TR-L-206: by calculation two carry the load there, together with the friction of the screws. The "
    "crank TR-L-401 needs all three.",
    "Press a lined bushing in with a vise and smooth jaws, straight and in one go, with a flat piece of metal on it. "
    "Its lining runs dry: no grease, no oil, no glue inside. Try its pin at once: it should go in by hand, turn easily "
    "and not rattle. If it sticks or rattles, press the bushing out again with a bolt that just fits through the bore. "
    "Take the spare one of that size: they differ by a few hundredths of a millimeter.",
)

CLASS = ("**The M6 × 20 screw of this step must have 12.9 on its head.** The box of the motor rig holds M6 × 20 screws "
         "marked 8.8. They look the same and hold two fifths less. This one holds an axle on which the leg hangs.")
LONGER = ("**This is the longer of the two M6 screws, 25 mm, with 12.9 on its head.** The axle at the front has one of "
          "20 mm. Here that one would hold on only half of its thread.")

STEPS = (
    Step("link", "Lower link with its knee pin and the rod", "link",
         do=("Clean the knee pin, a piece of hardened shaft 8 × 40 mm, and its bore in the lower link TR-L-501 with "
             "alcohol. Put strong retaining compound on the middle of the pin and push it in until 11.2 mm stand out "
             "on the closed side of the link: measure it. Let it set for the time on the bottle.",
             "Press a lined bushing 6 × 8 × 10 mm into each eye of the rod TR-L-403. It is shorter than the eye: both "
             "of its ends lie 0.8 mm deep. The piece of hardened shaft 8 × 20 mm, which later sits in the crank, just "
             "fits into the eye. Push the last bit with it and measure.",
             "Push the 6 × 16 mm pin into the end of the link's arm until it meets the bottom, with a drop of "
             "threadlocker. Lay one eye of the rod on it.",
             "Lay the cover TR-L-502 on top: it goes over the knee pin first. Its blind hole is a little larger than "
             "the rod's pin and gets a drop of threadlocker too.",
             "Put in all nine flat-head screws, then tighten them."),
         check=("The cover lies flat on the box all the way round.",
                "The knee pin stands out 11 mm on both sides, ±0.3 mm.",
                "The rod falls by its own weight.")),
    Step("foot", "Foot, ankle springs and sole", "link",
         do=("Press or glue the two lined bushings 6 × 8 × 8 mm into the ears of the foot TR-L-601, flush on both "
             "sides. If they slide in, use a drop of superglue on the outside only. Try the 6 × 32 mm pin in both now: "
             "later two springs are in the way.",
             "Wear eye protection. Lead a thin cable tie through each ankle spring and back along its outside. Pull it "
             "tight with pliers until the spring is 16 mm long (about 60 N, as if you lift 6 kg).",
             "Lay both springs into the trough of the foot, one at each end, the lock of the tie on top.",
             "Put the tongue of the lower link between the two springs. Push the 6 × 32 mm pin through one ear, the "
             "link and the other ear until it is flush with both. Turn the small set screw at the rear edge of the "
             "link against the pin: 0.9 N·m, with a drop of threadlocker.",
             "Cut both cable ties and pull them out.",
             "Pull the sole TR-L-603 over the foot, first over one end and then over the other, like a shoe without "
             "laces."),
         check=("The springs bring the foot back: tilt it 5 degrees and let go. If it stays where it is, the pin sits "
                "too tight in its bushings. Take the foot off again, with eye protection on and a cloth over the "
                "springs, and put in the spare bushing.",
                "The foot swings about 20 degrees each way.",
                "The rim of the sole lies on the foot all the way round.")),
    Step("knee drive", "Knee drive on the outer plate of the upper link", "thigh",
         do=("Press a lined bushing 8 × 10 × 8 mm into the knee bore of the outer plate TR-L-301. On the inner side, "
             "where the pocketed face is, it ends flush with the plate. On the outside it stands out 2 mm.",
             "Lay the drive on the table with its output up. Put the plate over it: one plug of the drive points "
             "to the hip end.",
             "Push in the two 3 × 10 mm dowels by hand, then tighten the six screws."),
         check=("The output hub turns without touching the plate.",
                "The knee pin turns in the bushing by hand.")),
    Step("crank", "Crank on the knee drive", "thigh",
         do=("Clean the journal, a piece of hardened shaft 8 × 20 mm, and its bore in the crank TR-L-401. Glue it in "
             "with strong retaining compound until it meets the bottom: 10 mm stand out.",
             "Press three 3 × 10 mm dowels into the back of the crank until 2.8 mm stand out. Not more: the holes in "
             "the drive are 3 mm deep.",
             "Turn the output by hand until the hub's hole pattern matches the crank: at zero the crank points to "
             "the front side of the link, square to it.",
             "Set the crank on the hub by hand and tighten the four screws. Two holes in the hub stay empty: they lie "
             "under the crank's arm."),
         check=("The crank sits flat: no light between crank and hub.",
                "Seen from the side, the arm of the crank passes 1.5 mm above the plate.")),
    Step("hang rod", "Lower link and rod on the crank", "thigh", joins="link",
         do=("Lay two plastic washers on the outer knee bushing.",
             "Lay the lower link down with its pin in the bushing, and guide the free eye of the rod into the "
             "slot of the crank.",
             "Push the 6 × 20 mm pin through crank and rod by hand until it meets the bottom, with a drop of "
             "threadlocker at its two ends. Keep the bushing in the rod clean."),
         check=("Swung by hand over its whole range, the crank passes the rod without touching it.",)),
    Step("stops", "Stop blocks with their urethane rods", "thigh",
         do=("Put a thin film of thermal paste on both ends of the link frame TR-L-306 and of the block TR-L-304 and "
             "set them into their recesses in the outer plate, as in the picture. TR-L-304 goes to the front of the "
             "knee.",
             f"Cut four pieces of the urethane rod, {M.STOP_L:g} mm long, with a sharp knife. Lay one into each of the "
             "four grooves, its lower end in the round seat of the plate."),
         check=("Frame and block stand on the bottom of their recesses.",
                "The rods stand out of the grooves: " + ", ".join(
                    f"{M.STOP_PROUD[k]:g} mm {where}" for k, where in (
                        ("back", "at the hip, rear side"), ("front", "at the hip, front side"),
                        ("bent", "behind the knee"), ("straight", "in TR-L-304"))) + ", all ±0.2 mm.")),
    Step("close thigh", "Inner plate of the upper link", "thigh",
         do=("Press a lined bushing 8 × 10 × 8 mm into the knee bore of the inner plate TR-L-302, flush with its "
             "pocketed face. Press another one into the bore behind the crank until it stands out 1.2 mm on that face.",
             "Lay the other two plastic washers on the lower link.",
             "Put the inner plate on: journal and knee pin go into their bushings, frame, block and rods into their "
             "recesses.",
             "Push the four long screws through from the outside. **Leave them loose.** Swing the knee over its whole "
             "range a few times: that puts the two plates in line. Then tighten the screws and swing it again.",
             "Push the lower link outboard and inboard and measure the play along the knee pin with a feeler gauge. "
             "0.1 to 0.3 mm is right. If it has more, open the plate again and lay a shim ring 8 × 14 mm of 0.1 or "
             "0.2 mm between the two washers of one side."),
         check=("The knee swings freely from stop to stop without touching a plate.",
                "The knee has 0.1 to 0.3 mm of play along its pin.")),
    Step("guards", "Front guard and knee bumper", "thigh",
         do=("Slide the front guard TR-L-701 in between the two plates from the front: its ears pass left and right of "
             "the rod.",
             "Push two long M3 screws through from the outside. Tighten them only until the plates touch the "
             "plastic.",
             "Pull the bumper TR-L-705 over the free end of the knee drive, its two openings over the connectors. Tie "
             "it down with a cable tie in its groove."),
         check=("The knee swings from stop to stop without touching a guard.",
                "Nothing that turns can be reached with a finger from the front.")),
    Step("roll drive", "Roll drive on the roll plate", "hip",
         do=("Lay the roll plate TR-L-102 on a flat piece of steel with the counterbores up. Press the two 3 × 20 mm "
             "dowels in until they touch the steel. They will carry the stop blocks.",
             "Lay the drive on the table with its output up. Put the plate over it, counterbores up, so that one "
             "connector points to the top.",
             "Push in the two 3 × 10 mm dowels by hand, then tighten the six screws."),
         check=("The output hub turns without touching the plate.",)),
    Step("roll stops", "Two roll stop blocks", "hip",
         do=("Slide each block over its dowel, dry, on the front of the plate, open sides facing each other. "
             "TR-L-104 goes to the bottom, TR-L-105 to the top.",
             "Put in its two flat-head screws from the front.",
             f"Glue a {M.ROLL_ROD_L:g} mm long piece of the urethane rod into each groove with a drop of superglue, "
             "0.5 mm away from the plate."),
         check=(f"The rods stand out: {M.roll_proud('out'):.1f} mm in TR-L-104 and {M.roll_proud('in'):.1f} mm in "
                "TR-L-105, ±0.2 mm.",)),
    Step("spine", "Roll plate on the spine, spine on the stand", "hip",
         do=(f"Press the four 4 × {M.SPINE_PIN_L:g} mm dowels into the two ends of the spine TR-L-101 until they meet "
             "the bottom: 6 mm stand out at the rear end, 5 mm at the front end.",
             "Put the roll plate on the two dowels at the rear end. Tighten the two screws from behind.",
             "Bolt the spine to the stand or the robot with the four M6 screws. Do this now: later the pitch drive "
             "hides their heads."),
         check=("The spine lies flat on the stand.",
                "The roll plate stands square to it.")),
    Step("yoke frame", "Yoke frame", "yoke",
         do=("Screw the stop pad TR-L-209 to the nose of the rear wall TR-L-201 with its two flat-head screws, on the "
             "side that looks into the yoke. Its thick end lies at the tip of the nose and its edges are flush with "
             "the nose.",
             "Put a screw M3 × 6 into the small thread of the drive plate TR-L-203, on the side without counterbores, "
             "finger-tight. It will hold thermistor 2. If you have that one already, put it under the screw now: "
             "later only an L-shaped key gets there.",
             "Press the four 3 × 12 mm dowels into the edges of the drive plate until they meet the bottom. Spread "
             "a thin film of thermal paste on these two edges: the walls cool the drive, and the dowels, not the "
             "friction, carry the load here. Set the rear wall and the front wall TR-L-202 against it and put in "
             "their screws, loose.",
             "Lay the top plate TR-L-205 against the drive plate and the rear wall and put in its screws, loose.",
             "Stand the frame on its flat outer side, where the arm will sit, on a glass plate or a machine table. "
             "Tighten the walls first, then the top plate."),
         check=("The outer edges of rear wall and top plate form one flat face: a straight edge shows no gap over "
                "0.05 mm.",)),
    Step("hang yoke", "Yoke frame on the roll drive", "hip", joins="yoke",
         do=("Turn the output of the roll drive by hand until its hole pattern stands as in the picture.",
             "Push the three 3 × 12 mm dowels through the hub disc TR-L-206 into the hub by hand: they hold the disc.",
             "Move the frame in from the front onto the three dowels: the nose goes between the two rubber rods.",
             "Tighten the six screws through the six holes in the front wall, with a long 2.5 mm key (blade 120 "
             "mm or more)."),
         check=("The yoke swings by hand until the nose meets each rubber rod.",)),
    Step("bulkhead", "Front bulkhead and front stub axle", "hip",
         do=("Press a lined bushing 10 × 12 × 8 mm into the front bulkhead TR-L-103: it stands out 0.5 mm on the "
             "flat side, which looks at the yoke, and 2.5 mm on the other.",
             "Slide the bulkhead over the two dowels of the spine. They stay dry and have a little room. Put in its "
             "two screws, loose.",
             "Push the stub axle, a bearing ring 7 × 10 × 16 mm, from the front through the bushing until it stands in "
             "its seat in the front wall. Put the M6 screw through it and tighten it.",
             "Swing the yoke a few times: the bushing finds its place. Then tighten the two screws."),
         check=("The yoke swings freely from stop to stop. If it binds, loosen the two screws, swing it, and "
                "tighten again.",), careful=CLASS),
    Step("pitch drive", "Pitch drive", "hip",
         do=("Bring the drive in from below, between the yoke and the spine, one connector forward and down, the "
             "other one back and up. Lift it until the hub passes the plate.",
             "Push in the two 3 × 10 mm dowels by hand from outboard, then tighten the six screws.",
             "Press a lined bushing 10 × 12 × 8 mm into the outer arm TR-L-210: it stands out 1 mm on the pocketed "
             "side, which looks inward, and 2 mm outside.",
             "Screw the arm to the outer edges of rear wall and top plate. **Leave its six screws loose** until the "
             "leg hangs."),
         check=("The output hub turns without touching the plate.",
                "The arm can still be pushed to and fro by a few tenths of a millimeter.")),
    Step("hang leg", "Leg on the pitch drive", "hip", joins="thigh",
         do=("Turn the output of the pitch drive until its hole pattern stands as in the picture.",
             "Push the three 3 × 12 mm dowels through the hub disc TR-L-206 into the hub by hand: they hold the disc.",
             "Lift the leg from below between the drive plate and the outer arm, then push it inboard onto the three "
             "dowels.",
             "Push the second stub axle from outside through the bushing of the arm until it stands in its seat in the "
             "outer plate. Turn its M6 screw in by hand. Now the leg hangs on its own.",
             "Put in the six hub screws from outside, through the six holes in the outer plate. The arm hides some of "
             "them: swing the leg 30 degrees forward or backward, and each comes into view below the arm or behind one "
             "of its two holes. Tighten them in two rounds.",
             "Tighten the M6 screw. Its tip now stands out 4 mm between the two plates of the leg: feel for it. Swing "
             "the leg to and fro a few times: the arm finds its place. Then tighten the six screws of the arm, "
             "starting next to the corner."),
         check=("The leg swings by hand from stop to stop, as freely as before the arm was tight.",
                "Pushing the foot sideways gives no knock at the hip.",
                "To take the leg off later, only this M6 screw and the six hub screws come out. If the stub axle does "
                "not follow by hand, a magnet pulls it."), careful=LONGER),
    Step("cable guides", "Cable guide, cable bracket and two small screws", "hip",
         do=("Screw the cable guide TR-L-704 to the top plate of the yoke. Its short end hangs over the inner edge "
             "and points forward.",
             "Screw the cable bracket TR-L-708 to the front bulkhead with its two flat-head screws. Its lid covers the "
             "stub axle.",
             "Put a screw M3 × 6 into the small thread beside the roll drive, on the back of TR-L-102, and beside the "
             "knee drive, on the outside of TR-L-301, finger-tight. Each will hold one thermistor. No other screw has "
             "to be opened for that."),
         check=("The yoke swings from stop to stop and touches neither guide nor bracket.",)),
    Step("covers", "Knee boot", "hip",
         do=("Stick hook-and-loop tape to the two long edges of the boot TR-L-703. Wrap it round the knee, wide end "
             "up, and close it at the back.",
             "Leave a loose fold behind the knee."),
         check=("The knee bends to both stops. The fold moves outward, not between the plates.",)),
    Step("zero", "Try the three zero pins", "hip",
         do=("Do this before the leg is connected to any supply. Later the same pins hold the joints while the "
             "drives are told their zero.",
             "Roll: push a 6 mm pin from behind through the hole beside the roll drive into the rear wall of the "
             "yoke.",
             "Pitch: push the second pin from outboard through both plates of the upper link into the drive plate.",
             "Knee: push the third pin from outboard through the arm of the outer plate below the knee into the "
             "lower link.",
             "Now every joint stands at zero, within about 0.1 degrees. Pull all three pins out again."),
         check=("Each pin slides in by hand, without a hammer, while you swing the joint a little.",
                "Three pins lie on the table. A drive that moves while a pin is in bends the leg or breaks it.")),
    Step("cables", "Lay the harness", "hip",
         do=("**Leave this step out for now.** The harness is made and measured in part F of [chapter "
             "12](12-wire-the-leg.md). Section F4 sends you back here. Read it before you go on.",
             "**Do not push a plug into a drive.** A plug with two wires swapped destroys the drive at once. Every "
             "plug is measured first and goes in during part G of chapter 12, one drive at a time. Until then it "
             "hangs beside its drive.",
             "Put a cover on the connector of each drive that stays empty, because it can carry 48 V: the upper "
             "one of the roll drive, the upper one of the pitch drive and the one of the knee drive that points to "
             "the knee.",
             "Tie the lever connectors JP and JN to the bracket TR-L-708, one above the other, wires leaving "
             "outboard. One cable tie each.",
             f"Cable of the knee drive: {FREE_CABLE['pitch']['X4']:g} mm of free cable from the tie behind its plug "
             "to the outer end of the guide TR-L-704. Then through the guide. Then "
             f"{FREE_CABLE['roll, knee cable']:g} mm of free cable down to the outboard saddle of the bracket. Two "
             "ties at each end of the guide and two at the saddle.",
             f"Cable of the pitch drive: {FREE_CABLE['roll, pitch cable']:g} mm of free cable from the tie "
             "behind its plug, in a bow below the drive, up into the lower saddle of the bracket. Two ties.",
             "Cable of the roll drive: from the lower edge of the bracket along the lower edge of the spine to the "
             "hole in the lower corner of the roll plate, one tie at each end, then to the lower connector of the "
             "drive. It does not move. The CAN lead C24 comes from outside to the same plug. Tie it to the same "
             "corner and bend it no tighter than 60 mm.",
             "Fold what is left of the wires into one flat loop on the front of the bracket and tie it down. Tie "
             "the supply cable to the upper edge of the bracket.",
             "Thermistors: number 1 under the small screw on TR-L-102, number 2 on TR-L-203, number 3 on TR-L-301, "
             "0.8 N·m. An L-shaped key reaches all three. Lead their wires along the cable of the same drive."),
         check=("The free pieces are as long as stated, ±5 mm.",
                "Swing each joint by hand from stop to stop. The three free pieces stay in wide bows, nowhere "
                "tighter than a radius of 25 mm. Nothing gets tight, rubs on an edge or hangs into a gap that "
                "closes.",
                "Three plugs hang free, three connectors have a cover.")),
)

TOOLS = ("hex keys 1.5, 2, 2.5, 3 and 5 mm, the 2.5 mm one also with a blade of 120 mm or more",
         "torque screwdriver 0.8 to 3 N·m", "torque wrench 8 to 10 N·m",
         "vise with smooth jaws, or an arbor press", "light hammer, flat piece of steel to press dowels against",
         "caliper, feeler gauge, straight edge, sharp knife", "flat pliers and side cutters", "eye protection",
         "punch 2.5 mm to push pins out again")

_NUMBER = {s.key: n for n, s in enumerate(STEPS, 1)}


def number(key: str) -> int:
    return _NUMBER[key]


def present(step: int) -> set[int]:
    """The steps whose parts lie on the same table as this one, at this moment: its own sub-assembly and those joined to
    it."""
    table = {STEPS[step - 1].table}
    for s in reversed(STEPS[:step]):
        if s.table in table and s.joins:
            table.add(s.joins)
    return {n for n, s in enumerate(STEPS[:step], 1) if s.table in table}


M3x6, M3x8, M3x12, M3x35, M4x12 = *(Screw("M3", long) for long in (6, 8, 12, 35)), Screw("M4", 12)
F3x8, F3x20 = (Screw("M3", long, "flat") for long in (8, 20))
F4x8, F4x10 = (Screw("M4", long, "flat") for long in (8, 10))
AXLES = {end: Screw(M.AXLE_SCREW, long) for end, long in M.AXLE_SCREW_L.items()}        # through the two stub axles
T3, T4, F3, F4 = 1.4, 3.0, 1.0, 2.0         # N·m in aluminium: socket heads 12.9, flat heads 10.9
T6 = {"outer": 8.0, "front": 6.0}           # their threads are only 5 and 4 mm deep
T_LOCK = 0.9                                # the set screw of the ankle pin
LATER = "finger-tight until the thermistor is under it"

# (part that holds the heads, kind of hole) -> the joint
JOINTS: dict[tuple[str, str], Joint] = {
    ("link cover", "cover"): Joint(F3x8, "link", F3),
    ("outer plate", "housing"): Joint(M3x8, "knee drive", T3, x6=Screw("M3", 10)),
    ("crank", "hub"): Joint(M3x8, "crank", T3, x6=F4x8, note="with an X6 M4 × 8 flat heads, 2 N·m"),
    ("outer plate", "block back"): Joint(M3x35, "close thigh", T3),
    ("outer plate", "block front"): Joint(M3x35, "close thigh", T3),
    ("outer plate", "block bent"): Joint(M3x35, "close thigh", T3),
    ("outer plate", "block straight"): Joint(M3x35, "close thigh", T3),
    ("outer plate", "guards"): Joint(M3x35, "guards", 0.8),
    ("roll plate", "housing"): Joint(M3x8, "roll drive", T3),
    ("roll out stop", "bolt"): Joint(F3x20, "roll stops", F3),
    ("roll in stop", "bolt"): Joint(F3x20, "roll stops", F3),
    ("roll plate", "spine"): Joint(M4x12, "spine", T4),
    ("spine", "interface"): Joint(Screw("M6", 12), "spine", 10.0, False, note="into slot nuts of the stand"),
    ("stop pad", "pad"): Joint(F4x10, "yoke frame", F4),
    ("drive plate", "sensor"): Joint(M3x6, "yoke frame", 0.8, False, note=LATER),
    ("rear wall", "drive plate"): Joint(M3x8, "yoke frame", T3),
    ("rear wall", "top plate"): Joint(M3x8, "yoke frame", T3),
    ("front wall", "drive plate"): Joint(M3x12, "yoke frame", T3),
    ("drive plate", "top plate"): Joint(M3x12, "yoke frame", T3),
    ("outer arm", "top plate"): Joint(M3x12, "pitch drive", T3),
    ("outer arm", "rear wall"): Joint(M3x12, "pitch drive", T3),
    ("rear wall", "hub"): Joint(M3x12, "hang yoke", T3),
    ("front bulkhead", "spine"): Joint(M4x12, "bulkhead", T4),
    ("front axle", "clamp"): Joint(AXLES["front"], "bulkhead", T6["front"]),
    ("drive plate", "housing"): Joint(M3x8, "pitch drive", T3),
    ("outer axle", "clamp"): Joint(AXLES["outer"], "hang leg", T6["outer"]),
    ("inner plate", "hub"): Joint(M3x12, "hang leg", T3),
    ("cable guide", "guide"): Joint(M3x8, "cable guides", 0.8),
    ("cable bracket", "bracket"): Joint(F3x8, "cable guides", 0.8),
    ("roll plate", "sensor"): Joint(M3x6, "cable guides", 0.8, False, note=LATER),
    ("outer plate", "sensor"): Joint(M3x6, "cable guides", 0.8, False, note=LATER),
}
