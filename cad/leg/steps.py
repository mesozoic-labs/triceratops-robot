"""The order of assembly: what to do at each step, and every screwed joint with its screw, torque and threadlocker.

`assembly.py` gives each item the number of its step. `table` says what lies on the bench at that moment: sub-assemblies
are built one after the other and joined later, so a screw only has to be reached past the parts of its own
sub-assembly. Torques are calculated in `strength.py` and have not been tried on a real joint.
"""

from __future__ import annotations

from dataclasses import dataclass

from cad.common.fasteners import Screw

from . import model as M
from .layout import FREE_CABLE, ROD_L

OVER_PINS = ROD_L + M.PIN_D                 # what a caliper reads over the outsides of the rod's two dowels
BETWEEN_ENDS = ROD_L - 2 * M.END["h"]


@dataclass(frozen=True)
class Step:
    key: str
    title: str
    table: str                              # the sub-assembly this step works on
    do: tuple[str, ...]
    check: tuple[str, ...]
    joins: str = ""                         # a sub-assembly that is finished and becomes part of this one


@dataclass(frozen=True)
class Joint:
    """All screws in the holes of one kind in one part."""

    screw: Screw
    step: str
    torque: float                           # N·m
    locker: bool = True                     # medium threadlocker, the blue kind that a hand tool can undo
    drive: str = ""                         # roll, pitch or knee: the drive that decides about `x6`
    x6: Screw | None = None                 # the screw to use there with an X6
    group: str = ""                         # moves with this group instead of the holder's
    note: str = ""

    def screw_for(self, assembly) -> Screw:
        return self.x6 if self.x6 and assembly.drives[self.drive] == "X6" else self.screw


# Holds for every step; chapter 11 prints it before step 1.
ALWAYS = (
    "Put one small drop of medium (blue) threadlocker on every screw that goes into metal, unless the step says "
    "that it stays dry. Keep it away from bearings, from the balls of the rod ends and from plastic.",
    "Tighten screws that lie in a circle crosswise and in two rounds: first to half the torque, then to the full "
    "torque.",
    "Where two metal faces are screwed together, keep them clean and dry: no grease. Their friction carries most of "
    "the load.",
    "A dowel sits tight in one part only. Press it in with a vise, or tap it in lightly, while that part lies alone "
    "on the bench. **Never hammer on anything that is bolted to a drive.** The blows go through its bearings and "
    "gears.",
    "In the other parts the dowels slide in by hand. Put a small drop of the same threadlocker into each of these "
    "holes first, unless the step says that they stay dry. It takes the last bit of play and keeps the dowel from "
    "walking out.",
    "If one dowel of three does not go in by hand, leave it out: by calculation two carry the load. Do not force it "
    "and do not drill.",
    "Press on the outer ring of a bearing when it goes into a plate, and on its inner ring when it goes onto a shaft.",
)

STEPS = (
    Step("foot", "Foot: core, load cell place and carrier plate", "foot",
         do=("Press the plain bushing into the core until it is flush on both sides. A vise with smooth jaws does "
             "it.",
             "Press the two 4 × 8 mm dowels into the lower face of the core until they meet the bottom: 3 mm stand "
             "out.",
             "Lay the dummy disc (or the load cell, button down) into the round pocket.",
             "Put the carrier plate on. The two dowels stay dry here, because the plate has to slide freely on "
             "them.",
             "Push the two flat-head screws through from below. Put two disc springs on each, the hollow sides "
             "facing each other, then the locknut.",
             "Tighten both locknuts until the springs just stop turning by hand, then one eighth of a turn more."),
         check=("The carrier plate does not touch the core: a strip of paper passes between them all the way round.",
                "Pressing on one end of the plate makes it tilt by a hair and come back.")),
    Step("sole", "Pull the sole over the carrier plate", "foot",
         do=("Hook the rim of the sole over one end of the plate, then stretch it over the other end like a phone "
             "case.",),
         check=("The rim lies on the plate all the way round.",
                "The two hollows inside the sole sit over the screw heads.")),
    Step("rod", f"Rod: set the length to {ROD_L:.1f} mm", "link",
         do=("Press the 6 × 20 mm dowel into the ball of the right-hand rod end and the 6 × 16 mm dowel into the "
             "ball of the left-hand one. Use a vise and stop when the dowel stands out equally on both sides.",
             "Screw the right-hand jam nut and rod end onto the end of the stud with the groove, and the left-hand "
             "ones onto the other end.",
             "Both rod ends go on equally far: 10 mm of thread each.",
             f"Turn the stud until a caliper measures {OVER_PINS:.1f} mm over the outsides of the two dowels.",
             "Hold the stud with a wrench and tighten both jam nuts to 5 N·m. Keep both eyes in the same plane."),
         check=(f"{OVER_PINS:.1f} ±0.1 mm over the dowels, which means {ROD_L:.1f} mm between their middles.",
                "The stud reaches at least 9 mm into each rod end: measure the gap between the two ends, it is "
                f"{BETWEEN_ENDS:.0f} ±1 mm.",
                "Both balls turn freely. Put a drop of grease on each.")),
    Step("ankle", "Foot and core on the outer plate of the lower link", "link", joins="foot",
         do=("Lay TR-L-501 on a flat piece of steel, blind pin holes up. Tap the 8 × 16 mm dowel into the ankle "
             "hole until it meets the bottom.",
             "Move the plate onto two strips of wood, so that you reach the screws from below.",
             "Put the foot on the dowel. The cable slot of the core plate points to the back and outboard.",
             "Stand both ankle springs in the seats of the foot. Lay the core TR-L-503 on the plate, its two "
             "notches on the springs.",
             "Push the core toward the ankle against the springs (about 90 N, as if you lift 9 kg) until its "
             "holes line up with those of the plate.",
             "Hold it there and put in all ten flat-head screws from below. Tighten them only when all are in."),
         check=("The core stands out 0.3 mm beyond both long edges of the plate, the same all along. A fingernail "
                "feels it.",
                "The foot swings about 20 degrees each way by hand and comes back to the middle.")),
    Step("close link", "Rod and inner plate of the lower link", "link",
         do=("Take the rod by its left-hand end: that is the one without the groove. Its ball already holds the 6 "
             "× 16 mm dowel.",
             "Put a ball spacer on each side of the ball. Lay the short end of the plate on the piece of steel and "
             "tap the dowel into its blind hole until it meets the bottom.",
             "Lay TR-L-502 on top. Its two blind holes are a little larger than the dowels. Use the knee axle to "
             "line up the two large bores.",
             "Put in all ten flat-head screws, then tighten them."),
         check=("The knee axle slides through both plates by hand.",
                "The rod swings freely and the foot still moves.")),
    Step("knee drive", "Knee drive on the outer plate of the upper link", "thigh",
         do=("Lay the plate on a flat piece of steel with the counterbores up. Press the four 4 × 35 mm dowels "
             "into its four small holes until they touch the steel. They will carry the stop blocks.",
             "Push a 6804 bearing into the knee bore from the same side until it meets the lip.",
             "Lay the drive on the table with its output up. Put the plate over it: one plug of the drive points "
             "to the hip end.",
             "Push in the two 3 × 10 mm dowels by hand, then tighten the six screws."),
         check=("The output hub turns without touching the plate.",
                "No dowel stands out of the side that carries the drive.")),
    Step("crank", "Crank, hub half, on the knee drive", "thigh",
         do=("Press three 4 × 10 mm dowels into the core of the crank half until they meet the bottom.",
             "Press three 3 × 12 mm dowels into its back until 7.4 ±0.1 mm stand out. Measure it: the floor of "
             "these holes is thin and breaks out if you press on.",
             "Turn the output by hand until the hub's hole pattern matches the crank: at zero the crank points to "
             "the front side of the link, square to it.",
             "Slip the hub disc over the three 3 mm dowels. Set the crank half on the hub by hand.",
             "Tighten the four screws. The two holes in the hub that stay empty are where the rod passes."),
         check=("The crank sits flat: no light between crank, disc and hub.",)),
    Step("hang rod", "Lower link, rod and bearing half of the crank", "thigh", joins="link",
         do=("Lay three shims on the outer knee bearing with a little grease between them.",
             "Put a ball spacer on each side of the ball at the right-hand end of the rod. That ball holds the 6 × "
             "20 mm dowel.",
             "Lay the lower link down with its large bore over the shims. Push the rod's dowel into the blind hole "
             "of the crank by hand.",
             "Put the bearing half on the three dowels of the core and on the rod's, by hand. Tighten the M5 screw "
             "in the middle."),
         check=("The rod turns freely on its pin and tilts a little to both sides.",
                "Swung by hand over its whole range, the crank passes the rod without touching it.")),
    Step("stops", "Stop blocks with their urethane plugs", "thigh",
         do=(f"Push a urethane plug, {M.PLUG_L:g} mm long, into each of the three blocks TR-L-303, and the "
             f"{M.PLUG_L_SHORT:g} mm long one into TR-L-304.",
             "Slide the blocks over the four long dowels, dry, open side as in the picture. TR-L-304 goes to the "
             "front of the knee."),
         check=(f"The plug stands out {M.PLUG_PROUD:g} mm in TR-L-303 and {M.PLUG_PROUD_SHORT:g} mm in TR-L-304, "
                "±0.2 mm.",)),
    Step("close thigh", "Inner plate of the upper link", "thigh",
         do=("Push the two other 6804 bearings into the inner plate until they meet their lips.",
             "Lay the other three shims on the lower link with a little grease between them.",
             "Put the inner plate on: the crank's journal goes into the middle bearing. The four long dowels have "
             "room in their holes and stay dry.",
             "Push the four long screws through from the outside. Swing the knee a few times, then tighten them."),
         check=("The crank turns freely in its bearing.",
                "All shims are still centered: look through the bore.")),
    Step("knee axle", "Knee axle", "thigh",
         do=("Push the axle in from the inside, through bearings, shims and lower link, until its collar rests on "
             "the bearing.",
             "Put the large washer and the M8 screw on the other end. Hold the collar with a strap wrench or with "
             "pliers that have soft jaws while you tighten."),
         check=("The knee swings freely and has no play along the axle.",
                "The lower link swings from stop to stop without touching a plate.")),
    Step("guards", "Front guard, rear strip and knee bumper", "thigh",
         do=("Slide the front guard over crank and rod from the front: its ears pass left and right of the rod.",
             "Slide the rear strip in from the back. Its two tubes go between the ears.",
             "Push two long M4 screws through from the outside. Tighten them only until the plates touch the "
             "plastic.",
             "Pull the bumper over the free end of the knee drive: its two large windows leave the connectors "
             "free. Put a cable tie into its groove."),
         check=("The knee swings from stop to stop without touching a guard.",
                "Nothing that turns can be reached with a finger from the front.")),
    Step("roll drive", "Roll drive on the roll plate", "hip",
         do=("Lay the roll plate on a flat piece of steel with the counterbores up. Press the two 4 × 20 mm dowels "
             "in until they touch the steel. They will carry the stop blocks.",
             "Lay the drive on the table with its output up. Put the plate over it, counterbores up, so that one "
             "connector points to the top.",
             "Push in the two 3 × 10 mm dowels by hand, then tighten the six screws."),
         check=("The output hub turns without touching the plate.",)),
    Step("roll stops", "Two roll stop blocks", "hip",
         do=("Slide each block over its dowel, dry, on the front of the plate, open sides facing each other. "
             "TR-L-104 goes to the bottom, TR-L-105 to the top.",
             "Put in its two flat-head screws from the front.",
             f"Glue a {M.ROLL_ROD_L:g} mm long piece of the urethane rod into each recess with a drop of superglue, "
             "0.5 mm away from the plate."),
         check=(f"The rods stand out: {M.roll_proud('out'):.1f} mm in TR-L-104 and {M.roll_proud('in'):.1f} mm in "
                "TR-L-105, ±0.2 mm.",)),
    Step("spine", "Roll plate on the spine, spine on the stand", "hip",
         do=("Press the four 4 × 14 mm dowels into the two ends of the spine until they meet the bottom: 6 mm "
             "stand out.",
             "Put the roll plate on the two dowels at the rear end. Tighten the three screws from behind.",
             "Bolt the spine to the stand or the robot with the four M6 screws. Do this now: later the pitch drive "
             "hides their heads."),
         check=("The spine lies flat on the stand.",
                "The roll plate stands square to it.")),
    Step("yoke frame", "Yoke frame", "yoke",
         do=("Screw the stop pad to the nose of the rear wall with its two flat-head screws, on the side that "
             "looks into the yoke. Its thick end lies at the tip of the nose and its edges are flush with the nose.",
             "Press the four 3 × 12 mm dowels into the edges of the drive plate until they meet the bottom. Set "
             "the rear wall and the front wall against it and put in their screws, loose.",
             "Lay the top plate against the drive plate and the rear wall and put in its screws, loose.",
             "Stand the frame on its flat inner side on a glass plate or a machine table. Tighten the walls first, "
             "then the top plate."),
         check=("The outer edges of rear wall and top plate form one flat face: a straight edge shows no gap over "
                "0.05 mm.",)),
    Step("hang yoke", "Yoke frame on the roll drive", "hip", joins="yoke",
         do=("Turn the output of the roll drive by hand until its hole pattern stands as in the picture.",
             "Push the three 3 × 12 mm dowels through the hub disc into the hub by hand: they hold the disc.",
             "Move the frame in from the front onto the three dowels: the nose goes between the two plugs.",
             "Tighten the six screws through the large hole in the front wall, with a long 2.5 mm key (blade 120 "
             "mm or more)."),
         check=("The yoke swings by hand until the nose meets each plug.",)),
    Step("bulkhead", "Front trunnion and front bulkhead", "hip",
         do=("Push the trunnion into the front wall and tighten its four flat-head screws.",
             "Push a 6804 bearing into the bulkhead from the front, with a drop of bearing adhesive on its outer "
             "ring only.",
             "Slide the bulkhead over the trunnion and over the two dowels of the spine. They stay dry and have a "
             "little room, so that the bearing decides where the bulkhead sits. Swing the yoke a few times, then "
             "tighten the three screws."),
         check=("The yoke swings freely from stop to stop. If it binds, loosen the three screws, swing it, and "
                "tighten again.",)),
    Step("pitch drive", "Pitch drive", "hip",
         do=("Bring the drive in from below, between the yoke and the spine, one connector forward and down, the "
             "other one back and up. Lift it until the hub passes the plate.",
             "Push in the two 3 × 10 mm dowels by hand from outboard, then tighten the six screws."),
         check=("The output hub turns without touching the plate.",)),
    Step("hang leg", "Leg on the pitch drive", "hip", joins="thigh",
         do=("Turn the output of the pitch drive until its hole pattern stands as in the picture.",
             "Push the three 3 × 12 mm dowels through the hub disc into the hub by hand: they hold the disc.",
             "Lift the leg onto the three dowels, its upper end between the yoke's walls. Tighten the six screws "
             "through the large hole in the outer plate."),
         check=("The leg swings by hand from stop to stop.",)),
    Step("outer arm", "Outer trunnion and outer arm", "hip",
         do=("Push the trunnion into the outer plate and tighten its four flat-head screws.",
             "Push a 6804 bearing into the arm from the outside, with a drop of bearing adhesive on its outer ring "
             "only.",
             "Slide the arm over the trunnion and put in its eight screws, loose. Swing the leg to and fro a few "
             "times: the arm finds its place.",
             "Tighten the screws, starting next to the corner."),
         check=("The leg still swings as freely as before.",
                "Pushing the foot sideways gives no knock at the hip.")),
    Step("cable guides", "Cable guide, cable bracket and three small screws", "hip",
         do=("Screw the cable guide TR-L-704 to the top plate of the yoke. Its short end hangs over the inner edge "
             "and points forward.",
             "Screw the cable bracket TR-L-708 to the front bulkhead with its two flat-head screws.",
             "Put a screw M3 × 6 into the small thread beside each drive, finger-tight: on the back of TR-L-102, "
             "on the inner side of TR-L-203 and on the outside of TR-L-301. Each will hold one thermistor. No "
             "other screw has to be opened for that."),
         check=("The yoke swings from stop to stop and touches neither guide nor bracket.",)),
    Step("covers", "Knee boot", "hip",
         do=("Stick hook-and-loop tape to the two long edges of the boot. Wrap it round the knee, wide end up, and "
             "close it at the back.",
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
             f"Cable of the pitch drive: {FREE_CABLE['roll, pitch cable']['X4']:g} mm of free cable from the tie "
             "behind its plug, in a bow below the drive, up into the lower saddle of the bracket. Two ties.",
             "Cable of the roll drive: from the lower edge of the bracket along the lower edge of the spine to the "
             "hole in the lower corner of the roll plate, one tie at each end, then to the lower connector of the "
             "drive. It does not move. The CAN lead C24 comes from outside to the same plug. Tie it to the same "
             "corner and bend it no tighter than 60 mm.",
             "Fold what is left of the wires into one flat loop on the front of the bracket and tie it down. Tie "
             "the supply cable to the upper edge of the bracket.",
             "Thermistors: number 1 under the small screw on TR-L-102, number 2 on TR-L-203, number 3 on TR-L-301, "
             "0.8 N·m. Lead their wires along the cable of the same drive."),
         check=("The free pieces are as long as stated, ±5 mm.",
                "Swing each joint by hand from stop to stop. The three free pieces stay in wide bows, nowhere "
                "tighter than a radius of 25 mm. Nothing gets tight, rubs on an edge or hangs into a gap that "
                "closes.",
                "Three plugs hang free, three connectors have a cover.")),
)

TOOLS = ("hex keys 2, 2.5, 3, 4, 5 and 6 mm, the 2.5 mm one also with a blade of 120 mm or more",
         "torque screwdriver 0.8 to 3 N·m", "torque wrench 5 to 12 N·m", "wrenches 7, 8 and 10 mm",
         "vise with smooth jaws, or an arbor press", "light hammer, flat piece of steel to press dowels against",
         "caliper, straight edge, sharp knife", "strap wrench or pliers with soft jaws",
         "punch 2.5 mm to push dowels out again")

_NUMBER = {s.key: n for n, s in enumerate(STEPS, 1)}


def number(key: str) -> int:
    return _NUMBER[key]


M3x6, M3x8, M3x12, M3x16 = (Screw("M3", long) for long in (6, 8, 12, 16))
F3x8, F4x8, F4x20 = Screw("M3", 8, "flat"), Screw("M4", 8, "flat"), Screw("M4", 20, "flat")
T3, T4, F3, F4 = 1.4, 3.0, 1.0, 2.0         # N·m in aluminium: socket heads 12.9, flat heads 10.9
LATER = "finger-tight until the thermistor is under it"

# (part that holds the heads, kind of hole) -> the joint
JOINTS: dict[tuple[str, str], Joint] = {
    ("sole carrier", "screw"): Joint(F4x20, "foot", 0.0, False, note="locknut: springs just tight, then 1/8 turn"),
    ("outer link plate", "core"): Joint(F4x8, "ankle", F4),
    ("inner link plate", "core"): Joint(F4x8, "close link", F4),
    ("outer plate", "housing"): Joint(M3x8, "knee drive", T3, drive="knee", x6=Screw("M3", 10)),
    ("knee disc", "X6"): Joint(F4x8, "crank", F4),
    ("crank hub half", "hub"): Joint(M3x12, "crank", T3, drive="knee", x6=M3x8),
    ("crank bearing half", "core"): Joint(Screw("M5", 16), "hang rod", 6.0),
    ("outer plate", "block back"): Joint(Screw("M4", 35), "close thigh", T4),
    ("outer plate", "block front"): Joint(Screw("M4", 35), "close thigh", T4),
    ("outer plate", "block bent"): Joint(Screw("M4", 35), "close thigh", T4),
    ("outer plate", "block straight"): Joint(Screw("M4", 35), "close thigh", T4),
    ("knee axle", "clamp"): Joint(Screw("M8", 16), "knee axle", 12.0),
    ("outer plate", "guards"): Joint(Screw("M4", 35), "guards", 1.0),
    ("roll plate", "housing"): Joint(M3x8, "roll drive", T3),
    ("roll out stop", "bolt"): Joint(F4x20, "roll stops", F4),
    ("roll in stop", "bolt"): Joint(F4x20, "roll stops", F4),
    ("roll plate", "spine"): Joint(Screw("M4", 12), "spine", T4),
    ("spine", "interface"): Joint(Screw("M6", 12), "spine", 10.0, False, note="into slot nuts of the stand"),
    ("stop pad", "pad"): Joint(Screw("M4", 10, "flat"), "yoke frame", F4),
    ("rear wall", "drive plate"): Joint(M3x8, "yoke frame", T3),
    ("rear wall", "top plate"): Joint(M3x8, "yoke frame", T3),
    ("front wall", "drive plate"): Joint(M3x12, "yoke frame", T3),
    ("drive plate", "top plate"): Joint(M3x12, "yoke frame", T3),
    ("rear wall", "hub"): Joint(M3x16, "hang yoke", T3),
    ("front trunnion", "flange"): Joint(F3x8, "bulkhead", F3),
    ("front bulkhead", "spine"): Joint(Screw("M4", 12), "bulkhead", T4),
    ("drive plate", "housing"): Joint(M3x8, "pitch drive", T3, drive="pitch", x6=Screw("M3", 10)),
    ("pitch disc", "X6"): Joint(F4x8, "pitch drive", F4),
    ("inner plate", "hub"): Joint(M3x16, "hang leg", T3, drive="pitch", x6=M3x12),
    ("outer trunnion", "flange"): Joint(F3x8, "outer arm", F3),
    ("outer arm", "top plate"): Joint(M3x12, "outer arm", T3),
    ("outer arm", "rear wall"): Joint(M3x12, "outer arm", T3),
    ("cable guide", "guide"): Joint(M3x8, "cable guides", 0.8),
    ("cable bracket", "bracket"): Joint(F3x8, "cable guides", 0.8),
    ("roll plate", "sensor"): Joint(M3x6, "cable guides", 0.8, False, note=LATER),
    ("drive plate", "sensor"): Joint(M3x6, "cable guides", 0.8, False, note=LATER),
    ("outer plate", "sensor"): Joint(M3x6, "cable guides", 0.8, False, note=LATER),
}
