# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The whole head put together: neck, frame of the skull, eyes, brows and jaw. And the stand under it.

Groups are named like the joints of robot/expression.yaml: everything in the group `neck_roll` moves with the skull.
`trunk` stands still. The foot plate stays on the port, everything else of the trunk belongs to the base of the neck.
Levers, links and cranks have groups of their own. Where each group is in a pose: layout.where().
"""

from __future__ import annotations

import math
from functools import lru_cache

import cadquery as cq

from cad.common.assembly import Assembly, _overlap, pointing
from cad.common.fasteners import Bought, Screw, washer
from cad.common.part import Part, Vec

from . import bought as b
from . import eyes as e
from . import jaw as j
from . import layout as L
from . import neck as n
from . import skull as k
from . import stand as st
from .layout import CRANK_R, PX, PZ, RZ, place

PRESS = 5.0                     # mm3 that a bearing may press out of the ribs of its seat
GRIP = 0.5                      # thread that a screw needs, in diameters: a thin nut M6 is 0.53 high, a plain one M3 0.8


def turned(at: Vec, x: Vec, z: Vec) -> cq.Location:
    """Puts a thing at `at` with its own x and z axes along these directions."""
    return cq.Plane(origin=tuple(map(float, at)), xDir=tuple(map(float, x)), normal=tuple(map(float, z))).location


def _point(loc: cq.Location, p: Vec) -> Vec:
    return (loc * cq.Location(cq.Vector(*p))).toTuple()[0]


def _way(loc: cq.Location, v: Vec) -> Vec:
    return tuple(q - o for q, o in zip(_point(loc, v), _point(loc, (0, 0, 0))))


def other(loc: cq.Location, own: str) -> cq.Location:
    """The same place on the right side of the head, for a part that is its own mirror image across its axis `own`."""
    def flip(v: Vec) -> Vec:
        return (v[0], -v[1], v[2])
    axes = {name: flip(_way(loc, way)) for name, way in (("x", (1, 0, 0)), ("z", (0, 0, 1)))}
    if own in axes:
        axes[own] = tuple(-q for q in axes[own])
    return turned(flip(_point(loc, (0, 0, 0))), axes["x"], axes["z"])


class Head(Assembly):
    """An assembly that also knows the pockets of its nuts."""

    def nuts(self, holder: str, *, step: int = 0, only: str = "") -> None:
        item = self[holder]
        for q, seat in enumerate(getattr(item.thing, "nuts", ())):
            if not only or seat.tag == only:
                self.add(f"{holder}/{seat.tag}/{q + 1}", b.hex_nut(seat.size), item.loc * seat.loc, group=item.group, step=step)

    def check_overlaps(self, *, allow: float = 0.5, skip: tuple = (), only: frozenset[str] | None = None) -> list[str]:
        """As in cad/common. A tapping screw may cut into its servo, and a bearing presses the ribs of its seat flat."""
        servos = [i.name for i in self.items if i.name.endswith("servo")]
        cutting = [i.name for i in self.items if isinstance(i.thing, b.TappingScrew)]
        pressed = [(i.name, o.name) for i in self.items if isinstance(i.thing, Bought) and "earing" in i.thing.text
                   for o in self.items if isinstance(o.thing, Part) and o.thing.process == "print"]
        found = super().check_overlaps(allow=allow, skip=(*skip, *((s, c) for s in servos for c in cutting), *pressed), only=only)
        for one, two in pressed:
            volume = _overlap(self[one].shape, self[two].shape)
            if volume > PRESS:
                found.append(f"{one} and {two} share {volume:.1f} mm3, more than the ribs of a seat")
        return found

    def screw(self, name: str, screw: Screw, at: Vec, into: Vec, group: str, step: int = 0) -> None:
        self.add(name, screw, pointing(at, into), group=group, step=step)

    def stack(self, name: str, at: Vec, into: Vec, screw: Screw, group: str, step: int = 0, *, springs: tuple[Bought, ...] = (),
              under: Bought | None = None) -> None:
        """A screw with a washer and disc springs under its head. `at` is the face that they stand on."""
        out = tuple(-q for q in cq.Vector(*into).normalized().toTuple())
        side = cq.Vector(0, 0, 1) if abs(out[2]) < 0.9 else cq.Vector(1, 0, 0)
        high = 0.0

        def up() -> Vec:
            return tuple(p + high * q for p, q in zip(at, out))
        for label, thing in (("washer", under), *((f"springs {s.id.split('x')[-1]}", s) for s in springs)):
            if thing:
                self.add(f"{name} {label}", thing, turned(up(), side.toTuple(), out), group=group, step=step)
                high += thing.shape.val().BoundingBox().zlen
        self.screw(f"{name} screw", screw, up(), into, group, step)


# --- Neck -------------------------------------------------------------------------------------------------------------
PITCH_LOC = turned(L.PITCH_SERVO, (0, 0, -1), (0, -1, 0))
YAW_LOC = turned(place(L.YAW_SERVO_X, 0, n.YAW_TOP - 23.0), (1, 0, 0), (0, 0, -1))
ROLL_LOC = turned(k.ROLL_SERVO, (0, 0, -1), (-1, 0, 0))
JAW_LOC = turned(k.JAW_SERVO, (1, 0, 0), (0, 1, 0))


def springs(thin: int, thick: int, pull: float) -> tuple[Bought, ...]:
    return tuple(b.disc_spring(count, t, round(pull, 1)) for count, t in ((thin, L.THIN), (thick, L.THICK)) if count)


def clutch_springs(name: str) -> tuple[Bought, ...]:
    torque, d, thin, thick = L.CLUTCH[name]
    return springs(thin, thick, L.clutch_pull(torque, d))


def brake_springs() -> tuple[Bought, ...]:
    pull, thin, thick = L.BRAKE
    return springs(thin, thick, pull)


def _disc(a: Head, name: str, servo: Bought, loc: cq.Location, group: str, disc_group: str, step: int) -> cq.Location:
    """A servo with its clutch disc. Returns the place of the disc."""
    big = servo.id.startswith("XC430")
    horn = (b.BIG if big else b.SMALL)["horn"]
    a.add(f"{name} servo", servo, loc, group=group, step=step)
    disc = loc * cq.Location(cq.Vector(0, 0, horn))
    # The holes for the small horn stand 45 degrees from those for the big one
    a.add(f"{name} disc", n.clutch_disc(), disc * cq.Location(cq.Vector(), cq.Vector(0, 0, 1), 0 if big else 45), group=disc_group, step=step)
    a.screws(f"{name} disc", "big horn" if big else "small horn", b.TappingScrew("M2.6", 5) if big else b.TappingScrew("M2", 6), step=step)
    return disc


def _drive(a: Head, name: str, servo: Bought, loc: cq.Location, lever: Part, along: Vec, group: str, lever_group: str, step: int) -> None:
    """Servo, clutch disc and the lever that slips on it. `along` is where the lever's own x points at zero."""
    disc = _disc(a, name, servo, loc, group, lever_group, step)
    a.add(f"{name} lever", lever, turned(_point(disc, (0, 0, 0)), along, _way(disc, (0, 0, 1))), group=lever_group, step=step)
    a.nuts(f"{name} lever", step=step)
    clamp = next(f for f in a[f"{name} lever"].features() if f.tag == "clamp")
    a.stack(f"{name} clutch", clamp.at, clamp.into, Screw("M3", 16), lever_group, step, springs=clutch_springs(name))


@lru_cache
def neck() -> Head:
    a = Head("neck")
    m3 = Screw("M3", 10)
    a.add("foot plate", n.foot_plate(), group="port", step=1)
    a.screws("foot plate", "port", b.ButtonScrew("M5", 10), step=1)
    a.add("base", n.base(), group="trunk", step=2)
    a.nuts("base", step=2)
    for q, f in enumerate(n.base().tagged("magnet")):
        a.add(f"magnet {q + 1}", b.magnet(), turned(f.at, (1, 0, 0), (0, 0, 1)), group="trunk", step=2)
        a.screw(f"magnet screw {q + 1}", Screw("M3", 10, head="flat"), f.at, (0, 0, 1), "trunk", 2)
    for s, name in ((1, "left"), (-1, "right")):
        a.add(f"{name} pivot bearing", b.ball_bearing("F686ZZ"), turned((PX, s * (n.ARM_Y[0] - 1.1 + 2.5), PZ), (1, 0, 0), (0, s, 0)),
              group="trunk", step=2)
    _drive(a, "pitch", b.big_servo("XC430-W240-T"), PITCH_LOC, n.clutch_lever(), (0, 0, 1), "trunk", "pitch lever", 3)
    a.screws("base", "servo", b.TappingScrew("M2.6", 5), step=3)
    a.screws("base", "servo below", b.TappingScrew("M2.6", 5), step=3)
    # Balance spring
    a.add("spring hook", n.spring_hook(), group="trunk", step=6)
    a.nuts("spring hook", step=6)
    a.screws("base", "spring", Screw("M4", 35), step=6)
    post = n.cradle().tagged("spring")[0].at
    rear = (n.HOOK_X + n.SPRING_EYE[0], n.SPRING_Y, n.SPRING_EYE[1])
    front = (post[0], n.SPRING_Y, post[2])
    a.add("balance spring", b.tension_spring(math.dist(rear, front)), turned(rear, (0, 1, 0), tuple(q - p for p, q in zip(rear, front))),
          group="balance spring", step=6)
    # Cradle with the yaw axle
    g = "neck_pitch"
    a.add("cradle", n.cradle(), group=g, step=4)
    a.nuts("cradle", step=4)
    a.add("upper yaw bearing", b.ball_bearing("688ZZ"), cq.Location(cq.Vector(*place(0, 0, n.AXLE_TOP - 1.0 - 2.5))), group=g, step=4)
    a.add("lower yaw bearing", b.ball_bearing("688ZZ"), cq.Location(cq.Vector(*place(0, 0, n.AXLE_TOP - n.YAW_AXLE + 2.5))), group=g, step=4)
    for s, name in ((1, "left"), (-1, "right")):
        a.screw(f"{name} pivot screw", b.shoulder_screw(6, 12), (PX, s * n.PIVOT_NUT_Y, PZ), (0, -s, 0), g, 6)
    pin = n.stop_pin()
    a.screw("stop pin", Screw("M5", 20), (pin[0], n.STOP_BOSS[2], pin[1]), (0, -1, 0), "trunk", 6)
    a.screw("spring post", Screw("M4", 20), (post[0], post[1] + 6.4, post[2]), (0, -1, 0), g, 6)
    # Yaw stage
    g = "neck_yaw"
    a.add("yaw plate", n.yaw_plate(), group=g, step=5)
    a.add("yaw shim", b.shim(8, 14, 1.0), cq.Location(cq.Vector(*place(0, 0, n.AXLE_TOP - 1.0))), group=g, step=5)
    a.screw("yaw axle", b.shoulder_screw(8, n.YAW_AXLE), place(0, 0, n.AXLE_TOP), (0, 0, 1), g, 5)
    _drive(a, "yaw", b.small_servo("XC330-M288-T"), YAW_LOC, n.clutch_lever(), (0, 1, 0), g, "yaw lever", 5)
    a.screws("yaw plate", "servo", b.TappingScrew("M2", 12), step=5)
    a.add("tube block", n.tube_block(), group=g, step=5)
    a.nuts("tube block", step=5)
    for q, (x, y, size) in enumerate(n.FOOT_SCREWS):
        a.screw(f"tube block/foot/{q + 1}", Screw(size, 10), place(x, y, n.YAW_TOP + n.YAW_PLATE_T + 5.0), (0, 0, -1), g, 5)
    # Links. Those of the pitch lie beside the servo, those of the yaw under it. The two pins on each lever carry springs:
    # there the friction of the joint is set
    sx, _, sz = L.PITCH_SERVO
    long, short = n.pitch_link(), n.yaw_link()
    reach = long.tagged("bearing")[1].at[0]
    t = n.LINK_T
    for s, name in ((1, "upper"), (-1, "lower")):
        loc = turned((sx, -23.5, sz + s * CRANK_R), ((PX - sx) / reach, 0, (PZ - sz) / reach), (0, -1, 0))
        g = f"{name} pitch link"
        a.add(g, long, loc, group=g, step=6)
        a.add(f"{name} pitch bearing 1", b.ball_bearing("693ZZ"), loc * cq.Location(cq.Vector(0, 0, 2)), group=g, step=6)
        a.add(f"{name} pitch bearing 2", b.ball_bearing("693ZZ"), loc * cq.Location(cq.Vector(reach, 0, 2)), group=g, step=6)
        a.stack(f"{name} pitch brake", (sx, -23.5 - t, sz + s * CRANK_R), (0, 1, 0), Screw("M3", 12), "pitch lever", 6, springs=brake_springs(),
                under=b.big_washer())
        a.screw(f"{name} pitch pin", m3, (PX, -27.5, PZ + s * CRANK_R), (0, 1, 0), "neck_pitch", 6)
    for s, name in ((1, "left"), (-1, "right")):
        loc = turned(place(0, s * CRANK_R, -39.5), (1, 0, 0), (0, 0, -1))
        g = f"{name} yaw link"
        a.add(g, short, loc, group=g, step=5)
        a.add(f"{name} yaw bearing 1", b.ball_bearing("693ZZ"), loc * cq.Location(cq.Vector(0, 0, 2)), group=g, step=5)
        a.add(f"{name} yaw bearing 2", b.ball_bearing("693ZZ"), loc * cq.Location(cq.Vector(L.YAW_SERVO_X, 0, 2)), group=g, step=5)
        a.screw(f"{name} yaw pin", m3, place(0, s * CRANK_R, -43.5), (0, 0, 1), "neck_pitch", 5)
        a.stack(f"{name} yaw brake", place(L.YAW_SERVO_X, s * CRANK_R, -39.5 - t), (0, 0, 1), Screw("M3", 12), "yaw lever", 5, springs=brake_springs(),
                under=b.big_washer())
    return a


# --- Head -------------------------------------------------------------------------------------------------------------

def tilt(a: Head, step: int) -> None:
    """Tube with its bearings, cage, servo and brake of the tilt. It is put together on the core, not on the neck."""
    g = "neck_yaw"
    a.add("roll tube", n.roll_tube(), group=g, step=step)
    for name, x in (("rear", n.COLLAR_X[0] - n.ROLL_W / 2), ("front", n.COLLAR_X[1] + n.ROLL_W / 2)):
        a.add(f"{name} roll bearing", b.ball_bearing("6704-2RS"), turned((PX + x, 0, RZ), (0, 0, 1), (1, 0, 0)), group=g, step=step)
    a.add("cage", n.cage(), group=g, step=step)
    a.nuts("cage", step=step)
    a.screws("cage", "clamp", Screw("M3", 16), step=step)
    _disc(a, "roll", b.small_servo("XC330-M288-T"), ROLL_LOC, "neck_roll", g, step)
    f = n.cage().tagged("clutch")[0]
    a.stack("roll clutch", f.at, f.into, Screw("M3", 16), g, step, springs=clutch_springs("roll"))
    a.screws("core", "roll servo", b.TappingScrew("M2", 12), step=step)
    g = "neck_roll"
    a.add("hub cap", k.hub_cap(), group=g, step=step)
    a.nuts("hub cap", step=step)
    a.screws("core", "cap", Screw("M3", 12), step=step)
    a.add("brake pad", k.brake_pad(), group=g, step=step)
    a.screws("hub cap", "brake", b.GrubScrew("M4", 6), step=step)


def jaw(a: Head, step: int) -> None:
    g = "jaw"
    d = (L.JAW_PIN[0] - L.JAW_SHAFT[0], 0, L.JAW_PIN[1] - L.JAW_SHAFT[1])
    _drive(a, "jaw", b.small_servo("XL330-M288-T"), JAW_LOC, j.lever(), d, "neck_roll", "jaw lever", step)
    a.screws("core", "jaw servo", b.TappingScrew("M2", 12), step=step)
    a.add("jaw frame", j.frame(), group=g, step=step)
    a.nuts("jaw frame", step=step)
    a.screws("jaw frame", "stop", Screw("M4", 10), step=step)
    for f in k.core().tagged("hinge"):
        s = 1 if f.at[1] > 0 else -1
        a.screw(f"{'left' if s > 0 else 'right'} hinge screw", b.shoulder_screw(6, 12), (f.at[0], s * k.HINGE_NUT_Y, f.at[2]), (0, -s, 0),
                "neck_roll", step)
    (px, pz), (lx, lz), y = L.JAW_PIN, L.JAW_LUG, j.LUG_Y[1] + 0.5
    loc = turned((px, y, pz), (lx - px, 0, lz - pz), (0, 1, 0))
    g = "jaw link"
    a.add(g, j.jaw_link(), loc, group=g, step=step)
    reach = math.dist(L.JAW_PIN, L.JAW_LUG)
    for q, x in enumerate((0.0, reach)):
        a.add(f"jaw bearing {q + 1}", b.ball_bearing("693ZZ"), loc * cq.Location(cq.Vector(x, 0, 2)), group=g, step=step)
    a.screw("jaw lever pin", Screw("M3", 10), (px, y + 4.0, pz), (0, -1, 0), "jaw lever", step)
    a.screw("jaw pin", Screw("M3", 10), (lx, y + 4.0, lz), (0, -1, 0), "jaw", step)
    y = sum(k.STRUT_Y) / 2
    one, two = (k.JAW_SPRING[0], y, k.JAW_SPRING[1]), (j.SPRING_AT[0], y, j.SPRING_AT[1])
    a.add("jaw spring", b.jaw_spring(math.dist(one, two)), turned(one, (0, 1, 0), tuple(q - p for p, q in zip(one, two))), group="jaw spring",
          step=step)


def _sides(left: cq.Location, own: str) -> dict[str, cq.Location]:
    return {"left": left, "right": other(left, own)}


RIGHT_EYE = other(e.EYE_LOC, "x") * e.EYE_LOC.inverse       # takes a part that fits both eyes from the left one to the right one


def eyes(a: Head, step: int) -> None:
    u, nn = L.EYE_U, L.EYE_N
    dx, _ = e.servo_way()
    servo = _sides(turned(L.eye(e.FACE_A, 0, 0), L.way(0, *dx), -u), "y")
    t = math.radians(e.GROOVE_AT)
    driver = _sides(turned(L.eye(e.HORN_A, 0, 0), L.way(0, math.sin(t), math.cos(t)), -u), "y")
    eye = _sides(e.EYE_LOC, "x")
    for side in ("left", "right"):
        g, fixed = f"{side}_lid", "neck_roll"
        place_ = cq.Location() if side == "left" else RIGHT_EYE
        a.add(f"{side} eye bracket", e.bracket() if side == "left" else e.bracket_right(), group=fixed, step=step)
        a.nuts(f"{side} eye bracket", step=step)
        a.add(f"{side} lens", b.lens(), eye[side], group=fixed, step=step)
        a.add(f"{side} display", b.display(), eye[side], group=fixed, step=step)
        a.add(f"{side} display ring", e.display_ring(), place_, group=fixed, step=step)
        a.screws(f"{side} display ring", "ring", Screw("M3", 10), step=step)
        a.add(f"{side} lid servo", b.small_servo("XL330-M077-T"), servo[side], group=fixed, step=step)
        a.screws(f"{side} eye bracket", "servo", b.TappingScrew("M2", 12), step=step)
        a.add(f"{side} lid driver", e.lid_driver(), driver[side], group=g, step=step)
        a.screws(f"{side} lid driver", "horn", b.TappingScrew("M2", 6), step=step)
        a.add(f"{side} lid", e.lid(), place_, group=g, step=step)
        a.screws("core", f"{side} eye", Screw("M3", 10), step=step)


def brows(a: Head, step: int) -> None:
    x, y, z = L.BROW_SERVO
    nn, foot = tuple(L.EYE_N), L.eye(*L.BROW_AT, 0)
    kw, fw, cw = math.radians(e.KEY_WAY), math.radians(e.fork_way()), math.radians(L.BROW_CRANK)
    servo = _sides(turned((x, y, z), (1, 0, 0), (0, 0, -1)), "y")
    crank = _sides(turned((x, y, z - b.SMALL["horn"]), (math.cos(cw), math.sin(cw), 0), (0, 0, -1)), "y")
    shaft = _sides(turned(foot, L.way(math.cos(kw), math.sin(kw), 0), nn), "y")
    # The ears of its clamp point away from the eye
    fork = _sides(turned(L.eye(*L.BROW_AT, e.FORK_MID), L.way(math.cos(fw), math.sin(fw), 0), tuple(-q for q in nn)), "z")
    for side in ("left", "right"):
        g, fixed = f"{side}_brow", "neck_roll"
        s = 1 if side == "left" else -1
        off = -(L.BROW_CRANK - 45.0)
        a.add(f"{side} brow servo", b.small_servo("XL330-M288-T", s * off), servo[side], group=fixed, step=step)
        a.screws("core", f"{side} brow", b.TappingScrew("M2", 12), step=step)
        a.add(f"{side} crank", e.brow_crank(), crank[side], group=f"{side} crank", step=step)
        a.screws(f"{side} crank", "horn", b.TappingScrew("M2", 6), step=step)
        a.add(f"{side} brow shaft", e.brow_shaft(), shaft[side], group=g, step=step)
        a.nuts(f"{side} brow shaft", step=step)
        a.add(f"{side} fork", e.brow_fork(), fork[side], group=g, step=step)
        a.nuts(f"{side} fork", step=step)
        f = next(f for f in a[f"{side} fork"].features() if f.tag == "clamp")
        a.stack(f"{side} brow clutch", f.at, f.into, Screw("M3", 12), g, step, springs=clutch_springs("brow"))
        a.add(f"{side} brow", e.brow() if side == "left" else e.brow_right(), group=g, step=step)
        top, into = L.eye(*L.BROW_AT, e.KEY_H[1] + 1.0), L.way(0, 0, -1)
        a.stack(f"{side} ridge", (top[0], s * top[1], top[2]), (into[0], s * into[1], into[2]), Screw("M3", 12), g, step, under=washer("M3"))


@lru_cache
def skull() -> Head:
    """Everything that is put together on the core before the head goes on its neck. The tube of the tilt belongs to it."""
    a = Head("skull")
    a.add("core", k.core(), group="neck_roll", step=11)
    a.nuts("core", step=11)
    tilt(a, 12)
    eyes(a, 13)
    brows(a, 14)
    jaw(a, 15)
    (x0, x1), _, z = k.BOARD_X, k.BOARD_Y, k.BOARD_Z
    a.add("head board", b.head_board(), cq.Location(cq.Vector((x0 + x1) / 2, 0, z)), group="neck_roll", step=16)
    for q, f in enumerate(k.core().tagged("board")):
        a.screw(f"board screw {q + 1}", Screw("M3", 10), (f.at[0], f.at[1], z + b.BOARD_T), (0, 0, -1), "neck_roll", 16)
    return a


@lru_cache
def head() -> Head:
    """Neck and skull. One screw in the tube block joins them."""
    a = Head("head")
    a.items = [*neck().items, *skull().items]
    a.screws("tube block", "clamp", Screw("M4", 20), step=17)
    return a


# --- Stand ------------------------------------------------------------------------------------------------------------

@lru_cache
def stand() -> Head:
    """Steps 21 to 26. Its groups: `stand` for all that stands still."""
    a = Head("stand")
    g, m5, ring = "stand", Screw("M5", 20), washer("M5")
    out = st.INNER + st.T
    a.add("base plate", st.base_plate(), group=g, step=21)
    (x0, x1), y, inside = st.PLATE_X, st.PLATE_Y, st.FOOT_IN
    for q, (x, y_) in enumerate(((x, s * (y - inside)) for x in (x0 + inside, x1 - inside) for s in (1, -1))):
        a.add(f"rubber foot {q + 1}", b.rubber_foot(), cq.Location(cq.Vector(x, y_, st.TOP - st.T)), group=g, step=21)

    def block(name: str, x: float, s: int, z: float, up: int, step: int, thing: Part) -> None:
        a.add(name, thing, turned((x, s * st.INNER, z), (-s * up, 0, 0), (0, 0, up)), group=g, step=step)
        a.nuts(name, step=step)
    for q, x in enumerate(st.BASE_BLOCKS):
        block(f"board post {q + 1}", x, 1, st.TOP, 1, 21, st.board_post())
        block(f"base block {q + 1}", x, -1, st.TOP, 1, 21, st.corner_block())
    a.screws("base plate", "block", m5, step=21)
    # Stand board: its left edge looks up, its parts look to the right
    middle = (st.BOARD_REAR + 50.0, st.BOARD_BACK, st.BOARD_LOW + 35.0)
    a.add("stand board", b.stand_board(), turned(middle, (1, 0, 0), (0, -1, 0)), group=g, step=22)
    for q in range(2):
        for n_, f in enumerate(h for h in a[f"board post {q + 1}"].features() if h.tag == "board"):
            a.screw(f"stand board screw {2 * q + n_ + 1}", Screw("M3", 10), (f.at[0], f.at[1] - st.BOARD_T, f.at[2]), (0, 1, 0), g, 22)
    a.add("USB hub", b.usb_hub(), cq.Location(cq.Vector(150.0, 0, st.TOP)), group=g, step=22)
    # Voice box with the front
    slope = (math.cos(st.LEAN), 0.0, math.sin(st.LEAN))
    front = turned((st.FRONT_LOW, 0, st.TOP), (0, 1, 0), slope)
    a.add("voice box", st.voice_box(), group=g, step=23)
    a.nuts("voice box", step=23)
    a.add("voice board", b.voice_board(), cq.Location(cq.Vector(st.BOX_REAR + 2.2 + 0.3 + 17.5, 0, st.BOX_TOP + 4.2)), group=g, step=23)
    v0 = st.up_front(st.SPEAKER_Z)
    a.add("loudspeaker", b.loudspeaker(), front * cq.Location(cq.Vector(0, v0, -st.T - st.FOAM + 0.2)), group=g, step=23)
    a.add("front panel", st.front_panel(), front, group=g, step=23)
    a.add("grille", st.grille(), front, group=g, step=23)
    into = tuple(-q for q in slope)
    for s, side in ((1, "left"), (-1, "right")):
        a.stack(f"{side} front", st.on_front(s * st.BOX_SCREWS_Y, v0, st.GRILLE_T), into, m5, g, 23, under=ring)
    a.screws("base plate", "voice box", m5, step=23)
    a.add("rear panel", st.rear_panel(), turned((st.REAR, 0, 0), (0, -1, 0), (-1, 0, 0)), group=g, step=24)
    # Top: two plates with a block under each screw
    tops = [("port block", x, st.FACE - st.T) for x in st.PORT_BLOCKS] + [("button block", x, st.FACE - st.BUTTON_T) for x in st.BUTTON_BLOCKS]
    for name, x, z in tops:
        for s, side in ((1, "left"), (-1, "right")):
            block(f"{side} {name} {x:g}", x, s, z, -1, 25, st.corner_block())
    a.add("port plate", st.port_plate(), group=g, step=25)
    a.add("button panel", st.button_panel(), group=g, step=25)
    a.add("stop button", b.stop_button(), cq.Location(cq.Vector(st.STOP_X, 0, st.FACE)), group=g, step=25)
    a.add("start button", b.start_button(), cq.Location(cq.Vector(st.START_X, 0, st.FACE)), group=g, step=25)
    for holder in ("port plate", "button panel"):
        a.screws(holder, "block", Screw("M5", 20, head="flat"), step=25)
    for s, side in ((1, "left"), (-1, "right")):
        name = f"{side} cheek"
        a.add(name, st.cheek(), turned((0, out if s > 0 else -st.INNER, 0), (1, 0, 0), (0, -1, 0)), group=g, step=26)
        for q, f in enumerate(st.cheek().tagged("block")):
            a.stack(f"{name} {q + 1}", (f.at[0], s * out, f.at[1]), (0, -s, 0), m5, g, 26, under=ring)
    return a


@lru_cache
def unit() -> Head:
    """The head on its stand."""
    a = Head("unit")
    a.items = [*head().items, *stand().items]
    return a


@lru_cache
def neck_on_stand() -> Head:
    """The neck with the part of the stand that its four port screws need."""
    a = Head("neck")
    a.items = [*neck().items, stand()["port plate"]]
    return a
