# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""The stand: a low case of birch plywood on a heavy steel plate, with the port of the neck on its top. TR-H-601 to 610.

The port has the same holes and the same opening as the one of the robot, so the head moves over without a change. In the
case sit, from the front: the voice box, the slack of the cables, the stand board. Stop and start button look up at the
rear end, where the frill never reaches. Mains voltage never enters the stand: the supply lies outside.

Flat parts are drawn as they lie on the machine that cuts them, printed parts where they sit. All flat parts but one are
6 mm thick. 1/4 inch (6.35) fits as well: every slot is made for both.
"""

from __future__ import annotations

import math
from functools import lru_cache

import cadquery as cq

from cad.common import marking

from . import layout as L
from .bought import BOARD_T
from .neck import ALUMINIUM, NYLON, STEEL, port_holes
from .shapes import Part, box, cyl, hull, nut_seat, slab, union

PLYWOOD = "plywood"
T, BUTTON_T = 6.0, 3.0                      # thickness of the flat parts
SLOT = 6.8                                  # slot for a tab of 6 or 6.35 mm
TAB = 20.0                                  # length of a tab
FACE = L.FOOT[2]                            # face of the port
TOP = FACE - 136.0                          # upper face of the base plate: the beak stays 25 mm above it
INNER = 44.0                                # inner face of each cheek
REAR = 84.0
FRONT_TOP, FRONT_LOW = 284.0, 312.0         # x of the front panel's outer face at its upper and lower end
STEP_X = 218.5                              # here the button panel ends and the port plate begins
PORT_FRONT, PORT_CUT = 298.0, 14.0          # the port plate reaches over the front panel, its front corners are cut
LEAN = math.atan2(FRONT_LOW - FRONT_TOP, FACE - T - TOP)

PLATE_X, PLATE_Y, PLATE_R = (72.0, 440.0), 175.0, 45.0
FOOT_IN = 23.0                              # middle of each rubber foot, from both edges

# Corner blocks: one nut for the plate (from below or above), one for the cheek
BLOCK, LEG, WIDE, AXIS, NUT_IN = 22.0, 11.6, 13.0, 16.0, 5.0
BASE_BLOCKS = (103.5, 195.5)                # x. On the left posts for the board stand here
PORT_BLOCKS, BUTTON_BLOCKS = (225.0, 268.0), (151.0,)

# Stand board TR-H-713 stands on its edge on the left, its parts look to the right: plugs of the buttons up, round plug to the rear
BOARD_REAR, BOARD_LOW, BOARD_BACK = 99.5, TOP + 22.0, INNER - 11.0      # x of its rear edge, z of its lower edge, y of its back
BOARD_SIZE, BOARD_IN = (100.0, 70.0), 4.0
ROUND_PLUG = (BOARD_BACK - BOARD_T - 6.5, BOARD_LOW + BOARD_SIZE[1] - 52.0)     # y, z of its axis (height over the board: typical)
LAMP = (BOARD_REAR + 80.0, BOARD_LOW + BOARD_SIZE[1] - 12.0)                    # x, z of the red lamp SERVO POWER on the board

STOP_X, START_X, BUTTON_D = 122.0, 182.0, 22.3

# Voice box behind the front panel
SPEAKER_Z = -76.0                           # height of its middle
SPEAKER = {"flange": 46.0, "hole": 40.0, "deep": 26.0, "flange_t": 3.0}         # maker, thickness of the flange estimated
BOX_REAR, BOX_TOP, BOX_Y, WALL, FOAM = 248.4, -46.0, 43.2, 2.4, 1.0
BOX_SCREWS_Y, BOX_BASE_X, BOX_CHEEK_X = 33.0, 262.0, 284.0
GRILLE_T, GRILLE_Y, GRILLE_V = 3.0, 42.0, (8.0, 97.0)
VOICE_BOARD = (35.0, 86.0)                  # ReSpeaker Lite (maker). It slides into two rails on the box


def front_x(z: float, deep: float = 0.0) -> float:
    """x of the front panel's outer face at a height, or of a plane that lies `deep` behind it."""
    return FRONT_TOP + (FACE - T - z) * math.tan(LEAN) - deep / math.cos(LEAN)


def up_front(z: float) -> float:
    """Way along the front panel from its lower end to a height."""
    return (z - TOP) / math.cos(LEAN)


def on_front(y: float, v: float, out: float = 0.0) -> tuple[float, float, float]:
    """A point of the front panel in the robot's frame: across, up along the panel, outward from its outer face."""
    c, s = math.cos(LEAN), math.sin(LEAN)
    return (FRONT_LOW - v * s + out * c, y, TOP + v * c + out * s)


# --- Flat parts -------------------------------------------------------------------------------------------------------

@lru_cache
def base_plate() -> Part:
    (x0, x1), y = PLATE_X, PLATE_Y
    solid = box((x0, x1), (-y, y), (TOP - T, TOP), r=PLATE_R)
    part = Part("TR-H-601", "Base plate", solid, material=STEEL, process="cut", stock="Plate 6 mm or 1/4 inch", finish="Powder coated, matt black",
                notes=("Its weight keeps the head from tipping: do not make it thinner or smaller", "Deburr all edges"))
    for x in BASE_BLOCKS:
        for s in (1, -1):
            part.clearance((x, s * (INNER - AXIS), TOP - T), "+z", "M5", T, tag="block")
    for s in (1, -1):
        part.clearance((BOX_BASE_X, s * (INNER - AXIS), TOP - T), "+z", "M5", T, tag="voice box")
    return part


@lru_cache
def port_plate() -> Part:
    """The neck stands on it. Holes and opening are the port of robot/expression.yaml."""
    o = L.PORT["opening"]
    x = L.FOOT[0]
    a, b, y = STEP_X + 0.5, PORT_FRONT, INNER + T
    solid = slab("z", [(a, -y), (b - PORT_CUT, -y), (b, PORT_CUT - y), (b, y - PORT_CUT), (b - PORT_CUT, y), (a, y)], FACE - T, FACE)
    solid = solid.edges("|Z").edges(f">X or (not <X)").fillet(5.0)
    solid = solid.cut(box((x - o["along"] / 2, x + o["along"] / 2), (-o["across"] / 2, o["across"] / 2), (FACE - T - 1, FACE + 1), r=o["corner"]))
    part = Part("TR-H-602", "Port plate", solid, material=ALUMINIUM, process="cut", stock="Plate 6 mm or 1/4 inch",
                notes=("Round both edges of the opening: cables run over them",))
    for px, py in port_holes():
        part.tap((px, py, FACE), "-z", "M5", T, through=True, tag="port")
    for bx in PORT_BLOCKS:
        for s in (1, -1):
            part.clearance((bx, s * (INNER - AXIS), FACE), "-z", "M5", T, head="flat", tag="block")
    return part


@lru_cache
def button_panel() -> Part:
    solid = box((REAR, STEP_X), (-INNER - T, INNER + T), (FACE - BUTTON_T, FACE)).edges("|Z").edges("<X").fillet(3.0)
    part = Part("TR-H-606", "Button panel", solid, material=ALUMINIUM, process="cut", stock="Sheet 3 mm or 1/8 inch")
    for x, tag in ((STOP_X, "stop"), (START_X, "start")):
        part.hole((x, 0, FACE), "-z", BUTTON_D, BUTTON_T, through=True, note=f"{tag} button", tag=tag)
    for bx in BUTTON_BLOCKS:
        for s in (1, -1):
            part.clearance((bx, s * (INNER - AXIS), FACE), "-z", "M5", BUTTON_T, head="flat", tag="block")
    return part


FRONT_TABS, REAR_TABS = (12.0, 100.0), (TOP + 34.0, 0.0)        # lower ends of the tabs: along the front panel, and z


@lru_cache
def cheek() -> Part:
    """Lies flat: x as in the robot, y is its height. The same part stands on the left and on the right."""
    outline = [(REAR, TOP), (FRONT_LOW, TOP), (FRONT_TOP, FACE - T), (STEP_X, FACE - T), (STEP_X, FACE - BUTTON_T), (REAR, FACE - BUTTON_T)]
    solid = slab("z", outline, 0, T)
    part = Part("TR-H-603", "Cheek", solid, material=PLYWOOD, process="cut", quantity=2, stock="Birch plywood 6 mm or 1/4 inch",
                finish="Sanded, clear oil", notes=("Grain along the length",))
    gap = 0.4
    for v in FRONT_TABS:
        x, _, z = on_front(0, v + TAB / 2, -T / 2)
        slot = cq.Workplane("XY").rect(SLOT, TAB + gap).extrude(T + 2).rotate((0, 0, 0), (0, 0, 1), math.degrees(LEAN))
        part.take(slot.translate((x, z, -1)))
    for z in REAR_TABS:
        part.take(box((REAR + T / 2 - SLOT / 2, REAR + T / 2 + SLOT / 2), (z - gap / 2, z + TAB + gap / 2), (-1, T + 1)))
    places = [(x, TOP + AXIS) for x in (*BASE_BLOCKS, BOX_CHEEK_X)] + [(x, FACE - T - AXIS) for x in PORT_BLOCKS]
    for x, z in places + [(x, FACE - BUTTON_T - AXIS) for x in BUTTON_BLOCKS]:
        part.clearance((x, z, T), "-z", "M5", T, tag="block")
    part.hole((*LAMP, T), "-z", 6.0, T, through=True, note="to see the red lamp SERVO POWER", tag="lamp")
    return part


@lru_cache
def front_panel() -> Part:
    """Lies flat: x to the left of the robot, y up along the panel, its outer face is z = 0."""
    high = up_front(FACE - T) - 0.5
    low = 6.35 * math.tan(LEAN) + 0.3                       # it leans back: its inner edge stands lower than the outer one
    solid = box((-INNER + 0.2, INNER - 0.2), (low, high), (-T, 0))
    for v in FRONT_TABS:
        solid = solid.union(box((-INNER - T, INNER + T), (v, v + TAB), (-T, 0)))
    part = Part("TR-H-604", "Front panel", solid, material=PLYWOOD, process="cut", stock="Birch plywood 6 mm or 1/4 inch",
                finish="Sanded, clear oil")
    v0 = up_front(SPEAKER_Z)
    part.hole((0, v0, 0), "-z", SPEAKER["hole"] + 2.0, T, through=True, note="loudspeaker", tag="speaker")
    for s in (1, -1):
        part.clearance((s * BOX_SCREWS_Y, v0, 0), "-z", "M5", T, tag="voice box")
    part.take(cq.Workplane("XY").center(0, LISTEN_V).slot2D(56.0, 9.0).extrude(-T - 1))         # what the microphones hear through
    return part


LISTEN_V = 89.0                             # middle of the holes for the microphones, along the front panel


@lru_cache
def rear_panel() -> Part:
    """Lies flat: x to the right of the robot (left, seen from behind), y is the height, its outer face is z = 0."""
    solid = box((-INNER + 0.2, INNER - 0.2), (TOP + 0.3, FACE - BUTTON_T - 0.3), (-T, 0))
    for z in REAR_TABS:
        solid = solid.union(box((-INNER - T, INNER + T), (z, z + TAB), (-T, 0)))
    part = Part("TR-H-605", "Rear panel", solid, material=PLYWOOD, process="cut", stock="Birch plywood 6 mm or 1/4 inch",
                finish="Sanded, clear oil")
    y, z = ROUND_PLUG
    part.hole((-y, z, 0), "-z", 16.0, T, through=True, note="round plug, 12 V", tag="supply")
    part.take(box((-10.0, 10.0), (TOP - 1, TOP + 11.0), (-T - 1, 1)))       # USB cable of the computer, the plug passes
    for x in (-6.0, 6.0):
        part.hole((x, TOP + 18.0, 0), "-z", 4.0, T, through=True, note="cable tie", tag="tie")
    return part


# --- Printed parts ----------------------------------------------------------------------------------------------------

def _block(part: Part) -> None:
    """The two nuts of a corner block. Both slide in from the side, so that none falls out."""
    part.clearance((0, AXIS, 0), "+z", "M5", LEG, tag="plate")
    nut_seat(part, (0, AXIS, NUT_IN), (0, 0, 1), "M5", slot=(1, 0, 0), reach=WIDE / 2 + 1, tag="plate nut")
    part.clearance((0, 0, AXIS), "+y", "M5", LEG, tag="cheek")
    nut_seat(part, (0, NUT_IN, AXIS), (0, 1, 0), "M5", slot=(1, 0, 0), reach=WIDE / 2 + 1, tag="cheek nut")


def _block_solid() -> cq.Workplane:
    half = WIDE / 2
    return slab("x", [(0, 0), (BLOCK, 0), (BLOCK, LEG), (LEG, LEG), (LEG, BLOCK), (0, BLOCK)], -half, half).edges("|X").chamfer(0.6)


@lru_cache
def corner_block() -> Part:
    """x runs along the corner, y goes from the cheek inward, z away from the plate. The same block fits everywhere."""
    part = Part("TR-H-607", "Corner block", _block_solid(), material=NYLON, process="print", quantity=8)
    _block(part)
    return part


@lru_cache
def board_post() -> Part:
    """A corner block with a mast. Two of them carry the stand board."""
    solid = _block_solid()
    low = BOARD_LOW - TOP + BOARD_IN
    holes = (low, low + BOARD_SIZE[1] - 2 * BOARD_IN)
    back = INNER - BOARD_BACK
    solid = solid.union(box((-5.0, 5.0), (0.0, 5.0), (0.0, holes[1] + 5.0), r=1.0, along="y"))
    for z in holes:
        solid = solid.union(cyl("y", 9.4, (0, 0, z), back))
    part = Part("TR-H-610", "Board post", solid, material=NYLON, process="print", quantity=2)
    _block(part)
    for z in holes:
        part.clearance((0, back, z), "-y", "M3", back, tag="board")
        nut_seat(part, (0, back - 5.0, z), (0, -1, 0), "M3", slot=(1, 0, 0), reach=6.0, tag="board nut")
    return part


@lru_cache
def voice_box() -> Part:
    """Closed box behind the loudspeaker. The front panel presses the loudspeaker into the pocket, with foam tape on both
    sides of its flange. It also joins base plate and cheeks at the front, and can move to the robot in one piece."""
    def body(x0: float, deep: float, y: float, z0: float, z1: float) -> cq.Workplane:
        return slab("y", [(x0, z0), (front_x(z0, deep), z0), (front_x(z1, deep), z1), (x0, z1)], -y, y)
    rim = T + FOAM                                                      # the box begins this deep behind the panel's outer face
    seat = T + SPEAKER["flange_t"] + 2 * FOAM - 0.4                     # floor of the pocket: the foam is pressed by 0.4
    v0 = up_front(SPEAKER_Z)
    solid = body(BOX_REAR, rim, BOX_Y, TOP, BOX_TOP)
    solid = solid.cut(body(BOX_REAR + WALL, seat + WALL, BOX_Y - WALL, TOP + WALL, BOX_TOP - WALL))
    # The rim: a frame outside and a frame round the loudspeaker, open between them
    frame = cq.Workplane(cq.Plane(origin=on_front(0, v0, -seat), xDir=(0, 1, 0), normal=(math.cos(LEAN), 0, math.sin(LEAN))))
    half = SPEAKER["flange"] / 2 + 0.4
    pocket = frame.rect(2 * half, 2 * half).extrude(20)
    solid = solid.cut(pocket).cut(frame.circle(SPEAKER["hole"] / 2 + 0.6).extrude(-10))
    for s in (1, -1):                                                   # saves nylon beside the loudspeaker, above and below the screws
        for a, b in ((up_front(TOP) + 3.5, v0 - 7.5), (v0 + 7.5, up_front(BOX_TOP) - 3.5)):
            solid = solid.cut(cq.Workplane(cq.Plane(origin=on_front(s * (half + 2.4 + BOX_Y - 3.0) / 2, (a + b) / 2, -seat), xDir=(0, 1, 0),
                                                    normal=(math.cos(LEAN), 0, math.sin(LEAN))))
                              .rect(BOX_Y - 3.0 - half - 2.4, b - a).extrude(20))
    nx, nz = math.cos(LEAN), math.sin(LEAN)
    for s in (1, -1):                                                   # nuts for front panel, base plate and cheeks
        solid = solid.union(cyl((-nx, 0, -nz), 12.0, on_front(s * BOX_SCREWS_Y, v0, -rim), 11.5))
        y = INNER - AXIS
        solid = solid.union(box((BOX_BASE_X - 6.5, BOX_BASE_X + 6.5), sorted((s * (y - 6.5), s * (BOX_Y - 1))), (TOP, TOP + LEG)))
        solid = solid.union(box((BOX_CHEEK_X - 6.5, BOX_CHEEK_X + 6.5), sorted((s * (INNER - LEG), s * BOX_Y)), (TOP, TOP + AXIS + 6.0)))
    # Rails for the voice board: it slides in from the side
    x0 = BOX_REAR
    wide = VOICE_BOARD[0]
    for a, side in ((x0, 1), (x0 + 2 * 2.2 + wide + 0.6, -1)):
        rail = box(sorted((a, a + side * 2.2)), (-BOX_Y, BOX_Y), (BOX_TOP - 0.5, BOX_TOP + 8.6))
        rail = rail.union(box(sorted((a, a + side * 4.4)), (-BOX_Y, BOX_Y), (BOX_TOP - 0.5, BOX_TOP + 4.0)))
        rail = rail.union(box(sorted((a, a + side * 4.0)), (-BOX_Y, BOX_Y), (BOX_TOP + 6.0, BOX_TOP + 8.6)))
        solid = solid.union(rail)
    part = Part("TR-H-608", "Voice box", solid, material=NYLON, process="print")
    for s in (1, -1):
        y = INNER - AXIS
        part.clearance(on_front(s * BOX_SCREWS_Y, v0, -rim), (-nx, 0, -nz), "M5", 11.5, tag="front")
        nut_seat(part, on_front(s * BOX_SCREWS_Y, v0, -rim - 4.0), (-nx, 0, -nz), "M5", slot=(0, s, 0), reach=12.0, tag="front nut")
        part.clearance((BOX_BASE_X, s * y, TOP), "+z", "M5", LEG, tag="base")
        nut_seat(part, (BOX_BASE_X, s * y, TOP + NUT_IN), (0, 0, 1), "M5", slot=(0, s, 0), reach=17.0, tag="base nut")
        part.clearance((BOX_CHEEK_X, s * BOX_Y, TOP + AXIS), (0, -s, 0), "M5", BOX_Y - INNER + LEG, tag="cheek")
        nut_seat(part, (BOX_CHEEK_X, s * (INNER - NUT_IN), TOP + AXIS), (0, -s, 0), "M5", slot=(0, 0, -1), reach=17.0, tag="cheek nut")
    part.hole((BOX_REAR, 30.0, BOX_TOP - 10.0), "+x", 3.6, WALL, through=True, note="wires of the loudspeaker, sealed with foam", tag="wires")
    return part


@lru_cache
def grille() -> Part:
    """What one sees in front: the loudspeaker behind rows of holes like the edge of a frill, and whose robot this is.

    Lies flat like the front panel: its back is z = 0."""
    (v0, v1), y = GRILLE_V, GRILLE_Y
    solid = box((-y, y), (v0, v1), (0, GRILLE_T), r=8.0).faces(">Z").edges().chamfer(0.8)
    part = Part("TR-H-609", "Grille with name", solid, material=NYLON, process="print", finish="Dyed black")
    m = up_front(SPEAKER_Z)
    for s in (1, -1):
        part.clearance((s * BOX_SCREWS_Y, m, GRILLE_T), "-z", "M5", GRILLE_T, tag="screw")
    holes = [(0.0, 0.0)] + [(r * math.cos(k), r * math.sin(k)) for r, n in ((5.6, 6), (11.2, 12), (16.8, 18))
                            for k in (2 * math.pi * (q + 0.5) / n for q in range(n))]
    rows = [(4.6 * (q - 5), LISTEN_V + dv) for dv in (-2.3, 2.3) for q in range(11)]
    for d, points in ((3.8, [(x, m + v) for x, v in holes]), (2.6, rows)):
        part.take(cq.Workplane("XY").pushPoints(points).circle(d / 2).extrude(GRILLE_T))
    part.solid                                                          # cuts them, before the words are engraved
    size = 2.5
    wide = marking.text_width("github.com/mesozoic-labs", size)
    marking.engrave_credit(part, (-wide / 2, m + 22.6, GRILLE_T), size=size)
    return part
