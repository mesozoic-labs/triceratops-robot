# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Writes the two circuit boards from circuit.yaml. Runs in KiCad 9's own Python, which knows the module pcbnew.

    python3 -m electrical.head.board TR-H-703            boards with the tracks of TR-H-703.tracks
    python3 -m electrical.head.board TR-H-703 --route    lay the thin tracks anew, then keep them (needs a C++ compiler)
    python3 -m electrical.head.board TR-H-703 --keep     keep the tracks of the board file, after a change by hand

circuit.yaml says where each part sits and which areas of copper carry the large currents. The router lays the rest.
"""

from __future__ import annotations

import math
import os
import re
import subprocess
import sys
import tempfile
import uuid
from pathlib import Path

import pcbnew
from pcbnew import FromMM, ToMM, VECTOR2I

from electrical.head.circuit import HERE, Board, Part, load
from electrical.head.kicad_text import Text, dump, every, first, parse, pins
from electrical.head.schematic import identity, open_net

CREDIT = "Triceratops robot by Michael Kudlaty, Mesozoic Labs\nhttps://github.com/mesozoic-labs/triceratops-robot"
ORIGIN = (60.0, 45.0)  # the board's back left corner on the drawing sheet
SIGNAL = (0.2, 0.15)  # width of a thin track, distance between two
# Width of the router's tracks. Where large currents flow in areas of copper, thin tracks do for the small parts
WIDE = {"3V3": 0.3, "ON_5V": 0.8, "VSYS": 0.8, "LIGHT_5V": 0.8, "0V": 0.3, "DATA_5": 0.3, "DATA_12": 0.3,
        "SERVO_5V": 0.3, "SERVO_12V": 0.3, "SWITCHED_12V": 0.3, "COIL_FEED": 0.8, "COIL": 0.8, "FUSED_12V": 0.8}
VIA, POWER_VIA = (0.6, 0.3), (0.8, 0.4)
SCREW = 3.6  # radius without copper around a screw: a washer for M3 is 7 mm wide
ROUTER = Path(os.environ.get("ROUTER", HERE.parent / "pcb/router.cpp"))


def spot(x: float, y: float) -> VECTOR2I:
    return VECTOR2I(FromMM(x + ORIGIN[0]), FromMM(y + ORIGIN[1]))


def settle(node: list, parent: str) -> None:
    """KiCad gives every item a random identity and sorts by it. Here it follows from what the item is, and where: so
    the same data give the same file."""
    seen: dict[str, int] = {}
    for item in node:
        if not isinstance(item, list):
            continue
        own, name = every(item, "uuid"), parent
        if own:
            what = dump([x for x in item if isinstance(x, str) or not re.search(r"\(uuid ", dump(x))])
            seen[what] = seen.get(what, 0) + 1
            name = own[0][1] = Text(uuid.uuid5(uuid.NAMESPACE_URL, f"{parent}/{what}/{seen[what]}"))
        settle(item, name)


def library(name: str) -> tuple[str, str]:
    folder, footprint = name.split(":")
    home = HERE if folder == "head" else Path(os.environ["KICAD9_FOOTPRINT_DIR"])
    return str(home / f"{folder}.pretty"), footprint


class Drawing:
    def __init__(self, board: Board) -> None:
        self.data = board
        self.file = HERE / f"{board.id}.kicad_pcb"
        self.pcb = pcbnew.NewBoard(str(self.file))
        self.nets: dict[str, pcbnew.NETINFO_ITEM] = {}

    # --- parts ---

    def start(self) -> None:
        pcb, data = self.pcb, self.data
        pcb.SetCopperLayerCount(data.layers)
        pcb.GetDesignSettings().SetBoardThickness(FromMM(data.thickness))
        pcb.GetDesignSettings().SetAuxOrigin(spot(0, data.size[1]))  # where the files for the maker start
        title = pcb.GetTitleBlock()
        title.SetTitle(f"{data.id} {data.name}")
        title.SetRevision(str(data.revision))
        title.SetCompany(CREDIT.replace("\n", ", "))
        for inner in range(data.layers - 2):  # no tracks on the layers inside
            pcb.SetLayerType((pcbnew.In1_Cu, pcbnew.In2_Cu)[inner], pcbnew.LT_POWER)
        for net in data.nets:
            self.nets[net] = pcbnew.NETINFO_ITEM(pcb, "/" + net)  # as the diagram calls it
            pcb.Add(self.nets[net])
        width, height = data.size
        edge = pcbnew.PCB_SHAPE(pcb, pcbnew.SHAPE_T_RECT)
        edge.SetStart(spot(0, 0))
        edge.SetEnd(spot(width, height))
        edge.SetLayer(pcbnew.Edge_Cuts)
        edge.SetWidth(FromMM(0.1))
        pcb.Add(edge)
        for part in data.parts.values():
            self.place(part)
        for number, (x, y) in enumerate(data.holes, 1):
            hole = pcbnew.FootprintLoad(*library("MountingHole:MountingHole_3.2mm_M3"))
            hole.SetReference(f"H{number}")
            hole.SetValue("M3")
            for text in (hole.Reference(), hole.Value()):
                text.SetVisible(False)
            hole.SetPosition(spot(x, y))
            hole.SetBoardOnly(True)
            hole.SetExcludedFromBOM(True)
            hole.SetExcludedFromPosFiles(True)
            pcb.Add(hole)

    def net(self, name: str) -> pcbnew.NETINFO_ITEM:
        if name not in self.nets:
            self.nets[name] = pcbnew.NETINFO_ITEM(self.pcb, name)
            self.pcb.Add(self.nets[name])
        return self.nets[name]

    def place(self, part: Part) -> None:
        folder, name = library(part.footprint)
        f = pcbnew.FootprintLoad(folder, name)
        if f is None:
            raise SystemExit(f"{part.ref}: no footprint {part.footprint}")
        f.SetFPID(pcbnew.LIB_ID(part.footprint.split(":")[0], name))
        f.SetReference(part.ref)
        f.SetValue(self.data.value(part))
        f.SetPath(pcbnew.KIID_PATH(f"/{identity(self.data.id, part.ref, 1)[1]}"))  # its place in the diagram
        f.Value().SetVisible(False)
        f.Reference().SetLayer(pcbnew.F_Fab)  # the names stand on the drawing, not on the board
        f.Reference().SetTextSize(VECTOR2I(FromMM(0.7), FromMM(0.7)))
        f.Reference().SetTextThickness(FromMM(0.1))
        f.Reference().SetVisible(not any(isinstance(x, pcbnew.PCB_TEXT) and "REFERENCE" in x.GetText()
                                         for x in f.GraphicalItems()))
        f.SetPosition(spot(part.at[0], part.at[1]))
        f.SetOrientationDegrees(part.at[2])
        for field in ("Part", "LCSC"):
            f.SetField(field, part.buy.get(field.lower(), ""))
            f.GetFieldByName(field).SetVisible(False)
        if "lcsc" not in part.buy:
            f.SetExcludedFromBOM(True)
        known = {contact for unit in pins(part.symbol).values() for contact in unit}
        for pad in f.Pads():
            contact = pad.GetNumber()
            if contact in known:
                net = part.net(contact)
                pad.SetNet(self.nets[net] if net else self.net(open_net(part, contact)))
            if contact in part.shape.get("cooled", ()):
                pad.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)  # it gives its heat to the copper
        self.pcb.Add(f)

    # --- copper areas, stitches, text ---

    def pour(self, last: bool) -> None:
        """The areas of copper, `last` those that only fill the gaps between the tracks."""
        width, height = self.data.size
        whole = [[0.4, 0.4], [width - 0.4, 0.4], [width - 0.4, height - 0.4], [0.4, height - 0.4]]
        for number, area in enumerate(self.data.copper):
            if area.get("last", False) != last:
                continue
            for layer in area["layer"].split():
                zone = pcbnew.ZONE(self.pcb)
                zone.SetLayer(self.pcb.GetLayerID(layer))
                zone.SetNet(self.nets[area["net"]])
                solid = area.get("solid", True)
                zone.SetPadConnection(pcbnew.ZONE_CONNECTION_THT_THERMAL if solid else pcbnew.ZONE_CONNECTION_THERMAL)
                zone.SetLocalClearance(FromMM(area.get("clearance", 0.25)))
                zone.SetMinThickness(FromMM(0.25))
                zone.SetThermalReliefGap(FromMM(0.25))
                zone.SetThermalReliefSpokeWidth(FromMM(0.6))
                zone.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
                zone.SetAssignedPriority(area.get("rank", number))
                outline = zone.Outline()
                outline.NewOutline()
                for x, y in area.get("area", whole):
                    outline.Append(spot(x, y))
                self.pcb.Add(zone)

    def screws(self) -> None:
        """No copper under the heads of the four screws: a scratch there must not make a short."""
        for x, y in self.data.holes:
            zone = pcbnew.ZONE(self.pcb)
            zone.SetIsRuleArea(True)
            layers = pcbnew.LSET()
            for layer in self.pcb.GetEnabledLayers().CuStack():
                layers.AddLayer(layer)
            zone.SetLayerSet(layers)
            zone.SetDoNotAllowTracks(True)
            zone.SetDoNotAllowVias(True)
            zone.SetDoNotAllowCopperPour(True)
            zone.SetDoNotAllowPads(False)
            zone.SetDoNotAllowFootprints(False)
            outline = zone.Outline()
            outline.NewOutline()
            for step in range(32):
                turn = math.tau * step / 32
                outline.Append(spot(x + SCREW * math.cos(turn), y + SCREW * math.sin(turn)))
            self.pcb.Add(zone)

    def stitch(self) -> None:
        for net, places in self.data.vias.items():
            for x, y in places:
                self.via(net, x, y, *POWER_VIA)

    def via(self, net: str, x: float, y: float, size: float, drill: float) -> None:
        via = pcbnew.PCB_VIA(self.pcb)
        via.SetPosition(spot(x, y))
        via.SetWidth(FromMM(size))
        via.SetDrill(FromMM(drill))
        via.SetNet(self.nets[net])
        self.pcb.Add(via)

    def track(self, net: str, layer: str, width: float, x1: float, y1: float, x2: float, y2: float) -> None:
        track = pcbnew.PCB_TRACK(self.pcb)
        track.SetStart(spot(x1, y1))
        track.SetEnd(spot(x2, y2))
        track.SetWidth(FromMM(width))
        track.SetLayer(self.pcb.GetLayerID(layer))
        track.SetNet(self.nets[net])
        self.pcb.Add(track)

    def write(self) -> None:
        for text, x, y, *more in self.data.texts:
            size, angle = (*more, *(1.0, 0)[len(more):])
            self.print(text, x, y, size, angle, "front")
        for f in self.pcb.GetFootprints():  # on the back: the name of everything that has one on the plug or point
            ref = f.GetReference()
            if ref in self.data.names or ref.startswith("TP"):
                box = f.GetBoundingBox(False)
                x, y, angle = self.data.names_at.get(ref) or (
                    ToMM(box.GetCenter().x) - ORIGIN[0], ToMM(box.GetCenter().y) - ORIGIN[1],
                    0 if box.GetWidth() > FromMM(6) else 90)
                self.print(self.data.names.get(ref, ref), x, y, 0.8 if ref.startswith("TP") else 1.0, angle, "back")
        title = f"{self.data.id} {self.data.name}, revision {self.data.revision}"
        self.print(f"{title}\n{CREDIT}", *self.data.credit, 1.0, 0, "back")

    def print(self, text: str, x: float, y: float, size: float, angle: float, side: str) -> None:
        item = pcbnew.PCB_TEXT(self.pcb)
        item.SetText(text)
        item.SetPosition(spot(x, y))
        item.SetTextSize(VECTOR2I(FromMM(size), FromMM(size)))
        item.SetTextThickness(FromMM(max(0.15, 0.15 * size)))
        item.SetTextAngleDegrees(angle)
        item.SetLayer(pcbnew.F_SilkS if side == "front" else pcbnew.B_SilkS)
        item.SetMirrored(side == "back")
        self.pcb.Add(item)

    # --- rules and router ---

    def rules(self) -> None:
        settings = self.pcb.GetDesignSettings()
        settings.m_CopperEdgeClearance = FromMM(0.3)
        settings.m_MinClearance = FromMM(0.13)
        settings.m_TrackMinWidth = FromMM(0.15)
        settings.m_ViasMinSize = FromMM(0.5)
        settings.m_MinThroughDrill = FromMM(0.3)
        settings.m_HoleToHoleMin = FromMM(0.25)
        settings.m_HoleClearance = FromMM(0.2)
        settings.m_MinResolvedSpokes = 1  # a plug's pad has four more on the layer inside
        classes = settings.m_NetSettings
        normal = classes.GetDefaultNetclass()
        normal.SetTrackWidth(FromMM(0.2))
        normal.SetClearance(FromMM(0.15))
        normal.SetViaDiameter(FromMM(VIA[0]))
        normal.SetViaDrill(FromMM(VIA[1]))
        for width in sorted(set(WIDE.values())):
            wide = pcbnew.NETCLASS(f"wide {width}")
            wide.SetTrackWidth(FromMM(width))
            wide.SetClearance(FromMM(0.15))
            wide.SetViaDiameter(FromMM(VIA[0]))
            wide.SetViaDrill(FromMM(VIA[1]))
            classes.SetNetclass(f"wide {width}", wide)
            for net, own in WIDE.items():
                if own == width and net in self.nets:
                    classes.SetNetclassPatternAssignment("/" + net, f"wide {width}")
        classes.RecomputeEffectiveNetclasses()
        self.pcb.SynchronizeNetsAndNetClasses(True)

    def task(self) -> str:
        """The input of the router: what is there already, and how far apart things stay. Its format: see router.cpp."""
        widths = sorted({SIGNAL[0], *WIDE.values()})
        names = sorted(self.data.nets)
        lines = [f"board {self.data.size[0]} {self.data.size[1]} 0.1", *(f"class {w}" for w in widths * 2)]
        lines += [f"gap {i} {j} {SIGNAL[1]}" for i in range(2 * len(widths)) for j in range(i + 1)]
        plane = "In" if self.data.layers > 2 else "F.Cu B.Cu"  # where a net has a whole layer, a via is enough
        inside = {a["net"]: a.get("area") for a in self.data.copper if a["layer"].startswith(plane)}
        width, height = self.data.size
        for net in names:
            corners = inside.get(net, []) or [[0.5, 0.5], [width - 0.5, 0.5], [width - 0.5, height - 0.5],
                                              [0.5, height - 0.5]]
            corners = corners if net in inside else []
            lines.append(f"net {net} {widths.index(WIDE.get(net, SIGNAL[0]))} {int(net == '0V')} {len(corners)} "
                         + " ".join(f"{x} {y}" for x, y in corners))

        def shape(net: str, layers: int, role: int, form: int, *numbers: float) -> None:
            if net not in names:  # a pad without a net: nobody may touch it
                names.append(net)
                lines.append(f"net {net} 0 0 0")
            kind = len(widths) + widths.index(WIDE.get(net, SIGNAL[0]))
            lines.append(f"shape {names.index(net)} {layers} {kind} {role} {form} {len(numbers)} "
                         + " ".join(f"{v:.4f}" for v in numbers))

        def place(p: pcbnew.VECTOR2I) -> tuple[float, float]:
            return ToMM(p.x) - ORIGIN[0], ToMM(p.y) - ORIGIN[1]

        for f in self.pcb.GetFootprints():
            for number, pad in enumerate(f.Pads()):
                box, hole = pad.GetBoundingBox(), pad.GetDrillSizeX() > 0
                if pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:  # the hole for a peg
                    x, y = place(pad.GetPosition())
                    lines.append(f"closed {x:.3f} {y:.3f} {ToMM(pad.GetDrillSizeX()) / 2 + 0.25:.3f}")
                    continue
                if not pad.IsOnCopperLayer():
                    continue
                (x1, y1), (x2, y2) = place(box.GetOrigin()), place(box.GetEnd())
                net = pad.GetNetname().lstrip("/") or f"nothing_{f.GetReference()}_{number}"
                if pad.GetShape() in (pcbnew.PAD_SHAPE_CIRCLE, pcbnew.PAD_SHAPE_OVAL):
                    r = min(x2 - x1, y2 - y1) / 2
                    form = 1, x1 + r, y1 + r, x2 - r, y2 - r, 2 * r
                else:
                    form = 0, x1, y1, x2, y2
                sides = pad.IsOnLayer(pcbnew.F_Cu) + 2 * pad.IsOnLayer(pcbnew.B_Cu)
                shape(net, 3 if hole else sides, 2 if hole else 1, *form)
        for area in self.data.copper:
            if not area.get("last") and area["layer"] in ("F.Cu", "B.Cu"):
                shape(area["net"], 1 if area["layer"] == "F.Cu" else 2, 0, 2, *(v for p in area["area"] for v in p))
        for net, places in self.data.vias.items():
            for x, y in places:
                shape(net, 3, 2, 1, x, y, x, y, POWER_VIA[0])
        lines += [f"closed {x} {y} {SCREW}" for x, y in self.data.holes]
        return "\n".join(lines) + "\n"

    def route(self, passes: int) -> None:
        """Lays the thin tracks with the project's own router, which only knows distances. Look at the result."""
        if not ROUTER.exists():
            raise SystemExit(f"{ROUTER} is missing. Let ROUTER name the project's router")
        with tempfile.TemporaryDirectory() as folder:
            program, given, answer = (Path(folder, name) for name in ("router", "task", "answer"))
            given.write_text(self.task())
            subprocess.run([os.environ.get("CXX", "g++"), "-O2", "-std=c++17", "-o", program, ROUTER], check=True)
            if subprocess.run([program, given, answer, str(passes)]).returncode:
                raise SystemExit("The router found no way for every net. Move parts in circuit.yaml")
            vias = [(net, x, y) for net, places in self.data.vias.items() for x, y in places]
            for line in answer.read_text().splitlines():
                net, layer, *values = line.split()
                numbers = [float(v) for v in values]
                if layer == "via":
                    x, y = numbers
                    # Two holes this close break the drill. One of them is enough, and tracks lead to it
                    near = next((v for v in vias if v[0] == net
                                 and math.hypot(v[1] - x, v[2] - y) < VIA[1] + 0.3), None)
                    if near:
                        for side in ("F.Cu", "B.Cu"):
                            self.track(net, side, SIGNAL[0], x, y, near[1], near[2])
                    else:
                        vias.append((net, x, y))
                        self.via(net, x, y, *VIA)
                    continue
                points = list(zip(numbers[1::2], numbers[2::2]))
                for (x1, y1), (x2, y2) in zip(points, points[1:]):
                    self.track(net, layer, numbers[0], x1, y1, x2, y2)

    @property
    def kept(self) -> Path:
        return HERE / f"{self.data.id}.tracks"

    def keep(self) -> None:
        """Writes the tracks into a file, so that nobody needs the router to make the same board again."""
        own = {(net, round(x, 3), round(y, 3)) for net, places in self.data.vias.items() for x, y in places}
        rows = []
        for t in self.pcb.GetTracks():
            place = lambda p: (round(ToMM(p.x) - ORIGIN[0], 3), round(ToMM(p.y) - ORIGIN[1], 3))
            net = t.GetNetname().lstrip("/")
            if isinstance(t, pcbnew.PCB_VIA):
                x, y = place(t.GetPosition())
                if (net, x, y) not in own:
                    rows.append(f"via {net} {x:g} {y:g} {ToMM(t.GetWidth(pcbnew.F_Cu)):g} {ToMM(t.GetDrill()):g}")
            else:
                (x1, y1), (x2, y2) = place(t.GetStart()), place(t.GetEnd())
                rows.append(f"track {net} {self.pcb.GetLayerName(t.GetLayer())} {ToMM(t.GetWidth()):g} "
                            f"{x1:g} {y1:g} {x2:g} {y2:g}")
        self.kept.write_text("\n".join(sorted(rows)) + "\n")

    def read_tracks(self) -> None:
        for line in self.kept.read_text().splitlines() if self.kept.exists() else ():
            kind, net, *values = line.split()
            if net not in self.nets:
                continue
            if kind == "via":
                self.via(net, *map(float, values))
            else:
                self.track(net, values[0], *map(float, values[1:]))

    def dots(self) -> None:
        """For the drawing that goes with the order: a dot at contact 1 of each part that has a right way round."""
        for f in self.pcb.GetFootprints():
            part = self.data.parts.get(f.GetReference())
            if not part or part.shape.get("either way round"):
                continue
            pad = next(p for p in f.Pads() if p.GetNumber() in ("1", "A1"))
            dot = pcbnew.PCB_SHAPE(self.pcb, pcbnew.SHAPE_T_CIRCLE)
            dot.SetCenter(pad.GetPosition())
            dot.SetEnd(pad.GetPosition() + VECTOR2I(FromMM(0.45), 0))
            dot.SetFilled(True)
            dot.SetWidth(FromMM(0.1))
            dot.SetLayer(pcbnew.Dwgs_User)
            self.pcb.Add(dot)

    def finish(self) -> None:
        """Saves the board, and fills its areas as KiCad itself would: only a loaded board knows all rules."""
        self.pcb.Save(str(self.file))
        tree = parse(self.file.read_text())
        settle(tree, self.data.id)
        self.file.write_text(dump(tree) + "\n")
        self.pcb = pcbnew.LoadBoard(str(self.file))
        pcbnew.ZONE_FILLER(self.pcb).Fill(self.pcb.Zones())
        self.pcb.Save(str(self.file))


def main() -> None:
    names = [a for a in sys.argv[1:] if not a.startswith("-")] or list(load())
    for name in names:
        d = Drawing(load()[name])
        if "--keep" in sys.argv:
            d.pcb = pcbnew.LoadBoard(str(d.file))
            d.keep()
            continue
        d.start()
        d.rules()
        d.screws()
        d.pour(last=False)
        d.stitch()
        if "--route" in sys.argv:
            d.route(60)
            d.keep()
        else:
            d.read_tracks()
        d.pour(last=True)
        d.write()
        d.dots()
        d.finish()
        print(d.file.name, len(d.data.parts), "parts,", len(d.pcb.GetTracks()), "tracks,",
              d.pcb.GetConnectivity().GetUnconnectedCount(True), "open")


if __name__ == "__main__":
    main()
