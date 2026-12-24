"""Pictures for docs/expression.md: the poses, the reserved room, one way to fill it, and the port.

    MUJOCO_GL=osmesa python -m cad.body.pictures poses --skin PATH
    xvfb-run -a python -m cad.body.pictures room
    xvfb-run -a python -m cad.body.pictures arrangement
    python -m cad.body.pictures port

PATH is the folder environments/triceratops_horridus/anatomical/assets of github.com/mesozoic-labs/mesozoic-labs. The
skin in it is only for the eye: the robot has no such skin yet. Below it the training model stands in the pose.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from cad.body.posture import ROOT, expression, tightest

E = expression()
OUT = ROOT / "docs" / "images" / "expression"


# --- poses ------------------------------------------------------------------------------------------------------------

# How the camera stands: degrees around the robot (180 is from the front, 90 from its right), degrees above the floor,
# meters away, and the middle of the picture from the chassis origin, along the robot and above the floor.
LOW = ("greeting_bow", "play_bow", "eat_from_hand")             # the close-up goes below, the raised tail is above
VIEWS = {"curious": (160, -7, 1.50, 0.02, 0.30), "greeting_bow": (108, -6, 1.88, -0.12, 0.25),
         "play_bow": (112, -7, 1.88, -0.12, 0.26), "proud": (118, -4, 1.80, -0.05, 0.31),
         "look_up": (108, -5, 1.82, -0.05, 0.30), "shy": (128, -9, 1.70, -0.03, 0.26),
         "lean_in": (170, -6, 1.45, 0.03, 0.29), "paw": (140, -8, 1.62, 0.0, 0.29),
         "startled": (114, -6, 1.80, -0.05, 0.29), "asleep": (122, -12, 1.74, -0.05, 0.25),
         "eat_from_hand": (99, -4, 1.90, -0.12, 0.25),
         "wide_lean": (178, -6, 1.45, 0.03, 0.29)}
TITLES = {"curious": "Curious", "greeting_bow": "Bow", "play_bow": "Play bow", "proud": "Proud", "look_up": "Look up",
          "shy": "Shy", "lean_in": "Lean in", "paw": "Give a paw", "startled": "Startled", "asleep": "Asleep",
          "eat_from_hand": "Eat from a hand", "wide_lean": "Lean, feet wide"}


def poses(skin: Path) -> Path:
    import io

    import mujoco as mj

    from cad.body import model as M
    from cad.common.callouts import _font
    from hardware.triceratops_build.validation60 import hide

    plain = hide.expressive_xml
    hide.source = lambda name: (skin / name).read_bytes()
    hide.expressive_xml = lambda *a, **k: M.xml(plain=lambda *_: plain(*a, **k))

    def floor() -> bytes:               # even gray: keeps the file small and the eye on the robot
        data = io.BytesIO()
        Image.new("RGB", (8, 8), (176, 178, 170)).save(data, format="PNG")
        return data.getvalue()
    hide.sand = floor
    model = hide.costume()
    data = mj.MjData(model)
    look = mj.MjvOption()
    look.geomgroup[5], look.sitegroup[:], look.flags[mj.mjtVisFlag.mjVIS_RANGEFINDER] = 0, 0, 0
    wide, high, words, face = 400, 296, 50, (132, 112)
    big, near = mj.Renderer(model, 2 * high, 2 * wide), mj.Renderer(model, 3 * face[1], 3 * face[0])
    names = list(E["poses"])
    sheet = Image.new("RGB", (4 * wide, math.ceil(len(names) / 4) * (high + words)), "white")
    pen = ImageDraw.Draw(sheet)
    for n, name in enumerate(names):
        pose, (azimuth, elevation, distance, along, above) = E["poses"][name], VIEWS[name]
        posture = M.posture_of(pose)
        if tightest(posture)[1] < 0:
            raise SystemExit(f"{name} is outside the software limits: {tightest(posture)}")
        M.put(model, data, posture, {j: 0 for j in E["joints"]} | pose["joints"])
        camera = mj.MjvCamera()
        camera.lookat[:] = along, 0, above
        camera.azimuth, camera.elevation, camera.distance = azimuth, elevation, distance
        big.update_scene(data, camera, look)
        tile = Image.fromarray(big.render()).resize((wide, high), Image.Resampling.LANCZOS)
        head = data.body("head_yaw")
        turned = head.xmat.reshape(3, 3)
        camera.lookat[:] = head.xpos + turned @ (0.086, 0, 0.012)
        # in front of the face and to its right, whatever the head does
        ahead = math.degrees(math.atan2(turned[1, 0], turned[0, 0]))
        camera.azimuth, camera.elevation, camera.distance = 180 + ahead - 60, -4, 0.38
        near.update_scene(data, camera, look)
        inset = Image.fromarray(near.render()).resize(face, Image.Resampling.LANCZOS)
        x, y = 6, high - face[1] - 6 if name in LOW else 6
        ImageDraw.Draw(tile).rectangle((x - 2, y - 2, x + face[0] + 1, y + face[1] + 1), fill="white")
        tile.paste(inset, (x, y))
        left, top = wide * (n % 4), (high + words) * (n // 4)
        sheet.paste(tile, (left, top))
        pen.text((left + 10, top + high + 3), TITLES[name], font=_font(17, bold=True), fill=(25, 28, 33))
        pen.text((left + 10, top + high + 24), f"“{pose['text']}”", font=_font(15), fill=(70, 76, 86))
    big.close()
    near.close()
    path = OUT / "poses.jpg"
    sheet.save(path, quality=86, optimize=True)
    return path


# --- reserved room ----------------------------------------------------------------------------------------------------

class Net:
    """A manifold3d solid that cad.common.render can draw."""

    def __init__(self, solid) -> None:
        self.mesh = solid.to_mesh()

    def tessellate(self, *_):
        import cadquery as cq
        corners = [cq.Vector(*map(float, p[:3])) for p in self.mesh.vert_properties]
        return corners, [tuple(map(int, t)) for t in self.mesh.tri_verts]


INK = {"neck": "#2f7fd1", "head": "#2f7fd1", "roll": "#2f7fd1", "tail": "#2f7fd1", "cable": "#e08a2e",
       "plugs": "#e08a2e", "slack": "#e08a2e", "voice": "#3c9d5b", "camera": "#3c9d5b", "supply": "#c8553d",
       "back": "#8e5bb5", "stop": "#d2333b"}


def room() -> Path:
    from cad.body import envelopes as V, legs, room as R
    from cad.common.callouts import annotate
    from cad.common.render import render

    items, clear = [], {}

    def add(shape, color: str, opacity: float = 1.0) -> None:
        clear[len(items)] = opacity
        items.append((shape, color))
    for leg, spec in legs.ROBOT["legs"].items():
        add(Net(R.union(R.moved(body, legs.place(leg, group, 0, 0, 0)) for group in legs.GROUPS
                        for _, body in legs.shapes(spec["end"])[group])), "#aeb6be", 0.42)
    add(V.shell(), "#9fb58c", 0.16)
    add(V.name_plate(False).solid.val(), "#d8d0b8")
    for name, shape, kind in [*V.head(), *V.tail()]:
        if kind == "skin":
            add(shape, "#d9a05f" if "horn" in name else "#9fb58c", 0.20)
    for place in V.PLACES:
        add(V.port(place), "#4a5560")
    for name, spec in R.ROOM.items():
        if not name.endswith(("_port", "_opening", "_notch")):
            add(V.block(spec["box"]), INK[name.split("_")[0]], 0.92)
    path = OUT / "room.png"
    pixel = render(items, path, eye=(0.50, 1.25, 0.72), size=(1070, 700), zoom=1.42, opacity=clear)

    def top(name: str, x: float = 0.5, y: float = 1.0, z: float = 1.0) -> tuple[float, ...]:
        return tuple(a + f * (b - a) for (a, b), f in zip(R.ROOM[name]["box"], (x, y, z)))

    def size(name: str) -> str:
        return " × ".join(f"{b - a:g}" for a, b in R.ROOM[name]["box"]) + " mm"
    annotate(path, pixel, [
        (f"Roll servo, new: tilts the head\n{size('roll_drive')}", top("roll_drive"), "left"),
        (f"Controller of the head\n{size('head_board')}", top("head_board"), "left"),
        (f"Neck: bearings, stops, clutches, spring\n{size('neck_column')}", top("neck_column", 0.5, 0.4), "left"),
        ("Neck port: four M5 threads, one plug, one USB cable", top("neck_port", 0.8, 1, 0.5), "left"),
        (f"Camera\n{size('camera')}", top("camera"), "left"),
        (f"Voice: loudspeaker in a closed box, microphones\n{size('voice')}", top("voice", 0.5, 1, 0.4), "left"),
        ("Cables to neck, camera and voice\n24 × 20 mm", top("cable_front", 0.1, 1, 0.5), "right"),
        ("Slack of the neck's cables, one flat turn", top("slack_front", 0.5, 0.5), "right"),
        (f"Stop button\n{size('stop_button')}", top("stop_button"), "right"),
        (f"Free bay on the back port\n{size('back_bay')}", top("back_bay"), "right"),
        (f"Converters, fuses, USB hub\n{size('supply')}", top("supply", 0.6, 1, 0.4), "right"),
        ("Cables to the tail, 24 × 20 mm", top("cable_rear", 0.8), "right"),
        ("Slack of the tail's cables", top("slack_rear", 0.3, 1, 0.3), "right"),
        ("Tail port", top("tail_port", 0.5, 1, 0.3), "right"),
        (f"Foot of the tail\n{size('tail_base')}", top("tail_base", 0.5, 1, 0.5), "right"),
        (f"Tail bearings\n{size('tail_pivot')}", top("tail_pivot", 0.3, 1, 0.6), "right")],
        margin=265, size=19, colours=200)
    return path


# --- arrangement ------------------------------------------------------------------------------------------------------

KINDS = {"servo": "#3c4450", "bearing": "#e8b93c", "clutch": "#c8553d", "magnet": "#c8553d", "stop": "#c8553d",
         "spring": "#3c9d5b", "controller": "#3c9d5b", "converter": "#3c9d5b"}
CARRIES = {"trunk": "#b8c4d0", "neck_pitch": "#8fc0ea", "tail_yaw": "#8fc0ea", "neck_yaw": "#2f7fd1"}      # by joint
SEEN = {"neck": [[180, 440], [-90, 90], [0, 175]], "tail": [[-520, -320], [-60, 60], [-60, 60]]}       # of the skin


def arrangement() -> Path:
    from cad.body import arrangement as A, cable_loop
    from cad.body.room import box
    from cad.common.callouts import annotate
    from cad.common.render import render

    def panel(which: str, extra: list, eye: tuple, zoom: float, left: dict, right: dict) -> Image.Image:
        items, clear, middle = [], {}, {}
        for group, parts in A.placed(which, (0.0,) * len(A.ORDER[which])).items():
            for name, solid in parts.items():
                low, high = np.array(solid.bounding_box()).reshape(2, 3)
                middle[name] = tuple((low + high) / 2)
                kind = "" if "housing" in name else next((c for word, c in KINDS.items() if word in name), "")
                color = kind or CARRIES.get(group, "#e0a15a")
                if name == "skin":
                    solid, color, clear[len(items)] = solid ^ box(SEEN[which]), "#9fb58c", 0.13
                elif name == "foot":
                    clear[len(items)] = 0.45
                items.append((Net(solid), color))
        path = OUT / f"{which}.tmp.png"
        pixel = render(items + extra, path, eye=eye, size=(440, 520), zoom=zoom, opacity=clear)
        notes = [(text, middle.get(at, at), side) for side, found in (("left", left), ("right", right))
                 for text, at in found.items()]
        annotate(path, pixel, notes, margin=180, size=17, title=which.capitalize())
        with Image.open(path) as picture:
            picture = picture.convert("RGB")
        path.unlink()
        return picture

    line = cable_loop.loop((0, 0, 0))[4]
    cable = Net(A.union(A.Solid.batch_hull([A.Solid.sphere(5, 16).translate(p) for p in pair])
                        for pair in zip(line[1:], line[2:])))
    neck = panel("neck", [(cable, "#8e5bb5")], (-0.35, 1.0, 0.55), 1.24, {
        "Servo for tilting": "roll servo", "Servos for jaw and eyelids": "left lid servo",
        "Controller": "head controller", "Servo for turning. It nods with the neck": (354, 14.3, 56),
        "Bearings for nodding": "left pitch bearing", "Axle and bearings for tilting": "front roll bearing"}, {
        "Cable loop, 10 mm thick": tuple(line[24]), "Servo for nodding": "pitch servo",
        "Balance spring": (286, -20, 63), "Bearings for turning": "yaw bearings",
        "Four magnets hold the foot": "magnet 1"})
    tail = panel("tail", [], (-0.75, -1.0, 0.75), 1.2, {
        "Servo for lifting": "pitch servo", "Controller": "tail controller", "Balance spring": "balance spring",
        "The cable goes straight through this block": (-407, 0, 7)}, {
        "Bearings for swinging": "upper yaw bearing", "Servo for swinging, in the foot": "yaw servo",
        "Its link": "yaw link", "Four magnets hold the foot": "magnet 3",
        "Bearings for lifting": (-389, -19, -2)})
    sheet = Image.new("RGB", (neck.width + tail.width, neck.height), "white")
    sheet.paste(neck, (0, 0))
    sheet.paste(tail, (neck.width, 0))
    path = OUT / "arrangement.png"
    sheet.quantize(200, dither=Image.Dither.NONE).save(path, optimize=True)
    return path


# --- port -------------------------------------------------------------------------------------------------------------

def port() -> Path:
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt
    from matplotlib.patches import Circle, FancyBboxPatch, Rectangle

    ports = E["ports"]
    hole, gap = ports["hole"], ports["opening"]
    figure, (plan, pins) = plt.subplots(1, 2, figsize=(12.4, 5.6), dpi=110, width_ratios=(1, 1.12))
    ink, red = "#20242a", "#c8553d"
    plan.add_patch(Rectangle((-40, -40), 80, 80, fc="#dfe4e9", ec=ink, lw=1.4))
    plan.add_patch(FancyBboxPatch((-gap["across"] / 2 + 3, -gap["along"] / 2 + 3), gap["across"] - 6, gap["along"] - 6,
                                  boxstyle="round,pad=3,rounding_size=3", fc="white", ec=ink, lw=1.4))
    for x in (-1, 1):
        for y in (-1, 1):
            at = x * hole["across"] / 2, y * hole["along"] / 2
            plan.add_patch(Circle(at, 2.5, fc="white", ec=ink, lw=1.4))
            plan.plot([at[0] - 5, at[0] + 5], [at[1]] * 2, color=ink, lw=0.6)
            plan.plot([at[0]] * 2, [at[1] - 5, at[1] + 5], color=ink, lw=0.6)

    def size(a, b, text, away):
        plan.annotate("", a, b, arrowprops={"arrowstyle": "<->", "color": ink, "lw": 1})
        level = a[1] == b[1]
        plan.text((a[0] + b[0]) / 2 + (0 if level else away), (a[1] + b[1]) / 2 + (away if level else 0), text,
                  ha="center", va="center", rotation=0 if level else 90, fontsize=12, color=ink)
    a, c = hole["across"] / 2, hole["along"] / 2
    for x in (-a, a):
        plan.plot([x, x], [c + 5, 50], color=ink, lw=0.5)
    for y in (-c, c):
        plan.plot([a + 5, 50], [y, y], color=ink, lw=0.5)
    size((-a, 48), (a, 48), f"{hole['across']:g}", 4)
    size((48, -c), (48, c), f"{hole['along']:g}", 4)
    size((-gap["across"] / 2, -17), (gap["across"] / 2, -17), f"{gap['across']:g}", -4)
    size((-22, -gap["along"] / 2), (-22, gap["along"] / 2), f"{gap['along']:g}", -4)
    plan.text(0, 0, "plug and\nUSB cable", ha="center", va="center", fontsize=11, color="#5a626c")
    deep = f"{hole['thread_depth']:g} to {hole['screw_depth']:g} mm"
    plan.annotate(f"4 × {hole['thread']}, screws reach\n{deep} into the plate", (-a, -c), (-41, -51), fontsize=11.5,
                  color=ink, arrowprops={"arrowstyle": "-", "color": ink, "lw": 0.8})
    plan.set(xlim=(-50, 58), ylim=(-58, 58), aspect="equal", title="The port, seen from the module (mm)")
    groups = {"SERVO_12V": red, "0V_SERVO": red, "ON_5V": "#2f8a57", "0V": "#2f8a57", "ON_12V": "#2f8a57"}
    why = {"SERVO_12V": "everything that moves. Off after a stop", "0V_SERVO": "its return, a wire of its own",
           "ON_5V": "eyes, light, controllers. Stays on", "0V": "return of what stays on",
           "ON_12V": "only at the back port. Stays on", "SPARE_1": "to a header near the Teensy, not connected",
           "SPARE_2": "as SPARE_1", "SPARE_3": "as SPARE_1"}
    seen = set()
    for n, name in ports["connector"]["pins"].items():
        y = 12 - n
        pins.add_patch(Rectangle((0, y + 0.08), 1, 0.84, fc=groups.get(name, "#9aa2ab"), ec="white"))
        pins.text(0.5, y + 0.5, str(n), ha="center", va="center", color="white", fontsize=12, weight="bold")
        pins.text(1.35, y + 0.5, name, va="center", fontsize=12, color=ink, family="DejaVu Sans Mono")
        if name not in seen:
            pins.text(5.1, y + 0.5, why[name], va="center", fontsize=11, color="#4a525c")
        seen.add(name)
    pins.set(xlim=(-0.2, 14.6), ylim=(-0.2, 12.2), title="The plug: the same 12 contacts at neck, tail and back")
    for ax in (plan, pins):
        ax.axis("off")
        ax.title.set(fontsize=14, weight="bold", color=ink)
    figure.tight_layout()
    path = OUT / "port.png"
    figure.savefig(path)
    plt.close(figure)
    Image.open(path).convert("RGB").quantize(64, dither=Image.Dither.NONE).save(path, optimize=True)
    return path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("what", choices=("poses", "room", "arrangement", "port"))
    parser.add_argument("--skin", type=Path)
    a = parser.parse_args()
    if a.what == "poses" and not a.skin:
        parser.error("poses needs --skin")
    OUT.mkdir(parents=True, exist_ok=True)
    path = poses(a.skin) if a.what == "poses" else globals()[a.what]()
    print(f"{path.relative_to(ROOT)}: {Image.open(path).size}, {path.stat().st_size // 1024} kB")


if __name__ == "__main__":
    main()
