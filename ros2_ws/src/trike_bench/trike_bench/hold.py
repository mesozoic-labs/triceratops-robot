"""hold: how much torque does the motor hold for good at standstill? Setup A, one to one and a half hours."""

from __future__ import annotations

import math

import numpy as np

from . import rig
from .arm import arm, lever_options, torque_of
from .board import Trouble
from .book import Book
from .disc import need_full
from .log import Run, older
from .person import between
from .robot import RIG, TEMPERATURE
from .session import Session, limits, smooth, torque

START = {"X4": 7.0, "X6": 10.0}     # N·m. Not the maker's figure: see cad/rig/README.md, Holding torque
END_AT = TEMPERATURE["limit"] - 3.0     # °C, before the board stops the motor by itself
POSITIONS = {"built": "as it was built", "out": "one turn farther out", "in": "one turn farther in"}
RISE = RIG["needed"]["motor_rise"]


def options(parser) -> None:
    lever_options(parser)
    parser.add_argument("--torque", type=between(1, 50), help="N·m. Without it 7 for an X4 and 10 for an X6")
    parser.add_argument("--minutes", type=between(1, 600), default=150.0, help="the longest time (150)")
    parser.add_argument("--window", type=between(0.05, 60), default=10.0, help="it is over when the motor gets less "
                        "than 1 K warmer in this many minutes (10). Shorter only on a virtual board that heats faster")


class Heat:
    """Looks at the temperatures once a second."""

    def __init__(self, s: Session, window: float) -> None:
        self.s, self.window = s, window
        self.rows: list[tuple[float, float, float, float]] = []     # s, motor, plate, room
        self.begin = self.next = self.told = s.board.port.now()
        self.gathered: list[tuple[float, float, float]] = []
        self.end = ""

    def slope(self) -> float:
        """K in the window, from a straight line through it: the motor's own sensor counts whole degrees."""
        late = np.array([r for r in self.rows if r[0] > self.rows[-1][0] - self.window])
        return float(np.polyfit(late[:, 0], late[:, 1] - late[:, 3], 1)[0]) * self.window

    def __call__(self) -> bool:
        status, now = self.s.board.status, self.s.board.port.now()
        self.gathered.append((float(status.slots[0].temperature), status.case_temperature[1],
                              status.case_temperature[2]))
        if now < self.next:
            return False
        self.next = now + self.window / 100.0
        self.rows.append((now - self.begin, *np.mean(self.gathered, axis=0)))
        self.gathered.clear()
        t, motor, plate, room = self.rows[-1]
        long_enough = t > 1.5 * self.window
        slope = self.slope() if len(self.rows) > 10 else math.nan
        if now - self.told > self.window / 5.0:
            self.told = now
            self.s.person.tell(f"{t / 60:5.1f} min: motor {motor:.0f} °C, plate {plate:.0f} °C, room {room:.1f} °C, "
                               f"{slope:+.1f} K in the last {self.window / 60:.0f} minutes")
        if motor >= END_AT:
            self.end = "too hot"
        elif long_enough and abs(slope) < 1.0:         # still warm from the run before, it may also get colder
            self.end = "settled"
        return bool(self.end)


def measure(s: Session, o) -> None:
    rig.begin(s, "A")
    need_full(s)
    kind = rig.model(s)
    value = o.torque or START[kind]
    most, _ = limits(s.motor, True)
    if not 0.5 < value <= most:
        raise Trouble(f"The rig takes up to {most:g} N·m.")
    cell = arm(s, o.hole)
    place = s.person.choose("How does the upper rod end sit? built: as in chapter 4, out: one full turn farther out, "
                            "in: one full turn farther in", list(POSITIONS))
    idle = s.person.number("What does the supply show now, in amperes?", 0.0, 10.0)
    s.person.confirm(f"The motor presses with {value:g} N·m on the locked arm until it gets no warmer: 60 to 90 "
                     f"minutes. It stops by itself at {END_AT:.0f} °C. Stay near it. Its housing and plate get hot.")
    drive = s.book.drive(s.serial)
    s.record("A", every=50, **cell.settings(), torque=value, position=place, window_minutes=o.window, idle_A=idle,
             rotor_inertia=drive.get("rotor_inertia", {}).get("value"),
             friction=drive.get("torque_per_amp", {}).get("friction", 0.0))
    with s.armed():
        rig.push(s, cell)
        s.move(1.0, lambda t: torque(smooth(t, 0.0, value, 1.0)))
        heat = Heat(s, 60.0 * o.window)
        s.mark("HOLD")
        s.move(60.0 * o.minutes, lambda t: torque(value), until=heat)
        s.mark("HOLD_END", heat.end or "time is over")
        if heat.end == "settled":
            amps = s.person.number("The motor gets no warmer. What does the supply show now, in amperes?", 0.0, 15.0)
            volts = s.board.status.bus_voltage
            s.mark("SUPPLY", f"watts={volts * (amps - idle):.3f}")
        s.move(0.5, lambda t: torque(smooth(t, value, 0.0, 0.5)))
    if heat.end == "too hot":
        s.person.tell(f"The motor reached {END_AT:.0f} °C. Let everything cool down for an hour. Then start again with "
                      f"--torque {value - 1.5:g}")


def analyze(run: Run) -> dict:
    k = run.about["settings"]
    held = run.marks("HOLD")
    ended = run.marks("HOLD_END")
    if not held or not ended:
        return {"good": False, "why": ["the motor stopped before the end"]}
    if ended[-1][1] != "settled":
        return {"good": False, "why": [f"it did not settle: {ended[-1][1]}"], "torque": k["torque"]}
    t = (run["t_us"] - held[-1][0]) * 1e-6
    last = (t > 0) & (run["t_us"] <= ended[-1][0])
    late = last & (run["t_us"] > ended[-1][0] - 0.3 * 60e6 * k["window_minutes"])
    held_torque = abs(float(torque_of(run, run["load_cell_mV_per_V"][late]).mean()))
    motor, plate, room = (float(run[c][late].mean()) for c in ("drive_temp_C", "plate_C", "room_C"))
    rise = motor - room
    factor = math.sqrt(RISE / rise) * (0.97 if RISE - rise > 20.0 else 1.0)
    why = []
    if rise < 15.0:
        why.append(f"the motor got only {rise:.0f} K warmer. That says too little about 71 K: take more torque")
    # The gear's friction may hold a part of the torque back while nothing turns
    if abs(held_torque - k["torque"]) > 0.1 * k["torque"] + k["friction"]:
        why.append(f"the load cell felt {held_torque:.2f} N·m where {k['torque']:g} were asked for")
    result = {"good": not why, "why": why, "position": k["position"], "torque": held_torque, "motor_C": motor,
              "plate_C": plate, "room_C": room, "rise_K": rise, "for_good": held_torque * factor,
              "minutes": float(t[last][-1] / 60.0), "current_A": abs(float(run["current_A"][late].mean()))}
    supply = [float(d.split("=")[1]) for _, d in run.marks("SUPPLY")]
    if supply and supply[-1] > 1.0:
        result |= {"watts": supply[-1], "winding_to_plate_K_per_W": (motor - plate) / supply[-1],
                   "mount_to_air_W_per_K": supply[-1] / (plate - room)}
    return result


def three_positions(result: dict, run: Run) -> dict:
    """The rotor's angle decides how unevenly the windings get warm. The hottest of three positions counts."""
    if not result["good"]:
        return result
    same = [r for r in older(run.folder.parent, "hold", [run.about.get("made_on")], run.about["drive"]["serial"])
            if r.folder != run.folder]
    found = {r.result["position"]: r.result["for_good"] for r in same if r.result.get("good")}
    found[result["position"]] = result["for_good"]
    worst = min(found.values())
    return result | {"positions": found, "missing": [p for p in POSITIONS if p not in found], "worst_for_good": worst,
                     "verdict": verdict(run.about["drive"]["model"], worst, run.about["settings"]["rotor_inertia"])}


def verdict(kind: str, value: float, inertia: float | None) -> str:
    """The row of the table in cad/rig/README.md, 'What the answers decide'."""
    needed = RIG["needed"]
    if kind == "X6":
        knee, front = needed["X6_at_hind_knee"], needed["light_rotor"]["front_knee"]
        return (f"An X6 needs {front['cool']} N·m at a front knee ({front['least']} at the very least) and "
                f"{knee['cool']} at a hind knee ({knee['least']}): "
                + ("enough for both." if value >= knee["cool"] else "enough for the front, close at the hind knee."
                   if value >= knee["least"] else "enough for the front knees only." if value >= front["least"]
                   else "NOT ENOUGH even for a front knee."))
    lines = []
    for name, rotor in (("light", needed["light_rotor"]), ("heavy", needed["heavy_rotor"])):
        if inertia is not None and (inertia > needed["light_rotor"]["inertia"]) != (name == "heavy"):
            continue
        knee, hip = rotor["hind_knee"], rotor["hind_hip_pitch"]
        row = ("X4 on all six joints, as planned" if value >= knee["cool"] else
               "X4 on all six, but the robot has to rest in between, or weigh less" if value >= knee["least"] else
               "X6 on the two hind knees" if value >= hip["least"] else
               "X6 on the two hind hips as well, or a robot that only crawls")
        lines.append(f"With a {name} rotor the table says: {row} (it asks for {knee['cool']} N·m, {knee['least']} at "
                     "the very least).")
    return " ".join(lines)


def say(r: dict) -> list[str]:
    if "for_good" not in r:
        return ["No result."]
    lines = [f"{r['torque']:.2f} N·m held for {r['minutes']:.0f} minutes. Motor {r['motor_C']:.0f} °C, plate "
             f"{r['plate_C']:.0f} °C, room {r['room_C']:.1f} °C: {r['rise_K']:.0f} K warmer than the room.",
             f"With {RISE:g} K it would hold {r['for_good']:.1f} N·m for good, in this position ({r['position']})."]
    if "watts" in r:
        lines.append(f"{r['watts']:.0f} W became heat: {r['winding_to_plate_K_per_W']:.2f} K/W from the winding to the "
                     f"plate, {r['mount_to_air_W_per_K']:.2f} W/K from the plate to the air.")
    if r.get("missing"):
        lines.append("Still to do: the rod end " + " and ".join(POSITIONS[p] for p in r["missing"]) + ".")
    elif "worst_for_good" in r:
        lines += [f"The weakest of the three positions counts: {r['worst_for_good']:.1f} N·m for good.", r["verdict"]]
    return lines


def keep(book: Book, run: Run, r: dict) -> None:
    book.note(run.about["drive"]["serial"], "hold", {"for_good": r["worst_for_good"], "positions": r["positions"]},
              run.folder)
