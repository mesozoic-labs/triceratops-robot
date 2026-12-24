"""foot-plate, press and warm: what the load cell under the foot feels, on the leg's stand.

foot-plate finds out with a known weight how much of the force the cell feels (setup A). press compares that force with
the one that follows from the torque of each motor (setup B). warm holds one force until the motors get no warmer, which
says what each of them holds for good in its place in the leg (setup B).
"""

from __future__ import annotations

import math

import numpy as np

from . import leg
from . import link_messages as msg
from .arm import G, steady
from .board import Trouble
from .book import Book, today
from .hold import END_AT, RISE
from .kinematics import Angles, Leg
from .legmove import Mover, slopes
from .log import Run
from .person import between
from .rig import line, reading
from .robot import CONTROL, JOINTS, RIG, STAND
from .session import Session, smooth

LIFT = 0.015        # m that the foot hangs over the plate before it comes down
DEEPER = 0.016      # m below the place of the plate where it stops looking for it
PLACES = (-0.05, 0.0, 0.05)     # m in front of the hip where the foot presses. Off the middle the hip pitch works too
TOUCH = 6.0         # N, now the foot stands on the plate
SOFT = 50.0         # N·m/rad, while the foot presses
LEVER = 0.03        # m, a joint with a shorter lever says nothing about the force
ALLOWED = 0.15      # that motors and plate may differ
SHEET = RIG["load_cell"]["rated_load"] / RIG["load_cell"]["rated_output_mv_per_v"]      # N for each mV/V
SHARE = STAND["foot_plate"]["cell_share"]["0"]      # of a force on the cross that the load cell feels
FEET = {"standing": 41.0, "trotting": 91.0}     # N on a hind foot of the robot of 18.5 kg, calculated in cad/stand
HARDEST = 250.0     # N. More is no test of the levers any more. The stand holds twice as much (cad/stand/README.md)


def press_options(parser) -> None:
    parser.add_argument("--force", type=between(20, HARDEST), default=FEET["trotting"], help="N, the hardest push (91, "
                        "as much as a hind foot carries in a trot)")


def warm_options(parser) -> None:
    parser.add_argument("--force", type=between(20, HARDEST), default=60.0, help="N that the foot presses with (60)")
    parser.add_argument("--minutes", type=between(1, 600), default=120.0, help="the longest time (120)")
    parser.add_argument("--window", type=between(0.05, 60), default=10.0, help="it is over when no motor gets more "
                        "than 1 K warmer in this many minutes (10)")


# --- foot-plate -------------------------------------------------------------------------------------------------------

def measure_plate(s: Session, o) -> None:
    """The load cell feels only a part of what presses on the plate, because the plate has a second support. So a known
    weight lies where the foot will stand."""
    s.person.tell("No motor and no 48 V are needed: leave the red button pressed. The leg hangs free over the plate, "
                  "as in setup A.")
    s.record("A", load="a known weight on the cross")
    s.person.enter("Nothing lies on the plate, and nothing touches it.")
    steady(s, "PLATE", 0.0)
    kilograms = s.person.number("Weigh something flat of about 4 kg or more, for example the steel disc of the motor "
                                "rig. Lay its middle on the cross. How many kilograms are it exactly?", 2.0, 40.0)
    steady(s, "PLATE", kilograms)
    s.person.enter("Take it away again.")
    steady(s, "PLATE", 0.0)


def analyze_plate(run: Run) -> dict:
    empty, full, after = (dict(w.split("=") for w in d.split()) for _, d in run.marks("PLATE"))
    before, loaded, again = (float(m["reading"]) for m in (empty, full, after))
    step = loaded - 0.5 * (before + again)
    if abs(step) < 0.005:
        return {"good": False, "why": ["the load cell does not feel the weight"]}
    newton = float(full["kg"]) * G / step
    share = SHEET / abs(newton)
    why = [] if 0.6 * SHARE < share < 1.6 * SHARE else ["that is not what a plate on this stand does (about "
                                                        f"{100 * SHARE:.0f} %)"]
    if abs(again - before) > 0.02 * abs(step):
        why.append("the empty plate reads something else than before. Does anything touch it?")
    return {"good": not why, "why": why, "newton_per_mV_per_V": newton, "share": share}


def say_plate(r: dict) -> list[str]:
    if "share" not in r:
        return ["No result."]
    return [f"The load cell feels {100 * r['share']:.0f} % of what presses on the cross. About {100 * SHARE:.0f} % is "
            "right (calculated)."]


def keep_plate(book: Book, run: Run, r: dict) -> None:
    book.content["foot_plate"] = {"newton_per_mV_per_V": r["newton_per_mV_per_V"], "date": today()}


def plate(s: Session) -> dict:
    """What the load cell under the plate says for each newton at the foot."""
    if not s.board.sees(msg.Input.LOADCELL_PRESENT):
        raise Trouble("The load cell under the plate does not answer. Is its plug in the box?")
    if s.board.virtual:
        return {"newton_per_mV_per_V": SHEET}
    known = s.book.content.get("foot_plate")
    if known and s.person.yes(f"Has nobody moved the foot plate or its load cell since {known['date']}?"):
        return known
    raise Trouble("First calibrate the foot plate, while the leg hangs free over it: python -m trike_bench foot-plate")


class Foot:
    """The foot over the plate, on the plate, and pressing on it."""

    def __init__(self, s: Session, newton: float) -> None:
        self.s, self.newton, self.move = s, newton, Mover(s)
        self.straight = self.move.leg.in_plane(0.0, 0.0)[1][1]      # m, height of the ankle with all joints at zero
        self.zero = 0.0
        self.height = 0.0           # of the ankle over the hip axis while the foot stands on the plate, m

    def force(self) -> float:
        cell = [v for v in self.s.board.status.load_cell if v == v]
        return (sum(cell) / len(cell) - self.zero) * self.newton if cell else math.nan

    def land(self, x: float) -> None:
        """Down onto the plate at x, slowly, until the load cell feels it."""
        lowest, high = self.move.reach(x, self.straight - DEEPER), self.move.reach(x, self.straight + LIFT)
        self.move.to(high)
        self.move.stay(0.8)
        self.zero, _ = reading(self.s, 0.6)
        seconds = (LIFT + DEEPER) / 0.01
        down = lambda t: self.move.reach(x, self.straight + LIFT - 0.01 * t)        # noqa: E731
        if not self.move.path(seconds, down, until=lambda: self.force() > TOUCH):
            self.move.to(high)
            raise Trouble(f"The foot is {-1000 * self.move.leg.in_plane(*lowest[1:])[1][1]:.0f} mm below the hip and "
                          "feels no plate. Is the hip at the height of setup B? Does the load cell work?")
        self.height = self.move.leg.in_plane(*self.move.angles()[1:])[1][1]
        # From here on the leg's weight rests on the plate, and the joints are only held softly: a stiff hold would
        # take a part of the force, because the plate gives way.
        self.move.target, self.move.kp = self.move.angles(), SOFT

    def press(self, force: float, seconds: float, before: float = 0.0, name: str = "", until=None) -> bool:
        at = self.move.target
        return self.move.stay(seconds, lambda t: self.move.push(smooth(t, before, force, 0.5), at), name=name,
                              until=until)

    def off(self, force: float) -> None:
        self.press(0.0, 0.6, force)
        self.move.kp = CONTROL["gains"]["stand"]["kp"]
        x, z = self.move.leg.in_plane(*self.move.angles()[1:])[1]
        self.move.to(self.move.reach(x, max(z, self.height) + LIFT))


def measure_press(s: Session, o) -> None:
    s.power()
    leg.check(s)
    k = plate(s)
    forces = [f for f in (20.0, 40.0, 60.0, 80.0, 100.0) if f < 0.95 * o.force] + [o.force]
    s.person.confirm(f"The leg lifts its foot, puts it down on the plate and presses, up to {o.force:g} N, at "
                     f"{len(PLACES)} places. The hip is screwed to the posts (setup B). The leg moves by some "
                     "centimeters.")
    s.record("B", newton_per_mV_per_V=k["newton_per_mV_per_V"], places=list(PLACES))
    with s.armed():
        foot = Foot(s, k["newton_per_mV_per_V"])
        for x in PLACES:
            foot.land(x)
            s.mark("PLACE", f"x={x:g} zero={foot.zero:.6f}")
            before = 0.0
            for force in [*forces, *forces[-2::-1]]:
                foot.press(force, 0.8, before)
                foot.press(force, 0.7, force, name="PRESS")
                before = force
            foot.off(before)


def analyze_press(run: Run) -> dict:
    names = list(dict.fromkeys(run["joint"]))
    body, newton = Leg(JOINTS[names[0]]["leg"]), run.about["settings"]["newton_per_mV_per_V"]
    places = [(t, dict(w.split("=") for w in d.split())) for t, d in run.marks("PLACE")]
    rows = []
    for (begin, _), (end, _) in zip(run.marks("PRESS"), run.marks("PRESS_END")):
        place = [p for t, p in places if t < begin][-1]
        now = (run["t_us"] >= begin) & (run["t_us"] <= end)
        angles, torques = (Angles(*(float(run[column][now & (run["joint"] == n)].mean()) for n in names))
                           for column in ("actual_pos_rad", "torque_drive_Nm"))
        rows.append({"x": float(place["x"]), "torque": list(torques), "lever": [-w.z for w in slopes(body, angles)],
                     "force": (float(run["load_cell_mV_per_V"][now].mean()) - float(place["zero"])) * newton})
    if len(rows) < 6:
        return {"good": False, "why": ["it did not come to the end"]}
    # Each joint is a witness for the force: its torque divided by its lever. Of its line only the slope counts, because
    # the leg's own weight is always there. Up and down again, so friction drops out.
    joints = {}
    for i, name in enumerate(names):
        found = []
        for x in dict.fromkeys(r["x"] for r in rows):
            here = [r for r in rows if r["x"] == x]
            if min(abs(r["lever"][i]) for r in here) < LEVER:
                continue
            side = np.where(np.arange(len(here)) <= len(here) // 2, 1.0, -1.0)
            fit = line(np.array([r["torque"][i] / r["lever"][i] for r in here]), np.array([r["force"] for r in here]),
                       side)
            found.append(fit["slope"])
        if found:
            joints[name] = {"plate_by_motor": float(np.mean(found)), "places": len(found),
                            "differs": float(max(found) - min(found))}
    off = {n: abs(j["plate_by_motor"] - 1.0) for n, j in joints.items()}
    return {"good": True, "why": [], "joints": joints, "highest": max(r["force"] for r in rows), "rows": rows,
            "off_percent": 100.0 * max(off.values()), "bad": [n for n, o in off.items() if o > ALLOWED],
            "passed": max(off.values()) <= ALLOWED}


def say_press(r: dict) -> list[str]:
    if "joints" not in r:
        return ["No result."]
    return [f"The foot pressed with up to {r['highest']:.0f} N."] + [
        f"{n}: the plate feels {100 * j['plate_by_motor']:.0f} % of what this motor's torque should give "
        f"(at {j['places']} places)." for n, j in r["joints"].items()] + [
        f"Within {100 * ALLOWED:.0f} %: levers, zeros and torque per ampere fit together." if r["passed"] else
        f"MORE THAN {100 * ALLOWED:.0f} % OFF: {', '.join(r['bad'])}. A zero is wrong, the joint rubs, or the torque "
        "per ampere of this motor is wrong. If all are off in the same way, the scale of the plate is wrong."]


# --- warm -------------------------------------------------------------------------------------------------------------

def measure_warm(s: Session, o) -> None:
    s.power()
    leg.check(s)
    k = plate(s)
    s.person.confirm(f"The foot stands on the plate and presses with {o.force:g} N until no motor gets warmer: one to "
                     f"two hours. It stops by itself when a motor reaches {END_AT:.0f} °C. The motors' plates get hot.")
    s.record("B", every=50, newton_per_mV_per_V=k["newton_per_mV_per_V"], force=o.force)
    board, window = s.board, 60.0 * o.window
    with s.armed():
        foot = Foot(s, k["newton_per_mV_per_V"])
        foot.land(0.0)
        foot.press(o.force, 1.0)
        begin = board.port.now()
        state = {"next": begin, "rows": [], "told": begin, "end": "time is over"}

        def settled() -> bool:
            now = board.port.now()
            if now < state["next"]:
                return False
            state["next"] = now + window / 100.0
            hot = [float(slot.temperature) for slot in board.status.slots[:3]]
            state["rows"].append((now - begin, *hot))
            rows = np.array(state["rows"])
            late = rows[rows[:, 0] > rows[-1, 0] - window]
            slope = np.polyfit(late[:, 0], late[:, 1:], 1)[0] * window if len(late) > 10 else np.full(3, np.nan)
            if now - state["told"] > window / 5.0:
                state["told"] = now
                s.person.tell(f"{(now - begin) / 60:5.1f} min, {foot.force():.0f} N: " + ", ".join(
                    f"{n} {t:.0f} °C ({d:+.1f} K)" for n, t, d in zip(foot.move.names, hot, slope)))
            if max(hot) >= END_AT:
                state["end"] = "too hot"
                return True
            if rows[-1, 0] > 1.5 * window and np.abs(slope).max() < 1.0:
                state["end"] = "settled"
                return True
            return False

        s.mark("WARM")
        foot.press(o.force, 60.0 * o.minutes, o.force, until=settled)
        s.mark("WARM_END", state["end"])
        foot.off(o.force)


def analyze_warm(run: Run) -> dict:
    ended = run.marks("WARM_END")
    if not ended:
        return {"good": False, "why": ["it stopped before the end"]}
    end, begin = ended[-1][0], run.marks("WARM")[-1][0]
    now = (run["t_us"] <= end) & (run["t_us"] > end - 0.1 * (end - begin))
    room = float(np.nanmean(run["room_C"][now]))
    joints = {}
    for name in dict.fromkeys(run["joint"]):
        mine = now & (run["joint"] == name)
        torque, motor = abs(float(run["torque_drive_Nm"][mine].mean())), float(run["drive_temp_C"][mine].mean())
        rise = motor - room
        joints[name] = {"torque": torque, "motor_C": motor, "rise_K": rise,
                        "for_good": torque * math.sqrt(RISE / rise) if rise > 15.0 and torque > 1.0 else None}
    why = [] if ended[-1][1] == "settled" else [f"it did not settle: {ended[-1][1]}"]
    return {"good": not why, "why": why, "room_C": room, "joints": joints}


def say_warm(r: dict) -> list[str]:
    return [f"{n}: {j['torque']:.1f} N·m, motor {j['motor_C']:.0f} °C, {j['rise_K']:.0f} K warmer than the room"
            + (f". For good it holds {j['for_good']:.1f} N·m in this place" if j["for_good"] else "")
            for n, j in r.get("joints", {}).items()] or ["No result."]


