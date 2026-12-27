"""foot-plate, press and warm: what the load cell under the foot feels, on the leg's stand.

foot-plate finds out with a known weight how much of the force the cell feels (setup A). press compares that force with
the one that follows from the torques of the motors, and the height at which the foot meets the plate with the one by
tape (setup B). The force alone would let a zero pass that is off by a whole turn of the rotor. warm holds one force
until the motors get no warmer, which says what each of them holds for good in its place in the leg (setup B).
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
from .kinematics import SOLE_DROP, Angles, Leg
from .legmove import Mover, slopes
from .log import Run
from .person import between
from .rig import line, reading
from .robot import CONTROL, JOINTS, RIG, STAND
from .session import Session, smooth

LIFT = 0.030        # m that the foot hangs over the plate before it comes down
DEEPER = 0.030      # m below the place of the plate where it stops looking for it. With a wrong zero it lies elsewhere
OVER_PLATE = STAND["hip_height"]["B"] - STAND["foot_plate"]["top"]      # m, the hip pitch axis in setup B
HIGHER = OVER_PLATE + 0.06      # m, the same for forces that need straighter knees
PLACES = (-0.05, 0.0, 0.05)     # m in front of the hip where the foot presses. Off the middle the hip pitch works too
TOUCH = 6.0         # N, now the foot stands on the plate
SOFT = 50.0         # N·m/rad, while the foot presses
SLIP = 0.02         # m that the ankle may move sideways then. It rolls over the sole by up to 0.01 m (simulated)
# How far may a good leg be off? Measured on the simulated stand (MuJoCo, friction of the sole 0.2 to 0.85, 12 runs).
ALLOWED = 0.15      # of the force: a good leg 11 % at most, a motor that says 25 % too much 20 % or more
APART = 0.10        # of the force, from place to place: a good leg 3 %, a hip pitch that says 25 % too much 12 to 16 %
TAPE = 0.005        # m of height: a good leg 0.6 mm, a zero that is 5 degrees wrong 11 mm (knee) or 5 to 6 mm (roll)
LEVEL = 0.004       # m from the first place to the last: 0.5 mm, a hip pitch that is 5 degrees wrong 5 to 6 mm
FLAT = math.radians(8)      # that the sole may be tilted, or the foot rolls while it presses, and pushes sideways
NEARLY = math.radians(12)   # the same for all three joints together
LEVER = 0.03        # m, a joint with a shorter lever says nothing about the force
RESERVE = 1.5       # N·m of a motor that the leg needs for itself while it presses
SHEET = RIG["load_cell"]["rated_load"] / RIG["load_cell"]["rated_output_mv_per_v"]      # N for each mV/V
SHARE = STAND["foot_plate"]["cell_share"]["0"]      # of a force on the cross that the load cell feels
FEET = {"standing": 41.0, "trotting": 91.0}     # N on a hind foot of the robot of 18.5 kg, calculated in cad/stand
HARDEST = 250.0     # N. More is no test of the levers any more. The stand holds twice as much (cad/stand/README.md)


def press_options(parser) -> None:
    parser.add_argument("--force", type=between(40, HARDEST), default=FEET["trotting"], help="N, the hardest push (91, "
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
    s.record("A", every=25, load="a known weight on the cross")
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
    """The foot over the plate, on the plate, and pressing on it. over_plate: m of the hip pitch axis, by tape."""

    def __init__(self, s: Session, newton: float, over_plate: float) -> None:
        self.s, self.newton, self.over_plate, self.move = s, newton, over_plate, Mover(s)
        self.zero = 0.0
        self.height = 0.0           # of the ankle over the hip axis while the foot stands on the plate, m
        self.plate = 0.0            # m that the plate lies below the hip axis, by the joints' angles

    def force(self) -> float:
        cell = [v for v in self.s.board.status.load_cell if v == v]
        return (sum(cell) / len(cell) - self.zero) * self.newton if cell else math.nan

    def land(self, x: float) -> None:
        """Down onto the plate at x, slowly, until the load cell feels it."""
        there = SOLE_DROP - self.over_plate
        top, low = there + LIFT, there - DEEPER
        while not self.move.can(x, low):        # it cannot stretch any farther
            low += 0.001
        high = self.move.reach(x, top)
        self.move.to(high)
        self.move.stay(0.8)
        self.zero, _ = reading(self.s, 0.6)
        down = lambda t: self.move.reach(x, top - 0.01 * t)         # noqa: E731
        if not self.move.path((top - low) / 0.01, down, until=lambda: self.force() > TOUCH):
            self.move.to(high)
            raise Trouble(f"By tape the plate lies {1000 * self.over_plate:.0f} mm below the hip. The foot has looked "
                          f"for it down to {1000 * (SOLE_DROP - low):.0f} mm and feels nothing. Measure once more, "
                          "from the middle of the hip pitch axis to the plate. If that is right, a joint's zero is "
                          "wrong, or the load cell does not work.")
        at = self.move.angles()
        self.height, self.plate = self.move.leg.in_plane(*at[1:])[1][1], self.move.leg.ground(at)
        # From here on the leg's weight rests on the plate, and the joints are only held softly: a stiff hold would
        # take a part of the force, because the plate gives way.
        self.move.target, self.move.kp = self.move.angles(), SOFT

    def press(self, force: float, seconds: float, before: float = 0.0, name: str = "", until=None) -> bool:
        at = self.move.target
        return self.move.stay(seconds, lambda t: self.move.push(smooth(t, before, force, 0.5), at), name=name,
                              until=lambda: self.slips() or until is not None and until())

    def slips(self) -> bool:
        """Raises as soon as it does. Only the grip of the sole holds the foot in its place: softly held, a leg that
        pushes hard on a smooth plate folds up."""
        begin, now = (self.move.leg.forward(at) for at in (self.move.target, self.move.angles()))
        if math.hypot(now.x - begin.x, now.y - begin.y) > SLIP:
            raise Trouble("THE FOOT SLIPS on the plate, so the leg lets go. Wipe sole and plate until they are clean "
                          "and dry, then try --force 40. If the foot still slips, the leg pushes sideways because a "
                          "zero or a motor is wrong, and with little force the program can say which.")
        return False

    def off(self, force: float) -> None:
        self.press(0.0, 0.6, force)
        self.move.kp = CONTROL["gains"]["stand"]["kp"]
        x, z = self.move.leg.in_plane(*self.move.angles()[1:])[1]
        self.move.to(self.move.reach(x, max(z, self.height) + LIFT))


def ask_height(s: Session) -> float:
    """m that the hip pitch axis is above the foot plate."""
    return 1e-3 * s.person.number(
        f"Measure with a tape: how many mm is the middle of the hip pitch axis above the foot plate? In setup B it "
        f"should be {1000 * OVER_PLATE:.0f}, or {1000 * HIGHER:.0f} for more force.", 290.0, 385.0)


def strongest(move: Mover, over_plate: float, places=PLACES) -> float:
    """N with which the foot can press at each of these places before the board holds a motor back."""
    return min((JOINTS[name]["torque_limit"] - RESERVE) / abs(way.z) for x in places
               for name, way in zip(move.names, move.slopes(move.reach(x, SOLE_DROP - over_plate))))


def not_too_much(s: Session, force: float, over_plate: float, places=PLACES) -> None:
    """A motor that the board holds back gives less than it is asked for, and then a good leg looks like a bad one."""
    move = Mover(s)
    most = math.floor(strongest(move, over_plate, places))
    if force > most:
        more = math.floor(strongest(move, HIGHER, places))
        raise Trouble(f"With the hip {1000 * over_plate:.0f} mm above the plate this leg can press with {most} N at "
                      "most. Then a motor is at its limit."
                      + (f" With the hip at {1000 * HIGHER:.0f} mm it is {more} N." if more > most + 5 else ""))


def measure_press(s: Session, o) -> None:
    s.power()
    leg.check(s)
    k, over_plate = plate(s), ask_height(s)
    not_too_much(s, o.force, over_plate)
    forces = np.linspace(min(20.0, 0.25 * o.force), o.force, 5).tolist()
    s.person.confirm(f"The leg lifts its foot, puts it down on the plate and presses, up to {o.force:g} N, at "
                     f"{len(PLACES)} places. The hip is screwed to the posts (setup B). The leg moves by some "
                     "centimeters.")
    s.record("B", newton_per_mV_per_V=k["newton_per_mV_per_V"], places=list(PLACES), over_plate=over_plate)
    with s.armed():
        foot = Foot(s, k["newton_per_mV_per_V"], over_plate)
        for x in PLACES:
            foot.land(x)
            s.mark("PLACE", f"x={x:g} zero={foot.zero:.6f} plate={foot.plate:.5f}")
            before = 0.0
            for force in [*forces, *forces[-2::-1]]:
                foot.press(force, 0.8, before)
                foot.press(force, 0.7, force, name="PRESS")
                before = force
            foot.off(before)


def analyze_press(run: Run) -> dict:
    names, settings = list(dict.fromkeys(run["joint"])), run.about["settings"]
    body = Leg(JOINTS[names[0]]["leg"])
    places = [(t, {k: float(v) for k, v in (w.split("=") for w in d.split())}) for t, d in run.marks("PLACE")]
    rows = []
    for (begin, _), (end, _) in zip(run.marks("PRESS"), run.marks("PRESS_END")):
        place = [p for t, p in places if t < begin][-1]
        now = (run["t_us"] >= begin) & (run["t_us"] <= end)
        angles, torques = (Angles(*(float(run[column][now & (run["joint"] == n)].mean()) for n in names))
                           for column in ("actual_pos_rad", "torque_drive_Nm"))
        ways = slopes(body, angles)
        # The foot sticks to the plate, so it can push sideways too, and then one joint alone does not tell the force
        rows.append({"x": place["x"], "torque": list(torques), "tilt": body.tilt(angles),
                     "motors": -float(np.linalg.solve(np.array(ways), np.array(torques))[2]),
                     "alone": [-t / way.z if abs(way.z) > LEVER else math.nan for t, way in zip(torques, ways)],
                     "force": (float(run["load_cell_mV_per_V"][now].mean()) - place["zero"])
                     * settings["newton_per_mV_per_V"]})
    found = []
    for _, place in places:
        here = [r for r in rows if r["x"] == place["x"]]
        if len(here) >= 3:
            # Only the slope counts: the leg's own weight is always there. Up and down again, so friction drops out
            side = np.where(np.arange(len(here)) <= len(here) // 2, 1.0, -1.0)
            feels = lambda motors: line(np.array(motors), np.array([r["force"] for r in here]), side)["slope"]  # noqa
            tilt = abs(here[0]["tilt"])
            alone = {n: feels(told) for n, told in zip(names, zip(*(r["alone"] for r in here)))
                     if tilt < FLAT and not np.isnan(told).any()}
            found.append({"x": place["x"], "plate_by_motors": feels([r["motors"] for r in here]), "alone": alone,
                          "plate_mm": 1000 * place["plate"], "tilt_deg": math.degrees(tilt)})
    if len(found) < len(settings["places"]):
        return {"good": False, "why": ["it did not come to the end"]}
    tape = settings["over_plate"]
    held = [n for n, most in zip(names, np.abs([r["torque"] for r in rows]).max(axis=0))
            if most > 0.98 * JOINTS[n]["torque_limit"]]
    # A wrong zero means wrong levers, too, so it comes first. Then the forces say nothing about the motors
    wrong = zeros([p["x"] for p in found], [p["plate_mm"] / 1000 for p in found], tape) or (
        [f"The board has held {' and '.join(held)} back at its limit, so the forces say nothing. Take less --force"]
        if held else doubts(found))
    return {"good": True, "why": [], "places": found, "tape_mm": 1000 * tape, "rows": rows,
            "highest": max(r["force"] for r in rows), "wrong": wrong, "passed": not wrong}


def doubts(places: list[dict]) -> list[str]:
    """What is wrong with the forces. plate_by_motors: share of what the motors should give that the plate feels."""
    alone = {}
    for place in places:
        for name, feels in place["alone"].items():
            alone[name] = max(alone.get(name, 1.0), feels, key=lambda share: abs(share - 1.0))
    bad = {name: feels for name, feels in alone.items() if abs(feels - 1.0) > ALLOWED}
    if len(alone) > 1 and len(bad) == len(alone):
        return ["THE FORCE DOES NOT FIT, for all motors in the same way: the plate feels " + " and ".join(
            f"{100 * f:.0f} %" for f in bad.values()) + " of what they should give. So begin with `foot-plate`"]
    if bad:
        return [f"THE FORCE DOES NOT FIT THE MOTOR OF {name}: the plate feels {100 * feels:.0f} % of what it should "
                "give. Its joint rubs, or it gives another torque than it says" for name, feels in bad.items()]
    if max(abs(p["plate_by_motors"] - 1.0) for p in places) > ALLOWED:
        return [f"THE FORCE IS MORE THAN {100 * ALLOWED:.0f} % OFF. The motor of the knee does most of this work. So "
                "its joint rubs, or it gives another torque than it says, or the scale of the plate is wrong. Begin "
                "with `foot-plate`"]
    near = [p["plate_by_motors"] for p in places if p["tilt_deg"] < math.degrees(NEARLY)]
    if near and max(near) - min(near) > APART:
        return [f"THE FORCES DIFFER BY {100 * (max(near) - min(near)):.0f} % FROM PLACE TO PLACE. The motor of the hip "
                "pitch pushes the other way in front of the hip than behind it. So its joint rubs, or it gives another "
                "torque than it says"]
    return []


def zeros(places: list[float], heights: list[float], tape: float) -> list[str]:
    """Where the foot has met the plate, by the joints' angles, against the tape measure."""
    texts, worst = [], max(heights, key=lambda h: abs(h - tape))
    if abs(worst - tape) > TAPE:
        texts.append(f"BY THE ANGLES THE PLATE LIES {1000 * worst:.0f} mm BELOW THE HIP, by tape {1000 * tape:.0f}. "
                     "Measure once more. If the tape is right, a zero is wrong: do `zero` again, with all three pins")
    tilt = heights[int(np.argmax(places))] - heights[int(np.argmin(places))]
    if abs(tilt) > LEVEL:
        texts.append(f"By the angles the plate lies {1000 * abs(tilt):.0f} mm {'lower' if tilt > 0 else 'higher'} on "
                     "the toe side than on the heel side. If it is level, the zero of the hip pitch is wrong")
    return texts


def say_press(r: dict) -> list[str]:
    if "places" not in r:
        return ["No result."]
    lines = [f"The foot pressed with up to {r['highest']:.0f} N."] + [
        f"{1000 * p['x']:+.0f} mm in front of the hip: the plate feels {100 * p['plate_by_motors']:.0f} % of what the "
        f"motors' torques should give. By the angles it lies {p['plate_mm']:.0f} mm below the hip, by tape "
        f"{r['tape_mm']:.0f}." for p in r["places"]]
    if r["passed"]:
        return lines + [
            f"The force fits within {100 * ALLOWED:.0f} %, at all places and for each motor where one alone can be "
            "judged, and the plate lies where the tape says.",
            "This does not show a zero that is off by less than 5° (roll: less than 10°), and not a wrong torque per "
            "ampere, because board and motors talk in N·m while the leg moves."]
    return lines + ["NOT PASSED:"] + [f"- {text}." for text in r["wrong"]]


# --- warm -------------------------------------------------------------------------------------------------------------

def measure_warm(s: Session, o) -> None:
    s.power()
    leg.check(s)
    k, over_plate = plate(s), ask_height(s)
    not_too_much(s, o.force, over_plate, (0.0,))
    s.person.confirm(f"The foot stands on the plate and presses with {o.force:g} N until no motor gets warmer: one to "
                     f"two hours. It stops by itself when a motor reaches {END_AT:.0f} °C. The motors' plates get hot.")
    s.record("B", every=50, newton_per_mV_per_V=k["newton_per_mV_per_V"], force=o.force, over_plate=over_plate)
    board, window = s.board, 60.0 * o.window
    with s.armed():
        foot = Foot(s, k["newton_per_mV_per_V"], over_plate)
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


