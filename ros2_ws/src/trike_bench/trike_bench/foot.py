# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""foot-plate, press and warm: what the load cell under the foot feels, on the leg's stand.

foot-plate finds out with a known weight how much of the force the cell feels (setup A). press compares that force with
the one that follows from the torques of the motors, and the height at which the foot meets the plate with the one by
tape (setup B). The force alone would let a zero pass that is off by a whole turn of the rotor. warm keeps the leg's
warmest motor at 78 °C with the force of the foot, as `hold` does it on the rig with the torque of the arm. That says
what the motor of the knee holds for good in its place in the leg (setup B).
"""

from __future__ import annotations

import math
import threading

import numpy as np

from . import heat, leg
from . import link_messages as msg
from .arm import G, steady
from .board import Trouble
from .book import Book, when
from .hold import END_AT, FIRST, LEAST, UNSEEN, heaviest, undecided, verdict
from .kinematics import SOLE_DROP, Angles, Leg
from .legmove import Mover, slopes
from .log import Run
from .person import between
from .rig import line, reading
from .robot import CONTROL, DRIVES, JOINTS, RIG, STAND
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
RUBS = 10.0         # N that the plate feels under the hip beyond what the motors' torques explain. The weight of the
                    # leg makes 4 to 9.5 N of it (18 good legs at 50 to 91 N), and a knee that rubs 13 to 21 N (35 legs)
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
KNEE = 2            # the joint that works hardest when the foot stands under the hip
KEEPS = 0.94        # of what its motor holds on the rig: a knee in the leg, calculated (cad/leg/README.md, Heat). The
ENOUGH = 0.91       # table that chooses the motors counts with it. If the leg keeps less than this, it is too friendly
WORKS = 2.0         # N·m. A motor with less makes no heat that anybody would find
OTHER = 5.0         # K that no plate gets warmer than the one of the knee's motor. That one ends 20 K ahead (simulated)
LEADS = "XM and XD4 (step 21 of chapter 12 of docs/guide)"      # where the leads of the four thermistors end
AGAIN = ("Switch OUTPUT off. Nobody touches a motor or a plate for an hour: they can have 85 °C, and a plate is cooler "
         "than its motor. Then look before you go in: `python -m trike_bench watch --profile leg`, OUTPUT on, START. "
         "When all motors and thermistors show less than 45 °C, OUTPUT off again.")


def press_options(parser) -> None:
    parser.add_argument("--force", type=between(40, HARDEST), default=FEET["trotting"], help="N, the hardest push (91, "
                        "as much as a hind foot carries in a trot)")


def warm_options(parser) -> None:
    parser.add_argument("--force", type=between(20, HARDEST), help="N that the foot presses with at first. Without it "
                        "as much as gives the motor of the knee what warms it up on the rig: 10 N·m for an X4")
    parser.add_argument("--minutes", type=between(LEAST, 600), default=120.0, help="the longest time (120)")
    parser.add_argument("--heat-speed", type=between(1, 1000), default=1.0, help="only with a virtual board that was "
                        "started with the same option: its motors get warm that many times faster")


# --- foot-plate -------------------------------------------------------------------------------------------------------

def measure_plate(s: Session, o) -> None:
    """The load cell feels only a part of what presses on the plate, because the plate has a second support. So a known
    weight lies where the foot will stand."""
    s.person.tell("No motor and no 48 V are needed: leave the red button pressed. The leg hangs free over the plate, "
                  "as in setup A.")
    with leg.hands(s, back=False):
        s.record("A", every=25, load="a known weight on the cross")
        s.person.enter("Nothing lies on the plate, and nothing touches it.")
        steady(s, "PLATE", 0.0)
        kilograms = s.person.number("Weigh something flat of about 4 kg or more, for example the steel disc of the "
                                    "motor rig. Lay its middle on the cross. How many kilograms are it exactly?", 2.0,
                                    40.0)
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
    """Whoever moves the plate gets another number, so a new one needs no reason. But it has to be the newest."""
    name = run.folder.name
    book.gate("", "foot_plate", {}, run.folder)
    book.content["foot_plate"] = {"newton_per_mV_per_V": r["newton_per_mV_per_V"], "date": when(name)[0], "run": name}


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

    def press(self, force, seconds: float, before: float = 0.0, name: str = "", until=None) -> bool:
        """force: N, or a function that tells it again and again."""
        at, now = self.move.target, force if callable(force) else lambda t: smooth(t, before, force, 0.5)
        return self.move.stay(seconds, lambda t: self.move.push(now(t), at), name=name,
                              until=lambda: self.slips() or until is not None and until())

    def slips(self) -> bool:
        """Raises as soon as it does. Only the grip of the sole holds the foot in its place: softly held, a leg that
        pushes hard on a smooth plate folds up."""
        begin, now = (self.move.leg.forward(at) for at in (self.move.target, self.move.angles()))
        if math.hypot(now.x - begin.x, now.y - begin.y) > SLIP:
            raise Trouble("THE FOOT SLIPS on the plate, so the leg lets go. Wipe sole and plate until they are clean "
                          "and dry, then try --force 50. If the foot still slips, the leg pushes sideways because a "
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
        f"should be {1000 * OVER_PLATE:.0f}.", 290.0, 385.0)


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
                      + (f" With the hip at {1000 * HIGHER:.0f} mm it is {more} N"
                         + (", but there nobody can compare the motors with the plate" if len(places) > 1 else "") + "."
                         if more > most + 5 else ""))


def measure_press(s: Session, o) -> None:
    with leg.hands(s):
        over_plate = ask_height(s)
    leg.check(s)
    k = plate(s)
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
            # The leg's own weight is always there, so the slope tells what the motors give. Up and down again, so the
            # same friction both ways drops out. A joint that rubs shows in what the plate feels beyond the slope
            side = np.where(np.arange(len(here)) <= len(here) // 2, 1.0, -1.0)
            feels = lambda motors: line(np.array(motors), np.array([r["force"] for r in here]), side)   # noqa: E731
            tilt, all_of_them = abs(here[0]["tilt"]), feels([r["motors"] for r in here])
            alone = {n: feels(told)["slope"] for n, told in zip(names, zip(*(r["alone"] for r in here)))
                     if tilt < FLAT and not np.isnan(told).any()}
            found.append({"x": place["x"], "plate_by_motors": all_of_them["slope"], "beyond_N": all_of_them["offset"],
                          "alone": alone, "plate_mm": 1000 * place["plate"], "tilt_deg": math.degrees(tilt)})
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


def judged_alone(places: list[dict]) -> dict[str, float]:
    """For each motor that can be judged alone somewhere, the share of its force that the plate feels where this is
    farthest from 1."""
    alone = {}
    for place in places:
        for name, feels in place["alone"].items():
            alone[name] = max(alone.get(name, 1.0), feels, key=lambda share: abs(share - 1.0))
    return alone


def doubts(places: list[dict]) -> list[str]:
    """What is wrong with the forces. plate_by_motors: share of what the motors should give that the plate feels.
    beyond_N: what it feels besides."""
    alone, beyond = judged_alone(places), min(places, key=lambda p: abs(p["x"]))["beyond_N"]
    near = [p["plate_by_motors"] for p in places if p["tilt_deg"] < math.degrees(NEARLY)]
    if beyond > RUBS:
        return [f"THE KNEE RUBS: under the hip the plate feels {beyond:.0f} N more than the motors' torques explain. "
                f"With a good leg that is never more than {RUBS:.0f} N, most of it the leg's own weight (simulated)"]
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
    if len(near) < 2 or not alone:
        return ["NOBODY CAN COMPARE THE MOTORS WITH THE PLATE HERE: the sole is tilted too far, so it rolls and pushes "
                f"sideways. This test needs the hip {1000 * OVER_PLATE:.0f} mm above the plate. A higher hip only "
                "gives more force"]
    if max(near) - min(near) > APART:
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
            f"The force fits within {100 * ALLOWED:.0f} % at all places, also for each motor that can be judged alone "
            f"({', '.join(sorted(judged_alone(r['places'])))}), and the plate lies where the tape says.",
            "This does not show a zero that is off by less than 5° (roll: less than 10°), and not a wrong torque per "
            "ampere, because board and motors talk in N·m while the leg moves. Chapter 13 of docs/guide, part E, names "
            "the rest."]
    return lines + ["NOT PASSED:"] + [f"- {text}." for text in r["wrong"]]


# --- warm -------------------------------------------------------------------------------------------------------------

def broken(warm, names: list[str]) -> str:
    """warm: what the four thermistors of the leg's box show, °C. Returns which one cannot be right, or nothing."""
    places = [(f"on the plate of {name}", 90.0) for name in names] + [("in the air beside the leg", 45.0)]
    for number, (shows, (where, most)) in enumerate(zip(warm, places), 1):
        if not 5.0 <= shows <= most:
            said = "gives no number: a wire is broken or loose, or both touch" if math.isnan(shows) else (
                f"shows {shows:.0f} °C, and that cannot be right")
            return (f"Thermistor {number}, {where}, {said}. Its two leads end at XM: {number} and XD4: {number + 4} "
                    "(step 21 of chapter 12 of docs/guide).")
    warmest = int(np.argmax(warm[:3]))
    if warm[warmest] > warm[KNEE] + OTHER:
        return (f"Thermistor {warmest + 1}, on the plate of {names[warmest]}, shows {warm[warmest]:.0f} °C, and number "
                f"{KNEE + 1}, on the plate of the knee's motor, {warm[KNEE]:.0f} °C. But that motor does nearly all of "
                f"the work. Have the two changed places, on the plates or at {LEADS}?")
    return ""


def per_ampere(motor: dict, motor_C: float) -> tuple[float, float, float]:
    """N·m that an ampere makes in a motor that is so warm, the share by which that may be off, and the share by which
    it may be more. The rig has measured the cold motor. Warm magnets give less, but nobody knows whether the drive
    counts that when it tells its torque in N·m, as it does in the leg. If it does, we take it off twice."""
    known = motor["torque_per_amp"]
    cold = known.get("value", DRIVES[motor["model"]]["torque_per_phase_arms"])
    warm = cold * (1.0 - heat.MAGNETS * (motor_C - known.get("motor_C", 25.0)))
    return warm, known.get("error", 0.1 * cold) / cold, cold / warm - 1.0


def judged(answer: heat.ForGood, doubt: float, more: float, motor: dict) -> dict:
    """What the knee's motor holds for good in this leg, and how much of its value on the rig that is. doubt and more:
    see per_ampere(). motor: what the calibration file knows about it."""
    if math.isnan(answer.torque):
        return {}
    far = math.hypot((answer.high - answer.low) / (2.0 * answer.torque), doubt)
    # The lower end goes down for what nobody can see, as it does on the rig. What the leg keeps is compared without that
    found = {"for_good": answer.torque, "low": answer.torque * (1.0 - far - UNSEEN[motor["model"]]),
             "high": answer.torque * (1.0 + more) * (1.0 + far)}
    rig = motor["hold"]
    if "low" in rig and "high" in rig:
        # The rotor stands at another angle here, and nobody knows at which of the three it would be most like this one
        low = rig.get("measured_low", rig["low"])
        most = max(rig.get("positions", {"": rig["for_good"]}).values()) * rig["high"] / rig["for_good"]
        middle = 0.5 * (low + most)
        share, far = answer.torque / middle, math.hypot(far, 0.5 * (most - low) / middle)
        found |= {"on_the_rig": middle, "share": share, "share_low": share * (1.0 - far),
                  "share_high": share * (1.0 + more) * (1.0 + far)}
    return found


def still_open(found: dict, motor: dict) -> bool:
    """Does something that this test decides lie inside the error?"""
    return not found or undecided(motor["model"], found["low"] / KEEPS, found["high"] / KEEPS, motor["rotor_inertia"],
                                  math.inf) or found.get("share_low", 1.0) < ENOUGH <= found.get("share_high", 1.0)


class Watch:
    """Looks at the temperatures of the leg, takes force away so that its warmest motor stays at 78 °C, and says when
    one knows enough about the motor of the knee."""

    def __init__(self, s: Session, keeper: heat.Keeper, motors: dict[str, dict], speed: float, longest: float) -> None:
        self.s, self.keeper, self.motors, self.speed, self.longest = s, keeper, motors, speed, longest
        self.names = list(motors)
        self.witnesses = [heat.Witness(f"plate (number {i})") for i in (1, 2, 3)]
        self.begin = s.board.port.now()
        self.rows: list[tuple[float, float, float, float]] = []     # minutes, motor, room, amperes: all of the knee
        self._gathered: list[list[float]] = []
        self._next, self._ask, self._tell, self._fine = 0.0, LEAST, 5.0, 0.0        # minutes
        self._work: threading.Thread | None = None
        self.found: dict = {}
        self.settled = False
        self.end = ""

    def minutes(self) -> float:
        return (self.s.board.port.now() - self.begin) / 60.0 * self.speed

    def _think(self) -> None:
        t, motor, room, amperes = np.array(self.rows).T
        ampere, doubt, more = per_ampere(self.motors[self.names[KNEE]], float(motor[-1]))
        answer = heat.for_good(t, motor, room, amperes * ampere)
        self.found = judged(answer, doubt, more, self.motors[self.names[KNEE]])
        # From here on another hour takes less than a tenth off the error. The rest of it is the ampere's
        own, rest = (answer.high - answer.low) / 2.0, answer.torque * math.hypot(doubt, more)
        self.settled = answer.settled or own < 0.8 * rest

    def __call__(self) -> bool:
        status, now = self.s.board.status, self.minutes()
        self._gathered.append([*(float(x.temperature) for x in status.slots[:3]),
                               *(abs(x.current) for x in status.slots[:3]), *status.case_temperature])
        if now < self._next:
            return False
        self._next = now + 1.0 / 30.0
        motors, amperes, warm = np.split(np.mean(self._gathered, axis=0), (3, 6))
        self._gathered.clear()
        if not (problem := broken(warm, self.names)):
            self._fine = now
            self.rows.append((now, motors[KNEE], warm[3], amperes[KNEE]))
        elif now - self._fine > heat.WHILE:         # not for a loose contact of some seconds, after an hour of work
            raise Trouble(f"{problem} The leg is limp, and its motors are hot. {AGAIN}")
        for i, name in enumerate(self.names):
            # A motor that hardly works makes no heat. Then its neighbors may well warm its plate first
            works = amperes[i] * per_ampere(self.motors[name], motors[i])[0] > WORKS
            if works and (problem := self.witnesses[i](now, motors[i], warm[i])):
                raise Trouble(f"{name}: {problem} The leg is limp now. {AGAIN}")
        self.keeper(now, float(motors.max()))
        if now >= self._ask and not (self._work and self._work.is_alive()):
            self._ask = now + 1.0
            # Beside the loop, because the board wants to hear a command every tenth of a second
            self._work = threading.Thread(target=self._think, daemon=True)
            self._work.start()
            if self.speed > 1.0:
                self._work.join()
        if now >= self._tell:
            self._tell += 5.0
            self.s.person.tell(
                f"{now:4.0f} min: the foot presses with {self.keeper.torque:.0f} N, "
                + ", ".join(f"{name} {t:.0f} °C" for name, t in zip(self.names, motors)) + f", room {warm[3]:.1f} °C"
                + (f". The knee's motor holds {self.found['low']:.1f} to {self.found['high']:.1f} N·m for good"
                   if self.found else ""))
        if motors.max() >= END_AT:
            self.end = "too hot"
        elif self.found and not still_open(self.found, self.motors[self.names[KNEE]]):
            self.end = "decided"
        elif self.settled:
            self.end = "settled"
        elif now >= self.longest:
            self.end = "time is over"
        return bool(self.end)


def measure_warm(s: Session, o) -> None:
    if o.heat_speed != 1.0 and not s.board.virtual:
        raise Trouble("--heat-speed is for the virtual board. Real motors get warm at their own speed.")
    names = [name for name, _, _ in s.board.slots]
    s.board.run(0.2)
    if problem := broken(s.board.status.case_temperature, names):
        raise Trouble(f"{problem} Nothing has moved. Red button and OUTPUT off before you look.")
    with leg.hands(s):
        over_plate = ask_height(s)
        if not s.older("warm"):     # Only this one hangs free. A finger does not warm a ring under a screw
            heat.find_by_finger(s, 4, "the one in the air beside the leg", LEADS)
    leg.check(s)
    s.board.run(0.2)
    status = s.board.status
    for i, name in enumerate(names):
        own, on_plate = float(status.slots[i].temperature), status.case_temperature[i]
        if problem := heat.Witness(f"plate (number {i + 1})").before(own, on_plate):
            raise Trouble(f"{name}: {problem} Nothing has moved.")
    k = plate(s)
    motors = {name: about(s.book.drive(str(s.book.content["joints"][name]["drive"]))) for name in names}
    move = Mover(s)
    lever = abs(move.slopes(move.reach(0.0, SOLE_DROP - over_plate))[KNEE].z)
    first = FIRST[motors[names[KNEE]]["model"]]
    force = o.force or float(math.floor(min(first / lever, strongest(move, over_plate, (0.0,)), HARDEST)))
    not_too_much(s, force, over_plate, (0.0,))
    s.person.confirm(f"The foot stands on the plate and presses, with {force:g} N at first. When the warmest motor "
                     f"shows {heat.TARGET:.0f} °C, the force goes down, so that this motor stays that warm. That takes "
                     f"{LEAST:.0f} to {o.minutes:.0f} minutes, and then it stops by itself. Somebody stays in the room "
                     "the whole time. The motors and their plates get up to 85 °C hot.")
    s.record("B", every=max(1, round(50 / o.heat_speed)), newton_per_mV_per_V=k["newton_per_mV_per_V"], force=force,
             over_plate=over_plate, heat_speed=o.heat_speed, longest=o.minutes, motors=motors)
    with s.armed():
        foot = Foot(s, k["newton_per_mV_per_V"], over_plate)
        foot.land(0.0)
        foot.press(force, 1.0)
        look = Watch(s, heat.Keeper(force), motors, o.heat_speed, o.minutes)
        s.mark("WARM")
        foot.press(lambda t: look.keeper.torque, 60.0 * o.minutes / o.heat_speed + 5.0, until=look)
        s.mark("WARM_END", look.end)
        foot.off(look.keeper.torque)
    s.person.tell(f"It is over, and the leg is limp. {AGAIN}")


def about(drive: dict) -> dict:
    """What the calibration file knows about a motor and this test needs."""
    known, hold = drive.get("torque_per_amp") or {}, drive.get("hold") or {}
    return {"model": drive["model"], "rotor_inertia": heaviest(drive),
            "torque_per_amp": {k: known[k] for k in ("value", "error", "motor_C") if k in known},
            "hold": {k: hold[k] for k in ("for_good", "low", "measured_low", "high", "positions") if k in hold}}


def analyze_warm(run: Run) -> dict:
    k, begun, ended = run.about["settings"], run.marks("WARM"), run.marks("WARM_END")
    if not begun or not ended:
        return {"good": False, "why": ["it stopped before the end"]}
    on = (run["t_us"] > begun[-1][0]) & (run["t_us"] <= ended[-1][0])
    t = (run["t_us"] - begun[-1][0]) / 60e6 * k["heat_speed"]
    late, joints = on & (t > t[on][-1] - min(3.0, 0.1 * t[on][-1])), {}
    for name, motor in k["motors"].items():
        now = late & (run["joint"] == name)
        motor_C, plate_C, room, amperes = (float(np.abs(run[column][now]).mean())
                                           for column in ("drive_temp_C", "plate_C", "room_C", "current_A"))
        joints[name] = {"torque": amperes * per_ampere(motor, motor_C)[0], "motor_C": motor_C, "plate_C": plate_C,
                        "rise_K": motor_C - room}
    knee = list(joints)[KNEE]
    motor, mine = k["motors"][knee], on & (run["joint"] == knee)
    ampere, doubt, more = per_ampere(motor, joints[knee]["motor_C"])
    answer = heat.for_good(t[mine], run["drive_temp_C"][mine], run["room_C"][mine],
                           np.abs(run["current_A"][mine]) * ampere)
    found, why = judged(answer, doubt, more, motor), []
    if ended[-1][1] == "too hot":       # that comes early, and then the curve says nothing yet
        found, why = {}, [f"a motor got {END_AT:.0f} °C hot, although the program had taken force away. Let the leg "
                          f"cool down for an hour, then once more with --force {0.8 * k['force']:.0f}"]
    elif not found or answer.end_rise < 15.0:
        why.append(answer.why)
    result = {"minutes": float(t[on][-1]), "ended": ended[-1][1], "force": k["force"], "room_C": room, "knee": knee,
              "joints": joints} | found
    if found:
        result["verdict"] = verdict(motor["model"], found["low"] / KEEPS, found["high"] / KEEPS, motor["rotor_inertia"],
                                    final=False)
    return {"good": not why, "why": why} | result


def say_warm(r: dict) -> list[str]:
    if "joints" not in r:
        return ["No result."]
    lines = [f"The foot has pressed for {r['minutes']:.0f} minutes, with {r['force']:.0f} N at first."] + [
        f"{n}: {j['torque']:.1f} N·m, motor {j['motor_C']:.0f} °C, {j['rise_K']:.0f} K warmer than the room, its plate "
        f"{j['plate_C']:.0f} °C" for n, j in r["joints"].items()]
    if "for_good" not in r:
        return [*lines, "No result."]
    lines.append(f"With {heat.RISE:g} K the motor of the knee holds {r['for_good']:.2f} N·m for good in this leg, "
                 f"between {r['low']:.2f} and {r['high']:.2f}.")
    if "share" in r:
        least = 100 * ENOUGH
        lines.append(f"On the rig it held {r['on_the_rig']:.2f} N·m. So the leg keeps {100 * r['share']:.0f} % of it, "
                     f"between {100 * r['share_low']:.0f} and {100 * r['share_high']:.0f} %. "
                     + (f"RIGHT: at least {least:.0f} %." if r["share_low"] >= ENOUGH else
                        f"TOO LITTLE: less than {least:.0f} %. The leg cools its motors worse than calculated."
                        if r["share_high"] < ENOUGH else
                        f"TOO CLOSE TO CALL: {least:.0f} % lie inside the error. The lines below decide."))
    else:
        lines.append("The calibration file does not know what this motor held on the rig (`hold`). So nobody can say "
                     "how much of it the leg keeps.")
    lines.append(f"The table that chooses the motors is made for values of the rig, and a knee keeps {100 * KEEPS:.0f} "
                 f"% of them. So read it with {r['for_good']:.2f} / {KEEPS:g} = {r['for_good'] / KEEPS:.2f} N·m, "
                 f"between {r['low'] / KEEPS:.2f} and {r['high'] / KEEPS:.2f}.")
    return lines + r["verdict"]
