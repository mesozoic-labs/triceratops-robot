# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""stumble: the leg's last test. Its foot runs against a fixed bar, first slowly, then as fast as in a walk (setup D).

When a foot hits a bar, the gears of knee and hip pitch feel two to five times what their maker allows for a moment
(simulated, cad/stand/README.md). Nobody publishes what they survive. So one leg finds out, before the motors of the
other three are ordered. After each hit you measure the play of both joints. The test may cost a motor.

What counts is the play before the very first hit of each motor, and what a motor did not take counts until somebody has
done something about it. So the calibration file keeps both.
"""

from __future__ import annotations

import contextlib
import math
from collections.abc import Iterable, Iterator

import numpy as np

from . import leg
from . import link_messages as msg
from .board import Stopped, Trouble, names, why
from .kinematics import FOOT, SOLE_DROP, Angles
from .legmove import Mover
from .log import Run, older
from .person import between
from .robot import STAND
from .session import Session

SPEEDS = (0.1, 0.25, 0.5, 0.75, 1.0)    # m/s. In the simulated walk the foot swings with 0.9, in fast steps with 1.2
LIKE_THE_ROBOT = 1.5                    # m/s. Only then a hanging leg feels about what the knee of the robot feels
BAR = STAND["bar"]  # with its height, and so with the hip as high over the floor as in that walk
OVERLAP = 0.012     # m that the bar's upper edge is higher than the lowest point of the sole
RUN_UP = 0.11       # m from the start to the bar
FEEL = 0.03         # m/s, to find the bar
LAG = 0.006         # m that the foot stays behind when it presses on the bar: about 50 N with the gains of a walk
SAFE = 0.05         # m that the foot goes back after a hit
ELSEWHERE = 0.003   # m that the bar may stand elsewhere than before the first hit, by the joints' angles. Felt for as
                    # slowly as the first time it is off by 0.1 mm (simulated). 1° at the hip pitch makes 4 mm
SLIPPED = 0.5       # degrees that a zero may be elsewhere after such a hit. The pins allow about 0.1. A joint that has
                    # moved the foot by 3 mm has turned by 0.7° (hip pitch) or 2° (knee)
GROWN = 0.10        # degrees of play more than before: the end. Our choice: 40 % of what a new X4 may have, 15 arcmin
ROUGH = 0.05        # degrees that two readings may differ
LESS = 0.02         # degrees less than before. No gear gets tighter, so then the gauge does not stand where it stood
NO_PLAY = 0.06      # degrees. A gear without more is rare. The motor rather measures its angle behind its gear
STRONG = 3.0        # N·m against a finger. More the board does not allow while somebody may touch the leg
TURNED = 0.1        # N·m the other way. Play shows only when the load goes from one side of the teeth to the other
BACK = 600.0        # N·m/(rad·s) with which a joint goes back to where it stood when a finger pushes it: in 0.5 s
NEAR = math.radians(0.02)       # as close as that. Less, and a gear that sticks would creep to and fro
THERE = math.radians(0.10)      # farther away the gauge is not to be believed
GAUGE = STAND["gauge"]          # m, where the gauge touches the leg. The stand's CAD program finds these places
REFUSED = 8         # pairs of pushes in a row that do not count. Then the leg lets go
WAITING = 600.0     # s without an answer while the leg stands and somebody may touch it. Then it lets go, too
SELDOM = 25         # statuses in one row of the recording, but not in a hit: two hours of readings would take 1.7 GB
Fault = msg.Fault   # why the board stops when a motor is broken, and in a hit also when the leg runs away
BROKEN = Fault.DRIVE_LOST | Fault.DRIVES_LOST | Fault.DRIVE_ERROR | Fault.SENSOR_LOST | Fault.DRIVE_NOT_LIMP
IN_A_HIT = (BROKEN | Fault.POSITION_LIMIT | Fault.OVERSPEED | Fault.JOINT_BLOCKED | Fault.BUS_OVERVOLTAGE
            | Fault.CAN_ERROR)


def options(parser) -> None:
    parser.add_argument("--bar", type=int, choices=[int(mm) for mm in BAR["hip_over_bar"]], default=45, help="mm that "
                        "the bar stands for. The hip's height says which it is (45)")
    parser.add_argument("--speeds", type=between(0.05, 1.5), nargs="+", default=list(SPEEDS), metavar="V", help="m/s, "
                        "slow ones first (0.1 0.25 0.5 0.75 1.0)")
    parser.add_argument("--hits", type=between(1, 20, int), default=2, help="how often at each speed (2)")


# --- play -------------------------------------------------------------------------------------------------------------

class Unreadable(Trouble):
    """No push of the finger counts. Between too soft and too hard there may be no room, if the gears rub a lot."""


def low_limits(s: Session, low: bool) -> None:
    """Without all flags of a calibrated motor the board itself holds the joints to 3 N·m and 20 rpm. So a mistake in
    this program cannot hurt a hand at the leg. The flag of the torque stays: without it a motor that counts peak amps
    would only give 2.1 N·m and tell of 3, and a finger that pushes rightly would be too strong for it."""
    for i, (name, node, _) in enumerate(s.board.slots):
        joint = s.book.content["joints"][name]
        message = s.book.message(i, node, str(joint["drive"]), joint["zero"])
        if low:
            message.flags &= ~msg.SlotFlag.MOTION_CONFIRMED
        s.board.calibrate(message)
    s.board.run(0.1, lambda: all((msg.SlotFlag.FULL_LIMITS in s.board.flags(i)) != low for i in range(3)))
    if any((msg.SlotFlag.FULL_LIMITS in s.board.flags(i)) == low for i in range(3)):
        raise Trouble("The board did not change its limits.")


@contextlib.contextmanager
def standing(s: Session, run: Runner) -> Iterator[None]:
    """The leg stands still behind the bar, and somebody may touch it. It moves only while nobody does."""
    def patient(*_) -> None:
        if s.board.port.now() - run.heard > WAITING:
            raise Trouble(f"Nobody has answered for {WAITING / 60:.0f} minutes, so the leg goes limp. What the motors "
                          "took so far is kept.")

    s.person.confirm("The leg stands up slowly, with 3 N·m at most, and stays 50 mm behind the bar. Nobody touches it.")
    low_limits(s, True)
    try:
        with s.armed():
            run.move.target = None
            run.wait_behind()
            run.heard = s.board.port.now()
            s.board.listeners.append(patient)
            s.person.tell("\nNow the play. The leg holds itself with 3 N·m at most, and the board makes sure of that. "
                          "You may touch it. Keep your fingers out of the joints.")
            problem = None
            try:
                try:
                    yield
                except Unreadable as found:
                    s.person.tell(str(found))
                    problem = found
                s.person.enter("Take gauge and fingers away. The leg goes limp now.")
            finally:
                s.board.listeners.remove(patient)
            if problem:
                raise problem
    except Stopped:
        s.person.tell("The board still holds the motors to 3 N·m. This gives them their strength back: python -m "
                      "trike_bench load --profile leg")
        raise
    finally:
        if s.board.state != msg.State.FAULT:        # it would refuse, and hide its reason for the stop
            low_limits(s, False)


class Upright:
    """Torque on top, with which each joint goes slowly back to where it was sent, against whatever pushes it. A joint
    that only gives way like a spring would spoil the reading: the gauge would stand at another place of the edge, and
    the program would have to take away much more than the play itself."""

    def __init__(self, move: Mover) -> None:
        self.move, self.torque, self.last = move, [0.0, 0.0, 0.0], move.board.port.now()

    def __call__(self, _: float) -> Angles:
        now = self.move.board.port.now()
        step, self.last = min(now - self.last, 0.05), now
        for i, (sent, there) in enumerate(zip(self.move.target, self.move.angles())):
            if abs(sent - there) > NEAR:
                self.torque[i] = min(max(self.torque[i] + BACK * (sent - there) * step, -STRONG), STRONG)
        return Angles(*self.torque)


# Points of the leg, from the hip pitch axis: first the way that the gauge shows or the finger pushes. m.

def knee(move: Mover, at: Angles) -> tuple[float, float]:
    """x and z of the knee."""
    return move.leg.in_plane(at.pitch, at.flexion)[0]


def thigh(move: Mover, at: Angles) -> tuple[float, float]:
    """x and z of the place on the thigh that the gauge touches."""
    x, z = knee(move, at)
    share = 1.0 + GAUGE["over_knee"] / knee(move, move.target)[1]       # the same spot, also when the leg gives way
    return share * x, share * z


def shank(move: Mover, at: Angles) -> tuple[float, float]:
    """The place on the lower leg that the gauge touches: along its stem, which stands square to the leg, and along the
    leg."""
    (knee_x, knee_z), (ankle_x, ankle_z) = move.leg.in_plane(*move.target[1:])
    long = math.hypot(knee_x - ankle_x, knee_z - ankle_z)
    x, z = (knee_x - ankle_x) / long, (knee_z - ankle_z) / long         # up the leg where it was sent
    share = GAUGE["from_ankle"] / long
    at_x, at_z = ((1.0 - share) * a + share * k for k, a in zip(*move.leg.in_plane(at.pitch, at.flexion)))
    return z * at_x - x * at_z, x * at_x + z * at_z


def toe(move: Mover, at: Angles) -> tuple[float, float]:
    """x and z of the front of the sole."""
    ankle, turned = move.leg.in_plane(at.pitch, at.flexion)[1], move.leg.tilt(at) - move.leg.tilt(move.target)
    front = 0.5 * FOOT["sole_straight"] + FOOT["sole_radius"]
    return ankle[0] + front * math.cos(turned), ankle[1] - front * math.sin(turned)


# For each joint: where the gauge stands, and how two pushes against each other load this joint and spare the other one.
# To and fro at the lower leg would load both, and with gears that rub no finger would push right: too softly for the
# knee, too hard for the hip pitch. Up and down at the front of the foot the hip pitch feels nearly nothing. So 9 to
# 11 N are right at both places for all gears that rub with 0.1 to 0.6 N·m (calculated): the weight of 1 kg.
# The gauge stands square to the edge that it touches. Askew it would also show that the edge slides along: level with
# the knee's pin the edge of the thigh slopes, and a play of 0.15° would read 0.27° (calculated)
PLACES = {
    "pitch": (thigh, f"level on the rear edge of the THIGH, on the outer plate, {1000 * GAUGE['over_knee']:.0f} mm "
              "above the pin of the knee",
              knee, 0, "Push the THIGH toward the bar, beside the pin of the knee,",
              "Push the THIGH away from the bar, beside the pin of the knee,"),
    "flexion": (shank, f"from above on the straight edge of the LOWER LEG, {1000 * GAUGE['from_ankle']:.0f} mm from "
                "the pin of the ankle, with its stem square to that edge. Not on the foot, which has a spring",
                toe, 1, "Lift the front of the FOOT straight up", "Press the front of the FOOT straight down")}


def held(rows: np.ndarray, target: Angles) -> np.ndarray | None:
    """Mean angles and torques in the last three tenths of a second. None if the leg did not stand still where it was
    sent. rows: time in µs, 3 angles, 3 torques."""
    tenths = np.array([rows[(rows[:, 0] <= rows[-1, 0] - 1e5 * i) & (rows[:, 0] >= rows[-1, 0] - 1e5 * (i + 1)), 1:]
                       .mean(axis=0) for i in range(3)])
    still = np.ptp(tenths[:, 1:3], axis=0).max() < 0.5 * THERE and np.ptp(tenths[:, 3:], axis=0).max() < TURNED
    mean = tenths.mean(axis=0)
    return mean if still and np.abs(mean[1:3] - np.array(target[1:])).max() < THERE else None


def gives(s: Session, run: Runner, joint: str) -> float:
    """Degrees that one joint gives between two pushes, without the little that the motors are off. They also tell
    whether the finger pushed as it should."""
    place, where, pushed, axis, *pushes = PLACES[joint]
    s.person.enter(f"Set the gauge {where}.")
    move, at, own = run.move, run.move.target, ("pitch", "flexion").index(joint)

    def lever(point, axis) -> float:
        """m that a point moves, x or z, for each radian of this joint."""
        return (point(move, at._replace(**{joint: getattr(at, joint) + 1e-5}))[axis] - point(move, at)[axis]) / 1e-5

    shown = lever(place, 0)
    first = math.copysign(1.0, shown * lever(pushed, axis))     # which way the first push moves the place of the gauge
    for _ in range(REFUSED):
        read, there = [], []
        for push in pushes:
            rows = []
            listen = lambda _, time, rows=rows: rows.append((time, *move.angles(), *move.torques()))    # noqa: E731
            s.board.listeners.append(listen)
            try:
                s.board.run(0.4)
                s.person.ask(f"{push} with one finger, as hard as you lift a bag of 1 kg. The leg gives way a little "
                             "and comes back. When the gauge stands still, read it, and press Enter while you still "
                             "push:")
            finally:
                s.board.listeners.remove(listen)
            run.heard = s.board.port.now()
            s.board.check(msg.State.ACTIVE)
            there.append(held(np.array(rows), at))
            if there[-1] is None:
                s.person.tell("That was too hard, or too early. A joint may hold against you with 3 N·m at most, and "
                              "it needs a second to come back. Both pushes once more, more softly, and wait until the "
                              "gauge stands still.")
                break
            read.append(1e-3 * s.person.number("Let go. What did the gauge show, in mm?", -50.0, 50.0))
            run.heard = s.board.port.now()
        else:
            felt = np.array(there)[:, 4:]                           # N·m of hip pitch and knee
            turned = [t.min() < -TURNED < TURNED < t.max() for t in felt.T]
            if joint == "flexion" and turned[0]:
                s.person.tell("That was slanting. The hip pitch felt it as well, and its play would show too. Both "
                              "pushes once more: straight up, and straight down.")
            elif not turned[own]:
                s.person.tell("That was too soft, or you let go before you pressed Enter. The leg's own weight kept "
                              "the teeth of the gear on one side, so its play did not show. Both pushes once more, a "
                              "little harder.")
            else:
                motors = place(move, Angles(*there[0][:3]))[0] - place(move, Angles(*there[1][:3]))[0]
                return math.degrees((abs(read[0] - read[1]) - first * motors) / abs(shown))
    raise Unreadable(f"{REFUSED} pairs of pushes in a row did not count.")


def play(s: Session, run: Runner) -> dict[str, float]:
    """Degrees that knee and hip pitch give while their motors stand still. The person pushes and reads a gauge."""
    return {joint: gives(s, run, joint) for joint in PLACES}


def sure(s: Session, run: Runner, hits: int, enough=lambda play: False) -> dict[str, float]:
    """The play, measured until two readings agree, because the end of the test rests on how much it grows.
    enough(play): this one reading will do."""
    seen = []
    while True:
        now = play(s, run)
        s.mark("PLAY", f"hits={hits} pitch={now['pitch']:.4f} flexion={now['flexion']:.4f}")
        s.person.tell(f"Play: hip pitch {now['pitch']:.2f}°, knee {now['flexion']:.2f}°")
        seen.append(now)
        if len(seen) == 1:
            if enough(now):
                return now
            s.person.tell("Once more from the beginning, to be sure.")
            continue
        close = min(seen[:-1], key=lambda other: max(abs(now[k] - other[k]) for k in now))
        apart = max(abs(now[k] - close[k]) for k in now)
        if apart > ROUGH:
            s.person.tell(f"These readings are {apart:.2f}° apart. The test ends when the play has grown by "
                          f"{GROWN:.2f}°, so two of them should agree better. Does the foot of the gauge stand firmly? "
                          "Did you push equally hard?")
            go_on = len(seen) >= 4 and s.person.yes("Go on all the same, and trust your ears more than these numbers?")
            run.heard = s.board.port.now()
            if not go_on:
                continue
        return {k: 0.5 * (now[k] + close[k]) for k in now}


# --- what these motors have been through ------------------------------------------------------------------------------

END = "not_taken", "why", "zero"


class Past:
    """What both motors have been through in this test. The calibration file keeps it with the serial number of each."""

    def __init__(self, s: Session) -> None:
        self.s = s
        self.joints = {joint: name for joint, (name, _, _) in zip(("pitch", "flexion"), s.board.slots[1:3])}
        self.motors = {joint: str(s.book.content["joints"][name]["drive"]) for joint, name in self.joints.items()}
        self.known = {joint: dict(s.book.drive(motor).get("stumble") or {}) for joint, motor in self.motors.items()}

    def keep(self, joints=("pitch", "flexion"), **news) -> None:
        """At once, because the next hit may be the last."""
        for joint in joints:
            self.known[joint] |= news
            self.s.book.note(self.motors[joint], "stumble", self.known[joint], self.s.log.folder)
        self.s.book.save()

    def end(self, speed: float, why: str) -> None:
        """What the leg did not take, and where its joints stood by their zeros."""
        for joint, name in self.joints.items():
            self.keep([joint], not_taken=speed, why=why, zero=self.s.book.content["joints"][name]["zero"])

    def new_zero(self, joint: str) -> float:
        """rad. Whoever has put something right at this joint, or wants to know whether it has slipped, takes its zero
        again. No two of them are alike to the last digit."""
        zero = self.s.book.content["joints"][self.joints[joint]]["zero"]
        if zero == self.known[joint].get("zero"):
            raise Trouble(f"Since then nobody has taken the zero of {self.joints[joint]}, and that joint may stand "
                          "elsewhere now. First, in setup A with the pins: python -m trike_bench zero --profile leg")
        return zero

    def bar_or_joint(self) -> None:
        """In the last hit something had moved. The zeros of before and after it tell whether it was a joint."""
        zeros = {joint: self.new_zero(joint) for joint, known in self.known.items() if known.get("why") == "moved"}
        turned = {joint: math.degrees(math.remainder(zero - self.known[joint]["zero"], math.tau))
                  for joint, zero in zeros.items()}
        slipped = [f"The zero of {self.joints[joint]} is {by:+.1f}° elsewhere than before the last hit"
                   for joint, by in turned.items() if abs(by) > SLIPPED]
        for joint, zero in zeros.items():
            if slipped:
                self.known[joint] |= {"why": "slip", "zero": zero}
                self.s.book.drive(self.motors[joint])["stumble"] = self.known[joint]
            else:
                self.known[joint] = {k: v for k, v in self.known[joint].items() if k not in END}
        if slipped:
            self.s.book.save()
            raise Trouble(f"{'. '.join(slipped)}. So this joint has slipped: its crank on the shaft, its link in the "
                          "screws, or a tooth of its gear. THE LEG DID NOT TAKE THIS HIT. Put it right, then take the "
                          "zero once more, and start again.")
        self.s.person.tell("The zeros are where they were before the last hit. So it was the bar or the stand.")

    def ask(self) -> None:
        """What a motor did not take counts until somebody has done something about it."""
        if any(known.get("why") == "moved" for known in self.known.values()):
            self.bar_or_joint()
        end = next((known for known in self.known.values() if "not_taken" in known), None)
        if not end:
            return
        self.s.person.tell(f"On {end.get('date', 'some day')} the motors {' and '.join(self.motors.values())} did not "
                           f"take {end['not_taken']:g} m/s: {reasons(end['why'])}.")
        since = self.s.person.choose(
            "What has been done since? gear: a motor has got new gears, and the zero has been taken again. other: the "
            "cause was something else, such as a plug or a screw, and it is put right. nothing: nothing yet",
            ["gear", "other", "nothing"])
        if since == "nothing":
            raise Trouble("Then this leg has given its answer. Hitting it again would only hide it. If you put another "
                          "motor in, do `direction` and `zero`, and the test begins anew for that one.")
        new = since == "gear" and self.s.person.choose(
            f"Which motor has got new gears? pitch: {self.motors['pitch']}, at the hip pitch. knee: "
            f"{self.motors['flexion']}. both: each of them. The other one keeps the play of its first hit",
            ["pitch", "knee", "both"])
        for joint, name in (("pitch", "pitch"), ("flexion", "knee")):
            if new in (name, "both") or end["why"] == "slip":
                self.new_zero(joint)
            self.known[joint] = {} if new in (name, "both") else {
                k: v for k, v in self.known[joint].items() if k not in END}

    def compare(self, today: dict[str, float]) -> dict[str, float]:
        """The play before the very first hit of each motor. For a motor that has never been hit that is today's."""
        for joint, play in today.items():
            if "first_play" not in self.known[joint]:
                if "fastest_hit" in self.known[joint]:
                    self.s.person.tell(f"The motor {self.motors[joint]} has been hit before, and nobody measured its "
                                       "play then. So only what grows from today on shows.")
                self.keep([joint], first_play=play, first_date=self.s.log.about["date"][:10])
        return {joint: float(self.known[joint]["first_play"]) for joint in today}


def shows_play(s: Session, motors: Iterable[str]) -> bool:
    """Whether these motors measure their angle in front of their gears, as far as `gear` of the motor rig knows. All
    motors of a model are built alike, so what one of them has shown counts for the others."""
    folders = s.log_folder, s.log_folder.parent / str(s.book.content.get("motors_from") or "")
    found = [r for folder in folders for r in older(folder, "gear", s.book.marks()) if "reads" in r.result]
    for motor in motors:
        same = ([r for r in found if r.about["drive"]["serial"] == motor]
                or [r for r in found if r.about["drive"].get("model") == s.book.drive(motor)["model"]])
        if same and same[-1].result["reads"] == "output":
            return False
    return True


def words(details: str) -> dict:
    return {k: v if k in ("sound", "why") or k.endswith("since") else float(v)
            for k, v in (w.split("=") for w in details.split())}


# --- the hit ----------------------------------------------------------------------------------------------------------

class Runner:
    def __init__(self, s: Session, gap: float) -> None:
        self.s, self.move = s, Mover(s, "walk")
        self.z = -gap - OVERLAP + SOLE_DROP     # of the ankle, from the hip pitch axis
        # Front of the round sole at the height of the bar's edge, seen from the ankle
        up = FOOT["sole_radius"] - OVERLAP
        self.toe = 0.5 * FOOT["sole_straight"] + math.sqrt(FOOT["sole_radius"] ** 2 - up ** 2)
        self.contact = math.nan                 # x of the ankle when the sole touches the bar, before the first hit
        self.heard = math.inf                   # s, the clock when somebody has given the last answer

    def slow(self) -> bool:
        """The foot was on its way, and something stopped it."""
        now = self.move.foot_speed()
        self.fastest = max(self.fastest, now)
        return self.fastest > 0.7 * self.speed and now < 0.4 * self.speed

    def behind(self) -> bool:
        """The foot stays behind where it was sent."""
        there = self.move.leg.in_plane(self.move.target.pitch, self.move.target.flexion)[1][0]
        return there - self.here() > LAG

    def find(self, expected: float) -> float:
        """Feels for the bar, slowly, from far behind. x of the ankle when the sole touches it, by the joints' angles.
        NaN if there is none."""
        start, end = expected - RUN_UP, expected + 0.05
        self.move.to(self.move.reach(start, self.z))
        way = lambda t: self.move.reach(start + FEEL * t, self.z)               # noqa: E731
        found = self.move.path((end - start) / FEEL, way, until=self.behind, name="FEEL")
        place = self.here() if found else math.nan
        self.back()
        return place

    def here(self) -> float:
        at = self.move.angles()
        return self.move.leg.in_plane(at.pitch, at.flexion)[1][0]

    def back(self) -> None:
        """Away from the bar at once."""
        x = self.here()
        self.move.target = self.move.angles()
        self.move.to(self.move.reach(x - SAFE, self.z), fastest=1.5)

    def wait_behind(self) -> None:
        """To the place where the play is measured. The limp leg hangs behind the bar, so nothing is in the way."""
        self.move.to(self.move.reach(self.contact - SAFE, self.z))
        self.move.stay(1.5, Upright(self.move))

    def hit(self, speed: float) -> dict:
        """Speeds up over the first part of the way and keeps the speed until something stops the foot."""
        start, even = self.contact - RUN_UP, 0.02
        rise = 2.0 * (RUN_UP - even) / speed                # s of steady acceleration
        self.move.to(self.move.reach(start, self.z))
        self.move.stay(0.6)
        self.s.log.every = 1

        def way(t: float) -> Angles:
            x = 0.5 * speed / rise * t * t if t < rise else 0.5 * speed * rise + speed * (t - rise)
            return self.move.reach(min(start + x, self.contact + 0.03), self.z)

        self.speed, self.fastest = speed, 0.0
        self.s.mark("RUN", f"speed={speed:g}")
        struck = self.move.path(rise + (even + 0.03) / speed + 0.05, way, until=self.slow)
        found = {"wanted": speed, "speed": self.fastest, "at": self.here() - self.contact, "struck": struck}
        self.s.mark("HIT" if struck else "MISSED", f"speed={self.fastest:.3f} at_mm={1000 * found['at']:.1f}")
        self.back()
        self.s.log.every = SELDOM
        return found


class Over(Exception):
    """The leg has given its answer."""


def damage(s: Session, past: Past, speed: float, cause: str) -> None:
    past.end(speed, cause)
    s.mark("DAMAGE", f"speed={speed:g} why={cause}")
    s.person.tell("THAT IS THE END OF THE TEST. Red button, OUTPUT off, BUS LIVE dark. Then look for the damage, and "
                  "leave the leg as it is.")
    raise Over


def in_its_place(s: Session, past: Past, speed: float, moved: float) -> None:
    """A crank that turns on its shaft, a link in its screws or a gear that skips a tooth makes no play and perhaps no
    noise. But from then on the joint stands elsewhere than its motor believes, and so does the bar. moved: m by which
    it does, NaN if the foot does not find it any more."""
    if abs(moved) <= ELSEWHERE:
        return
    past.end(speed, "moved")
    s.mark("MOVED", f"speed={speed:g} mm={1000 * moved:.1f}")
    where = "THE FOOT DOES NOT FIND THE BAR ANY MORE" if math.isnan(moved) else (
        f"THE BAR SEEMS TO STAND {abs(1000 * moved):.0f} mm {'FARTHER AWAY' if moved > 0 else 'NEARER'} THAN BEFORE "
        "THE FIRST HIT")
    raise Trouble(f"{where}. Either the bar, the carriage or the stand has moved, or a joint has: a crank on its "
                  "shaft, a link in its screws, a tooth of a gear. The gauge would not show that, so the test ends "
                  "here. Red button, OUTPUT off, BUS LIVE dark, then look at all of them. Then take the zero, in setup "
                  "A with the pins: python -m trike_bench zero --profile leg. The next `stumble` compares it with the "
                  "old one and says whether it was a joint. If so, the leg did not take this hit.")


@contextlib.contextmanager
def judged(s: Session, past: Past, speed: float, surely: Fault) -> Iterator[None]:
    """When a motor breaks, the board stops by itself. From the first hit on that is an answer, not an accident. For
    other reasons than `surely` the person has to say what it was."""
    try:
        yield
    except Stopped as stop:
        s.person.tell(str(stop))
        if not stop.faults & surely and not s.person.yes(
                "Did the leg do or sound anything that it has not done before? y also if you pressed the button "
                "because of it."):
            raise
        damage(s, past, speed, "+".join(names(Fault, stop.faults)) or "INTERNAL")


def measure(s: Session, o) -> None:
    if sorted(o.speeds) != list(o.speeds):
        raise Trouble("The speeds go from slow to fast.")
    person, wanted = s.person, BAR["hip_over_bar"][str(o.bar)]
    with leg.hands(s):
        gap = 1e-3 * person.number(f"How many mm is the middle of the hip pitch axis above the upper edge of the bar? "
                                   f"For a bar of {o.bar} mm it should be {1000 * wanted:.0f}.", 1000 * wanted - 15,
                                   1000 * wanted + 15)
        front = 1e-3 * person.number("How many mm is the bar's near side in front of that axis? It should be "
                                     f"{1000 * BAR['near_side_x']:.0f}.", 0.0, 80.0)
    leg.check(s)
    past = Past(s)
    past.ask()
    person.confirm(f"The foot runs against the bar, {len(o.speeds) * o.hits} times, up to {o.speeds[-1]:g} m/s. This "
                   "may break the gear of a motor. The hip is screwed to the posts, the bar to the frame, both clamps "
                   "hold the stand. The clear sheet is in place. Everybody stands behind it and wears safety glasses.")
    s.record("D", every=SELDOM, bar=o.bar, gap=gap, speeds=o.speeds, hits=o.hits, motors=past.motors)
    run = Runner(s, gap)
    with s.armed():
        run.move.target = None
        run.contact = run.find(front - run.toe)
    if math.isnan(run.contact):
        raise Trouble(f"The foot found no bar about {1000 * front:.0f} mm in front of the hip. Is it screwed on? Is "
                      "the hip at the height of setup D?")
    person.tell(f"The bar is {1000 * (run.contact + run.toe):.0f} mm in front of the hip.")
    with contextlib.suppress(Over):
        hits(s, o, run, past)


def blind(s: Session, why: str) -> bool:
    """From here on nobody measures the play. Returns False: it is not seen."""
    s.mark("BLIND", f"why={why}")
    s.person.tell({"gears": "These motors measure their angle behind their gears, so nobody can tell the play from "
                            "outside. ", "finger": ""}[why]
                  + "Your ears, your hands and the motors' own errors have to decide.")
    return False


def hits(s: Session, o, run: Runner, past: Past) -> None:
    first = {joint: known["first_play"] for joint, known in past.known.items() if "first_play" in known}
    seen, count = shows_play(s, past.motors.values()), 0

    def grown(now: dict[str, float]) -> float:
        return max(now[joint] - first[joint] for joint in now)

    def clear(now: dict[str, float]) -> bool:
        """This one reading will do: it is neither close to the end of the test nor less than there can be."""
        return len(first) == 2 and all(-LESS <= now[joint] - first[joint] <= ROUGH for joint in now)

    def without_gauge() -> bool:
        if s.person.choose("What now? without: go on without the gauge, then ears, hands and the motors' own errors "
                           "decide. end: this is enough for today", ["without", "end"]) == "end":
            raise Trouble("It ends here. What the motors took so far is kept.")
        return blind(s, "finger")

    if not seen:
        blind(s, "gears")
    else:
        try:
            with standing(s, run):
                today = sure(s, run, 0, clear)
        except Unreadable:
            seen = without_gauge()
        else:
            first = past.compare(today)
            seen = max(*today.values(), *first.values()) > NO_PLAY or blind(s, "gears")
    if seen:
        s.mark("FIRST", " ".join(f"{k}={first[k]:.4f} {k}_since={past.known[k].get('first_date', '?')}" for k in first))
        if grown(today) > GROWN:
            damage(s, past, max(known.get("fastest_hit", 0.0) for known in past.known.values()), "play")
    speeds = [speed for speed in o.speeds for _ in range(o.hits)]
    for speed in speeds:
        s.person.confirm(f"Hit {count + 1} at {speed:g} m/s, and then slowly to the bar once more: does it still stand "
                         "where it stood? Nobody is near the leg.")
        for joint, known in past.known.items():
            past.keep([joint], fastest_hit=max(speed, known.get("fastest_hit", 0.0)))
        with judged(s, past, speed, IN_A_HIT), leg.clamp_watched(s), s.armed():
            run.move.target = None
            found = run.hit(speed)
            moved = run.find(run.contact) - run.contact if found["struck"] else math.nan
        in_its_place(s, past, speed, moved)
        count += 1
        s.person.tell(f"Hit with {found['speed']:.2f} m/s.")
        with leg.hands(s, back=seen or count < len(speeds)):
            sound = s.person.choose("How did it sound, and how does the leg feel? same: as before. new: a new noise, a "
                                    "rough or loose joint, a screw that moved", ["same", "new"])
            s.mark("TOOK", f"hits={count} speed={speed:g} sound={sound}")
            if sound == "new":
                damage(s, past, speed, "sound")
        if seen:
            try:
                with judged(s, past, speed, BROKEN), standing(s, run):
                    now = sure(s, run, count, clear)
            except Unreadable:
                seen = without_gauge()
                continue
            s.person.tell(f"That is hip pitch {now['pitch'] - first['pitch']:+.2f}° and knee "
                          f"{now['flexion'] - first['flexion']:+.2f}° against the first time.")
            if grown(now) > GROWN:
                damage(s, past, speed, "play")


def reasons(cause: str) -> str:
    own = {"play": f"the play of a joint grew by more than {GROWN:.2f}°", "sound": "it sounded or felt different",
           "slip": "a joint had slipped"}
    return " and ".join(own.get(word) or why(Fault[word]) for word in cause.split("+"))


def analyze(run: Run) -> dict:
    settings, took = run.about["settings"], [words(d) for _, d in run.marks("TOOK")]
    plays = [words(d) for _, d in run.marks("PLAY")]
    first = next((words(d) for _, d in run.marks("FIRST")), None)
    ended = next((words(d) for _, d in run.marks("DAMAGE")), None)
    moved = next((words(d) for _, d in run.marks("MOVED")), None)       # the bar, or a joint, in a hit
    if not took and not ended and not moved:
        return {"good": False, "why": ["it did not come to the first hit"]}
    peaks = []
    for (begin, _), (hit, details) in zip(run.marks("RUN"), run.marks("HIT")):
        around = (run["t_us"] > hit - 100_000) & (run["t_us"] < hit + 150_000)
        peaks.append({"speed": words(details)["speed"],
                      "current_A": {n: float(np.abs(run["current_A"][around & (run["joint"] == n)]).max())
                                    for n in dict.fromkeys(run["joint"])}, "seconds": (hit - begin) * 1e-6})
    after = [hit | next(({k: p[k] - first[k] for k in ("pitch", "flexion")} for p in reversed(plays)
                         if first and p["hits"] == hit["hits"]), {}) for hit in took]
    wanted, last = len(settings["speeds"]) * settings["hits"], ended or moved
    good = bool(ended) or len(took) == wanted
    return {"good": good, "why": [] if good else [f"it ended after {len(took)} of {wanted} hits"],
            "bar_mm": settings["bar"], "motors": settings["motors"], "first_play": first,
            "play_today": next((p for p in reversed(plays) if p["hits"] == 0), None), "after": after, "hits": peaks,
            "blind": next((words(d)["why"] for _, d in run.marks("BLIND")), None),
            "survived": max((h["speed"] for h in took if not last or h["speed"] < last["speed"]), default=0.0),
            "ended_by": ended, "moved": moved,
            "bus_rise_V": max((words(d)["rise"] for _, d in run.marks("BUS")), default=None)}


def say(r: dict) -> list[str]:
    if "motors" not in r:
        return ["No result."]
    lines, first, today = [], r["first_play"], r["play_today"]
    if first:
        lines.append(f"Play before the very first hit: hip pitch {first['pitch']:.2f}° ({first['pitch_since']}), knee "
                     f"{first['flexion']:.2f}° ({first['flexion_since']}). When this run began: hip pitch "
                     f"{today['pitch']:.2f}°, knee {today['flexion']:.2f}°.")
    if r["bus_rise_V"] is not None:
        lines.append(f"The bus voltage rose by {r['bus_rise_V']:.1f} V at most.")
    if r["blind"]:
        lines.append(f"The play could {'no longer' if first else 'not'} be measured: "
                     + ("these motors measure their angle behind their gears." if r["blind"] == "gears" else
                        "no push with the finger counted."))
    for h in r["after"]:
        more = f"hip pitch {h['pitch']:+.2f}°, knee {h['flexion']:+.2f}°, " if "pitch" in h else ""
        lines.append(f"{h['hits']:3.0f}. {h['speed']:.2f} m/s: {more}sound {h['sound']}")
    end = r["ended_by"]
    if end:
        lines.append(f"THE LEG DID NOT TAKE {end['speed']:g} m/s: {reasons(end['why'])}."
                     + (f" It took {r['survived']:g} m/s." if r["survived"] else ""))
        lines.append("The robot stumbles harder than this leg. It would break its gears. Change something before you "
                     "order more X4: a softer sole, a rod that gives, a larger motor.")
        return lines
    lines.append(f"The leg took {len(r['after'])} hits up to {r['survived']:g} m/s on a bar of {r['bar_mm']} mm.")
    if r["moved"]:
        lines.append(f"In a hit at {r['moved']['speed']:g} m/s the bar, the stand or a joint moved. Only `zero` tells "
                     "whether it was a joint.")
    if not r["good"]:
        lines.append("The test did not come to its end, so it does not say what the leg takes.")
    elif r["survived"] < LIKE_THE_ROBOT:
        lines.append("The robot stumbles harder than this leg: a body pushes behind it. Only at 1.5 m/s this knee "
                     "feels about what it feels there (simulated). If you are ready to lose a motor: --speeds 1.25 1.5")
    else:
        lines.append("That is about what the knee of the robot feels when it stumbles (simulated). A foot that lands "
                     "on the bar with the weight of the robot is harder still, and so are the hits of a front leg.")
    return lines
