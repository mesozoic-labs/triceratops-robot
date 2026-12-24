"""stumble: the leg's last test. Its foot runs against a fixed bar, first slowly, then as fast as in a walk (setup D).

When a foot hits a bar, the gears of knee and hip pitch feel two to five times what their maker allows for a moment
(simulated, cad/stand/README.md). Nobody publishes what they survive. So one leg finds out, before the motors of the
other three are ordered. After each hit you measure the play of both joints. The test may cost a motor.
"""

from __future__ import annotations

import math

import numpy as np

from . import leg
from . import link_messages as msg
from .board import Trouble
from .kinematics import FOOT, SOLE_DROP, Angles
from .legmove import Mover
from .log import Run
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
GROWN = 0.10        # degrees of play more than before: the end. Our choice: 40 % of what a new X4 may have, 15 arcmin
ROUGH = 0.05        # degrees that two readings before the first hit may differ
FINGER = 10.0       # N with which the person pushes at the leg
ABOVE = 0.020       # m over the bolt of the ankle: there the gauge touches the lower leg, as in cad/stand/README.md


def options(parser) -> None:
    parser.add_argument("--bar", type=int, choices=[int(mm) for mm in BAR["hip_over_bar"]], default=45, help="mm that "
                        "the bar stands for. The hip's height says which it is (45)")
    parser.add_argument("--speeds", type=between(0.05, 1.5), nargs="+", default=list(SPEEDS), metavar="V", help="m/s, "
                        "slow ones first (0.1 0.25 0.5 0.75 1.0)")
    parser.add_argument("--hits", type=between(1, 20, int), default=2, help="how often at each speed (2)")


# --- play -------------------------------------------------------------------------------------------------------------

def low_limits(s: Session, low: bool) -> None:
    """Without the flags of a calibrated motor the board itself holds all joints to 3 N·m and 20 rpm. So a mistake in
    this program cannot hurt a hand at the leg."""
    for i, (name, node, _) in enumerate(s.board.slots):
        joint = s.book.content["joints"][name]
        message = s.book.message(i, node, str(joint["drive"]), joint["zero"])
        if low:
            message.flags &= ~(msg.SlotFlag.TORQUE_CONFIRMED | msg.SlotFlag.MOTION_CONFIRMED)
        s.board.calibrate(message)
    s.board.run(0.1, lambda: all((msg.SlotFlag.FULL_LIMITS in s.board.flags(i)) != low for i in range(3)))
    if any((msg.SlotFlag.FULL_LIMITS in s.board.flags(i)) == low for i in range(3)):
        raise Trouble("The board did not change its limits.")


def thigh(move: Mover, at: Angles) -> tuple[float, float]:
    """x and z of the knee, from the hip pitch axis."""
    return move.leg.in_plane(at.pitch, at.flexion)[0]


def shank(move: Mover, at: Angles) -> tuple[float, float]:
    """x and z of the second place of the gauge."""
    knee, ankle = move.leg.in_plane(at.pitch, at.flexion)
    rest = move.leg.in_plane(*move.target[1:])          # the same spot of the leg, also when it gives way
    share = ABOVE / (rest[0][1] - rest[1][1])
    return ankle[0] + share * (knee[0] - ankle[0]), ankle[1] + share * (knee[1] - ankle[1])


def measure_play(s: Session, run: Runner) -> dict[str, float]:
    """Degrees that knee and hip pitch give while their motors stand still. The person pushes and reads a gauge, the
    motors tell how far they gave way themselves, and that is taken off."""
    move, gives = run.move, []
    low_limits(s, True)
    try:
        with s.armed():
            move.target = None
            run.wait_behind()
            s.person.tell("\nNow the play. The leg holds itself with 3 N·m at most, and the board makes sure of that. "
                          "You may touch it. Keep your fingers out of the joints.")
            for place, where in ((thigh, "on the rear edge of the THIGH, as high as the bolt of the knee"),
                                 (shank, "on the rear edge of the LOWER LEG, 20 mm above the bolt of the ankle. Not on "
                                         "the foot, which has a spring")):
                s.person.enter(f"Set the gauge {where}.")
                read = []
                for way in ("toward the bar", "away from the bar"):
                    mm = s.person.number(f"Push there {way} with one finger, about as hard as you lift a bag of 1 kg, "
                                         "and keep pushing. What does the gauge show, in mm?", -50.0, 50.0)
                    read.append((mm / 1000.0, place(move, move.angles())[0]))
                (front, motors_front), (back, motors_back) = read
                # Pushing toward the bar moves the leg toward the bar, on whichever side the gauge stands
                gives.append(abs(front - back) - (motors_front - motors_back))
            at = move.angles()
    finally:
        low_limits(s, False)
    high, low = thigh(move, at)[1], shank(move, at)[1]
    pitch = gives[0] / -high
    return {"pitch": math.degrees(pitch), "flexion": math.degrees((gives[1] + pitch * low) / (high - low))}


# --- the hit ----------------------------------------------------------------------------------------------------------

class Runner:
    def __init__(self, s: Session, gap: float) -> None:
        self.s, self.move = s, Mover(s, "walk")
        self.z = -gap - OVERLAP + SOLE_DROP     # of the ankle, from the hip pitch axis
        # Front of the round sole at the height of the bar's edge, seen from the ankle
        up = FOOT["sole_radius"] - OVERLAP
        self.toe = 0.5 * FOOT["sole_straight"] + math.sqrt(FOOT["sole_radius"] ** 2 - up ** 2)
        self.contact = math.nan                 # x of the ankle when the sole touches the bar

    def slow(self) -> bool:
        """The foot was on its way, and something stopped it."""
        now = self.move.foot_speed()
        self.fastest = max(self.fastest, now)
        return self.fastest > 0.7 * self.speed and now < 0.4 * self.speed

    def behind(self) -> bool:
        """The foot stays behind where it was sent."""
        there = self.move.leg.in_plane(self.move.target.pitch, self.move.target.flexion)[1][0]
        return there - self.here() > LAG

    def find(self, expected: float) -> None:
        """Feels for the bar, from far behind."""
        start, end = expected - RUN_UP, expected + 0.05
        self.move.to(self.move.reach(start, self.z))
        way = lambda t: self.move.reach(start + FEEL * t, self.z)               # noqa: E731
        if not self.move.path((end - start) / FEEL, way, until=self.behind, name="FEEL"):
            self.back()
            raise Trouble(f"The foot found no bar between {1000 * start:.0f} and {1000 * end:.0f} mm in front of the "
                          "hip. Is it screwed on? Is the hip at the height of setup D?")
        self.contact = self.here()
        self.back()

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
        self.move.stay(0.5)

    def hit(self, speed: float) -> dict:
        """Speeds up over the first part of the way and keeps the speed until something stops the foot."""
        start, even = self.contact - RUN_UP, 0.02
        rise = 2.0 * (RUN_UP - even) / speed                # s of steady acceleration
        self.move.to(self.move.reach(start, self.z))
        self.move.stay(0.6)

        def way(t: float) -> Angles:
            x = 0.5 * speed / rise * t * t if t < rise else 0.5 * speed * rise + speed * (t - rise)
            return self.move.reach(min(start + x, self.contact + 0.03), self.z)

        self.speed, self.fastest = speed, 0.0
        self.s.mark("RUN", f"speed={speed:g}")
        struck = self.move.path(rise + (even + 0.03) / speed + 0.05, way, until=self.slow)
        found = {"wanted": speed, "speed": self.fastest, "at": self.here() - self.contact, "struck": struck}
        self.s.mark("HIT" if struck else "MISSED", f"speed={self.fastest:.3f} at_mm={1000 * found['at']:.1f}")
        self.back()
        return found


def before(s: Session, run: Runner) -> dict[str, float]:
    """The play before the first hit. It is measured until two readings agree, because the end of the test rests on
    how much it grows."""
    seen = []
    while True:
        play = measure_play(s, run)
        s.mark("PLAY", f"hits=0 pitch={play['pitch']:.4f} flexion={play['flexion']:.4f}")
        s.person.tell(f"Play before the first hit: hip pitch {play['pitch']:.2f}°, knee {play['flexion']:.2f}°")
        seen.append(play)
        apart = max(abs(seen[-1][k] - seen[-2][k]) for k in play) if len(seen) > 1 else math.nan
        if apart <= ROUGH:
            break
        if len(seen) == 1:
            s.person.tell("Once more from the beginning, to see how well it can be read at all.")
            continue
        s.person.tell(f"These two readings are {apart:.2f}° apart. The test ends when the play has grown by "
                      f"{GROWN:.2f}°, so they should agree better. Does the foot of the gauge stand firmly? Did you "
                      "push equally hard?")
        if len(seen) >= 4 and s.person.yes("Go on all the same, and trust your ears more than these numbers?"):
            break
    return {k: 0.5 * (seen[-1][k] + seen[-2][k]) for k in play}


def measure(s: Session, o) -> None:
    if sorted(o.speeds) != list(o.speeds):
        raise Trouble("The speeds go from slow to fast.")
    s.power()
    leg.check(s)
    person, wanted = s.person, BAR["hip_over_bar"][str(o.bar)]
    gap = 1e-3 * person.number(f"How many mm is the middle of the hip pitch axis above the upper edge of the bar? For "
                               f"a bar of {o.bar} mm it should be {1000 * wanted:.0f}.", 1000 * wanted - 15,
                               1000 * wanted + 15)
    front = 1e-3 * person.number("How many mm is the bar's near side in front of that axis? It should be "
                                 f"{1000 * BAR['near_side_x']:.0f}.", 0.0, 80.0)
    person.confirm(f"The foot runs against the bar, {len(o.speeds) * o.hits} times, up to {o.speeds[-1]:g} m/s. This "
                   "may break the gear of a motor. The hip is screwed to the posts, the bar to the frame, both clamps "
                   "hold the stand. The clear sheet is in place. Everybody stands behind it and wears safety glasses.")
    s.record("D", bar=o.bar, gap=gap, speeds=o.speeds, hits=o.hits)
    run = Runner(s, gap)
    with s.armed():
        run.move.target = None
        run.find(front - run.toe)
    person.tell(f"The bar is {1000 * (run.contact + run.toe):.0f} mm in front of the hip.")
    first = before(s, run)
    count = 0
    for speed in o.speeds:
        for _ in range(o.hits):
            person.confirm(f"Hit {count + 1} at {speed:g} m/s. Nobody is near the leg.")
            with s.armed():
                run.move.target = None
                found = run.hit(speed)
            if not found["struck"]:
                raise Trouble("The foot met no bar this time. Has it come loose? Has the stand moved?")
            count += 1
            person.tell(f"Hit with {found['speed']:.2f} m/s.")
            broken = sorted({e.name for slot in s.board.status.slots[:3] for e in msg.DriveError(slot.drive_errors)})
            noise = person.choose("How did it sound, and how does the leg feel? same: as before. new: a new noise, a "
                                  "rough or loose joint, a screw that moved", ["same", "new"])
            play = measure_play(s, run)
            s.mark("PLAY", f"hits={count} pitch={play['pitch']:.4f} flexion={play['flexion']:.4f} speed={speed:g} "
                           f"heard={noise} errors={'+'.join(broken) or 'none'}")
            more = {k: play[k] - first[k] for k in play}
            person.tell(f"Play: hip pitch {play['pitch']:.2f}° ({more['pitch']:+.2f}), knee {play['flexion']:.2f}° "
                        f"({more['flexion']:+.2f})")
            if broken or noise == "new" or max(more.values()) > GROWN:
                person.tell("THAT IS THE END OF THE TEST. Leave the leg as it is and look for the damage.")
                return


def analyze(run: Run) -> dict:
    plays = [{k: (v if k in ("heard", "errors") else float(v)) for k, v in (w.split("=") for w in d.split())}
             for _, d in run.marks("PLAY")]
    start, after = [p for p in plays if p["hits"] == 0][-2:], [p for p in plays if p["hits"] > 0]
    if len(start) < 2 or not after:
        return {"good": False, "why": ["it did not come to the first hit"]}
    zero = {k: float(np.mean([p[k] for p in start])) for k in ("pitch", "flexion")}
    read = max(abs(start[0][k] - start[1][k]) for k in zero)
    peaks = []
    for (begin, _), (hit, details) in zip(run.marks("RUN"), run.marks("HIT")):
        around = (run["t_us"] > hit - 100_000) & (run["t_us"] < hit + 150_000)
        peaks.append({"speed": float(dict(w.split("=") for w in details.split())["speed"]),
                      "current_A": {n: float(np.abs(run["current_A"][around & (run["joint"] == n)]).max())
                                    for n in dict.fromkeys(run["joint"])}, "seconds": (hit - begin) * 1e-6})
    bad = [p for p in after if p["heard"] == "new" or p["errors"] != "none"
           or max(p[k] - zero[k] for k in zero) > GROWN]
    wanted = len(run.about["settings"]["speeds"]) * run.about["settings"]["hits"]
    survived = [p["speed"] for p in after if not bad or p["speed"] < bad[0]["speed"]]
    return {"good": bool(bad) or len(after) == wanted, "why": [] if bad or len(after) == wanted else [
        f"it ended after {len(after)} of {wanted} hits"], "bar_mm": run.about["settings"]["bar"], "play_before": zero,
        "read_twice_differs": read, "after": after, "hits": peaks, "survived": max(survived, default=0.0),
        "ended_by": bad[0] if bad else None}


def say(r: dict) -> list[str]:
    if "after" not in r:
        return ["No result."]
    lines = [f"Play before: hip pitch {r['play_before']['pitch']:.2f}°, knee {r['play_before']['flexion']:.2f}°. Two "
             f"readings differed by {r['read_twice_differs']:.2f}°."]
    lines += [f"{p['hits']:3.0f}. {p['speed']:.2f} m/s: hip pitch {p['pitch'] - r['play_before']['pitch']:+.2f}°, knee "
              f"{p['flexion'] - r['play_before']['flexion']:+.2f}°, sound {p['heard']}, errors {p['errors']}"
              for p in r["after"]]
    if r["ended_by"]:
        lines.append(f"THE LEG DID NOT TAKE {r['ended_by']['speed']:g} m/s. "
                     + (f"It took {r['survived']:g} m/s." if r["survived"] else "That was the slowest."))
    else:
        lines.append(f"The leg took {len(r['after'])} hits up to {r['survived']:g} m/s on a bar of {r['bar_mm']} mm.")
    if r["ended_by"]:
        lines.append("The robot stumbles harder than this leg. It would break its gears. Change something before you "
                     "order more X4: a softer sole, a rod that gives, a larger motor.")
    elif r["survived"] < LIKE_THE_ROBOT:
        lines.append("The robot stumbles harder than this leg: a body pushes behind it. Only at 1.5 m/s this knee "
                     "feels about what it feels there (simulated). If you are ready to lose a motor: --speeds 1.25 1.5")
    else:
        lines.append("That is about what the knee of the robot feels when it stumbles (simulated). A foot that lands "
                     "on the bar with the weight of the robot is harder still, and so are the hits of a front leg.")
    return lines


