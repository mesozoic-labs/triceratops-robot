# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Breaks every wire, contact and board of the stop circuit, one at a time, and looks if a stop still cuts the power.

    python -m electrical.stop_model            summary of all single failures, for both settings of the stop relay
    python -m electrical.stop_model -v         one line for each failure

The circuit comes from wiring.yaml, so a wrong wire there shows up here. Relays, the supervisor board and the Teensy are
modeled as logic with switching times. Where the behavior of the stop relay's own electronics is not known, the model
takes the worse case. Failures inside the stop relay other than a welded contact are the maker's business: it is a
certified part. With a welded contact it does not start again (maker, from a search summary of its manual).
Where a short brings 48 V to the 24 V side, the model lets everything there live on, which is worse for a stop than a
dead relay. Shorts on the circuit board, terminals included, are tried by electrical/pcb/shorts.py.
"""

from __future__ import annotations

import re
import sys
from collections.abc import Iterator
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field

from electrical import calc
from electrical.netlist import SIDES, Wiring, load_wiring, split
from robot.definition import ROOT

STEP = 0.005                        # s
SIT = calc.ROBOT["control"]["sit_time"]
SILENCE = calc.ROBOT["control"]["drive_timeout"]            # s, a drive without commands stops by itself after it
SETUP = "leg"                       # the wiring in wiring.yaml. Both settings below use it
# s, what the two switches of the stop relay are set to. On the stand a stop cuts the power at once: a leg that has
# caught a hand must stop pushing whatever its program does. The robot has to sit down first, or it falls.
DELAY = {"stand": 0.0, "robot": 1.5}
RELAY_TIME = {"contactor": (0.063, 0.024), "relay4": (0.015, 0.010)}        # s, to close and to open (maker)
START_TIME = 0.33                   # s, longest time from START to the relay's contacts (maker)
FIRMWARE = (ROOT / "firmware/core/src/controller.cpp").read_text(encoding="utf-8")
# s after a stop, and after the permit has gone: then the contactors must be open
STOP_OPENS, PERMIT_OPENS = (float(re.search(rf" k{name}Opens = ([\d.]+)F;", FIRMWARE)[1])
                            for name in ("Contactor", "Permit"))
MINUS = ("IO.0V", "IO.0V2")


@dataclass(frozen=True)
class Failure:
    """One thing that is broken. Everything else works."""

    text: str
    kind: str                                               # wire, contact, relay, supply, short, board, computer
    cut: int = 0                                            # this wire is broken
    joined: tuple[tuple[str, str], ...] = ()                # always joined: welded contacts and shorts
    parted: tuple[tuple[str, str], ...] = ()                # never joined
    stuck: dict[str, bool] = field(default_factory=dict, hash=False)        # an armature or a signal that stays


@dataclass
class Result:
    failure: Failure
    demand: str
    ran: bool                       # power was on before the failure came
    cut_by_failure: bool            # the failure itself cut the power
    seconds: float | None           # from the demand to the cut. None: never
    came_back: bool                 # power returned without START after the demand was over
    flickered: bool                 # the same after a demand of less than half a second, until the delay was over
    starts_again: bool              # START works after the demand is over, with the failure still there


# What can ask for a stop, and whether two channels carry it. The others guard against a first failure, through K3.
DEMANDS = {"first stop button": True, "second stop button": True, "Teensy hangs": False,
           "Teensy withdraws its permit": False,
           "over-voltage": False, "resistor plate too hot": False}


class Chain:
    """The stop circuit in time. `setting` is one of DELAY."""

    def __init__(self, w: Wiring, setting: str, failure: Failure):
        self.w, self.delay, self.failure = w, DELAY[setting], failure
        self.active: Failure | None = None
        self.kinds = {d: w.devices[d]["kind"] for d in w.devices_of(SETUP)}
        self.relays = {d: False for d, k in self.kinds.items() if k in RELAY_TIME}
        self.moving = dict.fromkeys(self.relays, 0.0)
        self.time, self.bus, self.supply = 0.0, 0.0, calc.SUPPLY_VOLTAGE
        self.quick = self.slow = False                      # the stop relay's contacts
        self.ks_on, self.ks_since, self.start_at, self.loop = False, -99.0, None, False
        self.pump, self.sink, self.watched = 0.0, False, True
        self.pressed: set[str] = set()                      # stop buttons, START, thermal switch
        self.cache: dict = {}
        self.sees = (False, False, 0.0)                     # what the Teensy reads: stop, contactors closed, V
        self.restart()

    # --- what is joined ----------------------------------------------------------------------------------------------

    def closed(self, device: str, a: str, b: str, what: str) -> bool:
        if what in ("link", "fuse"):
            return True
        if what == "quick":
            return self.quick
        if what == "slow":
            return self.slow
        if what in ("no", "nc"):
            on = self.relays.get(device, device in self.pressed)
            return on == (what == "no")
        if what == "resistor":                              # those of the sense wires and of the precharge count here
            return device in ("R1", "R6", "R7", "R8")
        return what == "diode"

    def groups(self, precharge: bool = True) -> dict[str, int]:
        """Terminal -> number of the group it is joined with. Without `precharge`, R1 counts as open."""
        key = (tuple(self.relays.values()), self.quick, self.slow, frozenset(self.pressed), self.active is None,
               precharge)
        if key in self.cache:
            return self.cache[key]
        f = self.active
        parent: dict[str, str] = {}

        def find(x: str) -> str:
            parent.setdefault(x, x)
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x
        for x in self.w.of(SETUP):                          # a terminal that lost its wire is still there
            find(x.start), find(x.end)
        edges = [(x.start, x.end) for x in self.w.of(SETUP) if not (f and x.id == f.cut)] + self.w.mates(SETUP)
        for device in self.kinds:
            for a, b, what in self.w.inside(device):
                if what == "coil" or (device == "R1" and not precharge):
                    continue
                if self.closed(device, a, b, what) and not (f and (a, b) in f.parted):
                    edges.append((a, b))
        for a, b in edges + (list(f.joined) if f else []):
            parent[find(a)] = find(b)
        numbers: dict[str, int] = {}
        out = {x: numbers.setdefault(find(x), len(numbers)) for x in list(parent)}
        self.cache[key] = out
        return out

    def stuck(self, name: str, value: bool) -> bool:
        return self.active.stuck.get(name, value) if self.active else value

    # --- one step ----------------------------------------------------------------------------------------------------

    def step(self) -> None:
        g = self.groups()
        same = lambda a, b: a in g and b in g and g[a] == g[b]                                  # noqa: E731
        plus24, minus24 = "PS2.+", "PS2.-"
        live = self.stuck("24 V", True) and not same(plus24, minus24)
        thick = self.groups(precharge=False)
        strong = self.stuck("48 V", True) and thick["PS1.+"] != thick["PS1.-"]
        sources = [x for x, on in ((plus24, live), ("PS1.+", strong), ("XD1.F", self.bus > 20)) if on]
        plus = lambda a: any(same(a, x) for x in sources)                                       # noqa: E731
        powered = lambda a, b: plus(a) and (same(b, minus24) or same(b, "PS1.-"))               # noqa: E731
        five = powered("U4.+Vin", "U4.-Vin") and self.stuck("5 V", True)

        # the supply, the bus and what the two boards see of them
        fed = same("PS1.+", "XD1.F") and same("PS1.-", "XD0.F") and strong and not same("XD1.F", "XD0.F")
        direct = fed and thick["PS1.+"] == thick["XD1.F"]
        working = self.state == "ACTIVE" and not direct     # a drive that works pulls a bus down that hangs on 22 ohm
        target, tau = (self.supply * (0.5 if working else 1.0), 0.005 if direct else 0.121) if fed else (0.0, 0.5)
        self.bus += (target - self.bus) * min(1.0, STEP / tau)
        seen_supply = self.supply if same("PS1.+", "SUP.VSUP") and self.stuck("48 V", True) else 0.0
        seen_bus = self.bus if same("XD1.F", "SUP.VBUS") else 0.0
        teensy_bus = self.bus if same("XD1.F", "IO.VBUS") else 0.0

        # Teensy
        alive = five and same("IO.5V", "U4.+Vout") and any(same(m, "U4.-Vout") for m in MINUS)
        opto = lambda lead: plus(lead) and any(same(m, minus24) for m in MINUS)                         # noqa: E731
        stop = self.stuck("stop request", not opto("IO.STOP"))
        contactor = self.stuck("feedback", opto("IO.FB"))
        self.teensy(alive, stop, contactor, teensy_bus)
        beats = alive and not self.hangs and not self.told_stuck
        beating = beats and self.stuck("heartbeat", True) and same("IO.HB", "SUP.HB")
        permit = self.stuck("permit", alive and self.permit) and same("IO.PERMIT", "SUP.PERMIT")

        # supervisor board
        on = powered("SUP.24V", "SUP.0V") or powered("SUP.24V", "SUP.0V2")
        on = on and same("SUP.5V", "U4.+Vout") and five
        tripped = max(seen_supply, seen_bus) > calc.trip()[1] and self.stuck("trip", True)
        good = on and permit and not tripped and (beating or self.stuck("pump", False))
        self.pump = calc.WATCHDOG_HOLD if good else max(0.0, self.pump - STEP)
        charged = seen_bus >= calc.charged_fraction() * seen_supply and seen_supply > (20 if self.sink else 40)
        self.sink = self.stuck("K2 driver", on and charged)

        # coils
        k3_line = self.stuck("K3 driver", self.pump > 0) and same("K3.A1", "SUP.K3+")
        coils = {
            "K1": powered("K1.A1", "K1.A2"),
            "K2": powered("K2.A1", "K2.A2") or (plus("K2.A1") and self.sink and same("K2.A2", "SUP.K2-")),
            "K3": (k3_line and same("K3.A2", minus24) and not same("K3.A1", "K3.A2")) or powered("K3.A1", "K3.A2"),
            "K5": powered("K5.A1", "K5.A2"),
        }
        for relay, coil in coils.items():
            wanted = self.stuck(relay, coil)
            if wanted == self.relays[relay]:
                self.moving[relay] = 0.0
                continue
            self.moving[relay] += STEP
            if self.moving[relay] >= RELAY_TIME[self.kinds[relay]][0 if wanted else 1]:
                self.relays[relay], self.moving[relay] = wanted, 0.0

        self.stop_relay(powered("KS.A1", "KS.A2"), same, plus)
        self.time += STEP

    def stop_relay(self, on: bool, same, plus) -> None:
        """Both input channels closed, then START pressed and let go. A short between the channels counts as open."""
        crossed = any(same(a, b) for a, b in (("KS.S11", "KS.S21"), ("KS.S12", "KS.S22"), ("KS.S11", "PS2.-"),
                                              ("KS.S21", "PS2.-")))
        first = same("KS.S11", "KS.S12") or plus("KS.S12")
        second = same("KS.S21", "KS.S22") or plus("KS.S22")
        ready = on and first and second and not crossed
        loop = ready and (same("KS.S12", "KS.S34") or plus("KS.S34"))
        if self.loop and not loop and ready and not self.ks_on:
            self.start_at = self.time + START_TIME
        self.loop = loop
        f = self.active
        if f and f.kind == "contact" and any(a.startswith("KS.") for a, _ in f.joined):
            self.start_at = None                            # it checks its own contacts before it starts
        if not ready:
            self.start_at = None
            if self.ks_on:
                self.ks_on, self.ks_since = False, self.time
        elif self.start_at is not None and self.time >= self.start_at:
            self.ks_on, self.start_at = True, None
        delay = 0.040 if self.delay == 0 else self.delay * 1.15 + 0.020                          # the latest (maker)
        self.quick = self.ks_on or self.time - self.ks_since < 0.045
        self.slow = self.ks_on or (on and self.time - self.ks_since < delay)

    def restart(self) -> None:
        """The Teensy starts, and the computer chooses the profile again. It gives its permit when it has seen the
        contactors open, and not before PERMIT_OPENS."""
        self.state, self.entered, self.hangs, self.low_since = "OFF", 0.0, False, None
        self.permit = self.opened = self.jammed = self.told_stuck = False   # told_stuck: CONTACTOR_STUCK, until CLEAR
        self.permitted = self.unstopped = self.time         # when it last gave its permit, and last read no stop

    def teensy(self, alive: bool, stop: bool, contactor: bool, bus: float) -> None:
        """What controller.cpp does with these inputs in the profile leg, while the computer talks to it. A Teensy that
        hangs leaves its pins as they are."""
        if not alive:
            self.restart()
            return
        if self.hangs:
            return
        self.sees = stop, contactor, bus
        self.permitted = self.time if self.permit else self.permitted
        self.unstopped = self.unstopped if stop else self.time
        late = self.time - self.permitted > PERMIT_OPENS or self.time - self.unstopped > STOP_OPENS
        self.jammed = contactor and (self.jammed or late)
        low = self.state == "ACTIVE" and bus < calc.BUS["min"]
        self.low_since = (self.low_since if self.low_since is not None else self.time) if low else None
        sagged = self.low_since is not None and self.time - self.low_since > 0.02
        was = self.state
        if self.state == "ACTIVE" and (stop or sagged):
            self.state, self.entered = "SITTING", self.time
        elif self.state == "SITTING" and self.time - self.entered >= SIT:
            self.state = "FAULT"
        self.told_stuck |= self.jammed
        if self.jammed or bus > calc.BUS["trip"] or self.state in ("ACTIVE", "SITTING") and not contactor:
            self.state = "FAULT"                            # hard faults: the drives go limp at once
        self.opened = not contactor or self.opened and not (was != self.state == "FAULT")
        willing = self.opened and self.state != "FAULT"
        self.permit = willing and (self.permit or self.time - self.permitted > PERMIT_OPENS)

    def run(self, seconds: float) -> None:
        for _ in range(round(seconds / STEP)):
            self.step()

    @property
    def powered(self) -> bool:
        """The supply reaches the bus, if only through the precharge resistor, and no short holds the bus at 0 V."""
        g, thick = self.groups(), self.groups(precharge=False)
        return g["PS1.+"] == g["XD1.F"] != g["XD0.F"] and thick["PS1.+"] != thick["PS1.-"] and self.stuck("48 V", True)

    # --- what people and machines do ---------------------------------------------------------------------------------

    def start(self) -> None:
        self.pressed.add("S2")
        self.run(0.2)
        self.pressed.discard("S2")
        self.run(1.5)

    def arm(self) -> None:
        stop, contactor, bus = self.sees
        if self.state == "OFF" and not self.hangs and not stop and contactor and bus > calc.BUS["min"]:
            self.state = "ACTIVE"

    def clear(self) -> None:
        if self.state == "FAULT" and not self.hangs and not self.jammed and self.sees[2] <= calc.BUS["trip"]:
            self.state, self.told_stuck = "OFF", False

    def ask(self, demand: str, on: bool) -> None:
        if demand in ("first stop button", "second stop button", "resistor plate too hot"):
            thing = {"first stop button": "S0", "second stop button": "S1", "resistor plate too hot": "TH1"}[demand]
            (self.pressed.add if on else self.pressed.discard)(thing)
        elif demand == "Teensy hangs":
            self.hangs = on
            if not on:
                self.restart()                              # by the watchdog of its chip
        elif demand == "Teensy withdraws its permit":
            if on:
                self.state, self.permit, self.opened = "FAULT", False, False
        else:
            self.supply = 56.0 if on else calc.SUPPLY_VOLTAGE


def limit(setting: str, demand: str) -> float:
    """The longest time from the demand to the cut that the design allows."""
    if DEMANDS[demand]:
        return 0.15 + (DELAY[setting] * 1.15 + 0.02 if DELAY[setting] else 0.0)
    return calc.WATCHDOG_HOLD + 0.05                        # and the time K3 and the contactors take


def trial(setting: str, failure: Failure, demand: str, w: Wiring | None = None) -> Result:
    """Start, arm, let the failure come, ask for a stop, end the demand, clear, start again."""
    c = Chain(w or load_wiring(), setting, failure)
    c.run(0.5)
    c.start()
    c.arm()
    c.run(0.3)
    ran = c.powered and c.state == "ACTIVE"
    c.active = failure
    c.run(2.5)
    cut_by_failure = not c.powered
    if cut_by_failure:                                      # somebody clears the fault and tries again
        c.clear()
        c.run(0.1)
        c.start()
        c.arm()
        c.run(0.3)
    c.ask(demand, True)
    seconds, before = (0.0, False) if not c.powered else (None, True)
    end = c.time + 3.0
    begin = c.time
    while c.time < end:
        c.step()
        if before and seconds is None and not c.powered:
            seconds = c.time - begin
        elif seconds is not None and c.powered:             # it must stay off
            seconds = None
            before = False
            break
    c.ask(demand, False)
    c.run(0.7)
    came_back = c.powered and seconds is not None
    c.clear()
    c.run(DELAY[setting] * 1.15 + 0.7)                      # the stop relay takes no START before its delay is over
    came_back = came_back or (c.powered and seconds is not None)
    c.start()
    starts_again, went_off, flickered = c.powered, False, False
    if starts_again:                                        # the same demand once more, but only for a moment
        c.arm()
        c.run(0.3)
        c.ask(demand, True)
        c.run(0.4)
        c.ask(demand, False)
        c.clear()
        for _ in range(round((DELAY[setting] * 1.15 + 1.0) / STEP)):
            c.step()
            went_off = went_off or not c.powered
            flickered = flickered or (went_off and c.powered)
    return Result(failure, demand, ran, cut_by_failure, seconds, came_back, flickered, starts_again)


# --- the failures ----------------------------------------------------------------------------------------------------

def touching(w: Wiring, device: str) -> Iterator[tuple[str, str]]:
    """Terminals that a loose strand could join: neighbors on one side of a contactor, of the stop relay or of the strip
    where the stop cables end, and every terminal of a pole of a small relay with every terminal of the next pole,
    because the rows differ from socket to socket."""
    d, own = w.devices[device], w.terminals(device)
    if d["kind"] == "relay4":
        contacts = [t for t in own if t[0] != "A"]
        pairs = [(a, b) for i, a in enumerate(contacts) for b in contacts[i + 1:]
                 if abs(int(a[0]) - int(b[0])) == 1] + [("A1", "A2")]
    elif d["kind"] in ("contactor", "stop_relay") or device == "XS":
        pairs = [p for side in SIDES for names in [[str(t) for t in d.get(side, [])]] for p in zip(names, names[1:])]
    else:
        return                                              # two terminals only, or nothing of the stop circuit
    known = {frozenset((a, b)) for a, b, _ in w.inside(device)}
    yield from ((a, b) for a, b in pairs if a[0] == "A" or frozenset((f"{device}.{a}", f"{device}.{b}")) not in known)


def failures(w: Wiring) -> Iterator[Failure]:
    for x in w.of(SETUP):
        if x.group in ("power", "control", "stop", "sense") or 401 <= x.id <= 412 or x.id in (426, 427):
            yield Failure(f"wire {x.id} broken ({x.start} to {x.end})", "wire", cut=x.id)
    for device in w.devices_of(SETUP):
        d = w.devices[device]
        for a, b, what in w.inside(device):
            if what in ("no", "nc", "quick", "slow"):
                name = f"{device} {split(a)[1]}-{split(b)[1]}"
                # Contacts of a contactor are linked: with a welded main contact the opening one cannot close (maker).
                linked = ((f"{device}.21", f"{device}.22"),) if d["kind"] == "contactor" and what == "no" else ()
                yield Failure(f"{name} never opens", "contact", joined=((a, b),), parted=linked)
                yield Failure(f"{name} never closes", "contact", parted=((a, b),))
        if d["kind"] in RELAY_TIME:
            yield Failure(f"{device} stays on", "relay", stuck={device: True})
            yield Failure(f"{device} stays off", "relay", stuck={device: False})
        for a, b in touching(w, device):
            yield Failure(f"{device}: {a} touches {b}", "touch", joined=((f"{device}.{a}", f"{device}.{b}"),))
    for name in ("48 V", "24 V", "5 V"):
        yield Failure(f"{name} lost", "supply", stuck={name: False})
    for cable in ("C03", "C04"):                            # the two cables of the stop circuit that leave the box
        cores = [x for x in w.of(SETUP) if x.cable == cable]
        for i, one in enumerate(cores):
            outer = one.end if "XS" in one.start else one.start
            yield Failure(f"{w.cables[cable]['name']}: {one.color} touches the frame", "short",
                          joined=((outer, "FRAME.stud"),))
            for two in cores[i + 1:]:
                ends = [x.end if "XS" in x.start else x.start for x in (one, two)]
                yield Failure(f"{w.cables[cable]['name']}: {one.color} touches {two.color}", "short",
                              joined=(tuple(ends),))
    yield Failure("Teensy hangs", "computer", stuck={"heartbeat": False})
    yield Failure("Teensy: permit stays high", "computer", stuck={"permit": True})
    yield Failure("Teensy: permit stays low", "computer", stuck={"permit": False})
    yield Failure("stop request reads 'stop' for ever", "board", stuck={"stop request": True})
    yield Failure("stop request reads 'go on' for ever", "board", stuck={"stop request": False})
    yield Failure("contactor feedback reads 'open' for ever", "board", stuck={"feedback": False})
    yield Failure("contactor feedback reads 'closed' for ever", "board", stuck={"feedback": True})
    yield Failure("K3's driver is shorted", "board", stuck={"K3 driver": True})
    yield Failure("K3's driver is dead", "board", stuck={"K3 driver": False})
    yield Failure("the watchdog no longer needs a beat (C201 shorted)", "board", stuck={"pump": True})
    yield Failure("K2's driver is shorted", "board", stuck={"K2 driver": True})
    yield Failure("K2's driver is dead", "board", stuck={"K2 driver": False})
    yield Failure("the over-voltage comparators are dead", "board", stuck={"trip": False})


NOTHING = Failure("nothing broken", "none")


def problems(r: Result, setting: str) -> list[str]:
    out = []
    if not r.ran:
        out.append("the circuit did not start before anything was broken")
    if r.seconds is None:
        out.append("power stays on")
    elif r.seconds > limit(setting, r.demand):
        out.append(f"power goes only after {r.seconds:.2f} s")
    if r.came_back:
        out.append("power comes back without START")
    if r.flickered:
        out.append("after a short dropout power comes back until the delay is over")
    return out


def noticed(r: Result) -> str:
    if r.cut_by_failure:
        return "at once: power goes off"
    return "by a test only" if r.starts_again else "at the next start: it does not start"


def _job(args: tuple[str, Failure, str]) -> Result:
    return trial(*args)


def study(setting: str, demands: tuple[str, ...] = tuple(DEMANDS), workers: int = 2) -> list[Result]:
    jobs = [(setting, f, d) for f in [NOTHING, *failures(load_wiring())] for d in demands]
    if workers == 1:
        return [_job(j) for j in jobs]
    with ProcessPoolExecutor(workers) as pool:
        return list(pool.map(_job, jobs, chunksize=8))


# --- the table in stop_circuit.md ------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Group:
    """Failures that behave alike. `at_once`, `next_start` and `flickers` are claims, and the model must confirm them
    for each one: power goes off at once; START does not work any more; a short dropout of K3 is followed by power until
    the delay is over. None: some do, some do not."""

    text: str
    happens: str
    noticed: str
    at_once: bool | None
    next_start: bool | None
    wires: tuple[int, ...] = ()
    others: tuple[str, ...] = ()    # beginnings of the text
    flickers: bool | None = False


def span(a: int, b: int) -> tuple[int, ...]:
    return tuple(range(a, b + 1))


def never(what: str, *contacts: str) -> tuple[str, ...]:
    return tuple(f"{c} never {what}" for c in contacts)


STILL = "Yearly check of all terminals"
AGAIN = "Next start: it does not start"
PROFILE = "Test before each session: START before the profile is chosen must do nothing"
STUCK = "With the delay set, also the next stop with working drives: the Teensy reports `CONTACTOR_STUCK`"
BUTTONS = ("S0 11-12", "S0 21-22", "S1 11-12", "S1 21-22")
FIRST, SECOND = "Cable of the first stop button", "Cable of the second stop button"
GROUPS = (
    Group("A wire or contact of a stop button or of K3's two channel contacts is open", "Power goes off", "At once",
          True, True, span(301, 314), never("closes", *BUTTONS, "K3 11-14", "K3 21-24")),
    Group("One contact of a stop button does not open, or its two wires touch",
          "Nothing. The other channel cuts the power",
          "Test before each session: both input lamps of the stop relay must go out", False, False, (),
          (*never("opens", *BUTTONS),
           *(f"{cable}: {pair}" for cable in (FIRST, SECOND) for pair in ("brown touches blue", "black touches grey")),
           "XS: 1 touches 2", "XS: 2 touches 3", "XS: 4 touches 5", "XS: 5 touches 6")),
    Group("Wires of different channels touch, or one touches the frame",
          "The stop relay sees the short: power goes off",
          "At once", True, True, (), (FIRST, SECOND, "XS: 3 touches 4")),
    Group("START or the feedback loop is open", "Nothing", AGAIN, False, True, span(315, 319),
          never("closes", "S2 3-4", "K1 21-22", "K2 21-22", "K5 41-42")),
    Group("START is stuck closed", "Nothing. The relay waits for the button to be let go", AGAIN, False, True, (),
          never("opens", "S2 3-4")),
    Group("A feedback contact is stuck closed", "Nothing. The other contactor cuts the power",
          "Monthly test: 21-22 must open when the contactor pulls in", False, False, (),
          never("opens", "K1 21-22", "K2 21-22", "K5 41-42")),
    Group("K1 or K2 is welded or stays on", "Nothing. The other contactor cuts the power", AGAIN, False, True, (),
          (*never("opens", *(f"{k} {c}" for k in ("K1", "K2") for c in ("1-2", "3-4", "5-6", "13-14"))),
           "K1 stays on", "K2 stays on")),
    Group("A contact of the stop relay is welded", "Nothing. The other contactor cuts the power",
          "Next start: the stop relay checks its own contacts and does not start", False, True, (),
          never("opens", "KS 23-24", "KS 37-38", "KS 47-48")),
    Group("A wire, contact or coil in the coil lines is open", "Power goes off", "At once", True, True,
          (205, 206, *span(210, 219), 229),
          (*never("closes", "KS 37-38", "KS 47-48", "K3 31-34", "K3 41-44", "TH1 1-2"),
           "K1 stays off", "K3 stays off", "K3's driver is dead")),
    Group("The way around the holding contact of K5 is open", "Nothing",
          "Next start: one click, and the bus stays empty",
          False, True, (227, 228), never("closes", "KS 23-24")),
    Group("The holding contact of K5 does not close",
          "Nothing. With the delay set, a stop comes without it",
          "With the delay set, at the next stop: the contactors open at once. Without it, by the monthly test of K5",
          False, False, (), never("closes", "K5 31-34")),
    Group("The holding contact of K5 is stuck closed",
          "Nothing. With the delay set, the power can come back until the delay is over if K3 drops out for a moment "
          "only",
          "Monthly test of K5's contacts", False, False, (), never("opens", "K5 31-34"), None),
    Group("One contact of K3 is welded",
          "Nothing. K3's other contacts cut the power. With 41-44 welded, everything is as in the row above",
          "Monthly test of K3's contacts", False, False, (),
          never("opens", "K3 11-14", "K3 21-24", "K3 31-34", "K3 41-44"), None),
    Group("K3 stays on, or its driver is shorted",
          "Nothing. Both stop buttons work, **the watchdog and the permit do not**",
          f"{PROFILE}. {STUCK}", False, False, (), ("K3 stays on", "K3's driver is shorted")),
    Group("C201 is shorted",
          "Nothing. Both stop buttons and the permit work, **the watchdog does not**: when the Teensy hangs, power "
          "stays on until the watchdog of its own chip restarts it",
          "Monthly test: heartbeat held at 5 V", False, False, (), ("the watchdog no longer needs a beat",)),
    Group("The Teensy hangs",
          f"K3 drops out within {calc.WATCHDOG_HOLD:g} s, the drives stop by themselves after {SILENCE:g} s", "At once",
          True, True, (), ("Teensy hangs",)),
    Group("The permit is stuck high",
          f"Nothing. When the Teensy wants the power off, it stops its heartbeat too, {PERMIT_OPENS:g} s later. Both "
          "stop buttons work", f"{PROFILE}. {STUCK}", False, False, (), ("Teensy: permit stays high",)),
    Group("A wire between the Teensy and the supervisor board is broken, or the permit is stuck low",
          "K3 drops out, power goes off", "At once", True, True, (410, 411), ("Teensy: permit stays low",)),
    Group("The stop request to the Teensy is broken",
          'The Teensy reads "stop": it sits the leg down and power goes off. While no drive works, power goes after '
          f"{STOP_OPENS:g} s", "At once", True, None,
          (320, 321), (*never("closes", "KS 13-14"), "stop request reads 'stop'")),
    Group('The stop request reads "go on" for ever',
          "Nothing. With the delay set, the leg is not sat down at a stop: power goes when the delay is over",
          "Next stop: the Teensy reports open contactors and no stop request", False, None, (),
          (*never("opens", "KS 13-14"), "stop request reads 'go on'")),
    Group("The contactor feedback to the Teensy is broken",
          'The Teensy reads "open": **it takes torque and power away at once, and the leg falls.** While no drive '
          "works, nothing happens, and ARM is refused", "At once, or at the next ARM", True, None,
          span(322, 324), (*never("closes", "K1 13-14", "K2 13-14"), "contactor feedback reads 'open'")),
    Group('The contactor feedback reads "closed" for ever', "Nothing until the next stop",
          "Next stop or fault: the Teensy reports `CONTACTOR_STUCK`. After a restart it gives no permit", False, True,
          (), ("contactor feedback reads 'closed'",)),
    Group("24 V or 5 V is lost, or a wire that brings it is broken", "Every coil drops out, power goes off", "At once",
          True, True, (*span(201, 203), *span(207, 209), *span(401, 403), 405), ("24 V lost", "5 V lost")),
    Group("One of the wires that join the 0 V sides is broken", "Nothing. A second way carries on", STILL, False, False,
          (204, 406, 407, 408, 426, 427)),
    Group("48 V is lost, or a wire of the main path is broken", "Power is gone", "At once", True, None,
          (101, 102, 106, 107, 108, 112, 113, 115, 129),
          ("48 V lost", *never("closes", "K1 1-2", "K1 3-4", "K1 5-6"))),
    Group("K2 or one of its poles does not close",
          "The bus hangs on the 22 ohm resistor and sags when a drive works. Power goes off", "At once", True, None,
          (*span(109, 111), 222),
          (*never("closes", "K2 1-2", "K2 3-4", "K2 5-6"), "K2 stays off", "K2's driver is dead")),
    Group("The precharge path or the coil of K5 is open", "Nothing",
          "Next start: the bus stays empty and K2 stays open", False, True, (*span(119, 122), 220, 221),
          (*never("closes", "K5 11-14", "K5 21-24"), "K5 stays off")),
    Group("A contact of K5 is welded, or K5 stays on",
          "Nothing. Its two contacts are in series, and K1 cuts both paths",
          "Next start if K5 as a whole stays on, otherwise the monthly test", False, None, (),
          (*never("opens", "K5 11-14", "K5 21-24"), "K5 stays on")),
    Group("K2's driver is shorted", "Nothing. K2 closes without waiting for the bus",
          "Next start: one click instead of two", False, False, (), ("K2's driver is shorted",)),
    Group("A sense wire is broken", "The board that needs it reads 0 V and power goes off", "At once", True, None,
          span(431, 436)),
    Group("The over-voltage comparators are dead",
          "Nothing. The Teensy watches the same limit, and the clamp and the supply's own limit still hold the voltage",
          "Half-yearly test: turn the supply up without drives. It passes while one of the two comparators still works",
          False, False, (),
          ("the over-voltage comparators are dead",)),
    Group("The thermal switch does not open", "Nothing", "Half-yearly test with hot air", False, False, (),
          never("opens", "TH1 1-2")),
    Group("A wire of the clamp, the brake resistor, a bleeder or C1 is broken",
          "Nothing. The clamp may be weak or dead, the over-voltage trip remains",
          "Test before each session, without drives: 2 s after the click BUS LIVE shows less than 10 V. If it still "
          "shows 20 V or more, the clamp does not work", False, False,
          (114, 116, 117, 118, *span(123, 128))),
    Group("The voltmeter BUS LIVE or one of its two wires is broken",
          "Nothing. **It stays dark although the bus has 48 V**",
          "Next start: it must light up. So nobody reaches in before it was lit, went dark, and OUTPUT is off", False,
          False, (138, 139)),
    Group("The wire of the diode against a swapped supply to 0 V is broken", "Nothing", STILL, False, False, (130,)),
    Group("An earth wire is broken", "Nothing", STILL, False, False, (103, 104, 105, 137)),
    Group("A wire to the drives, a lamp or the fan is broken", "The drives, the lamp or the fan go dark", "At once",
          False, False, (131, 133, 134, *span(223, 226), 404, 409, 412)),
    Group("Two neighboring terminals of K1, K2, K3, K5 or KS touch",
          "Depends on the pair: power goes off, or nothing changes",
          "At once, at the next start, or not at all. A ferrule on every wire end prevents it", None, None, (),
          ("K1: ", "K2: ", "K3: ", "K5: ", "KS: "), None),
)


def group_of(f: Failure) -> Group:
    """The first group that fits."""
    for g in GROUPS:
        if (f.cut and f.cut in g.wires) or (not f.cut and any(f.text.startswith(t) for t in g.others)):
            return g
    raise ValueError(f"{f.text} is in no group of GROUPS")


def table(results: dict[str, list[Result]]) -> str:
    """The failure table in Markdown. Raises an error if the model does not confirm what a row says."""
    head = ", ".join(f"{DELAY[setting]:g} s ({setting})" for setting in results)
    rows = [f"| What breaks | What happens | Power off after a stop button, with a delay of {head} | How you notice |",
            "| --- | --- | --- | --- |"]
    of: dict[str, list[tuple[str, Result]]] = {g.text: [] for g in GROUPS}
    for setting, some in results.items():
        for r in some:
            if r.failure is not NOTHING and r.failure.kind != "none":
                of[group_of(r.failure).text].append((setting, r))
    for g in GROUPS:
        mine = of[g.text]
        if not mine:
            raise ValueError(f"no failure belongs to the row {g.text!r}")
        for setting, r in mine:
            for claim, real in ((g.at_once, r.cut_by_failure), (g.next_start, not r.starts_again),
                                (g.flickers, r.flickered)):
                if claim is not None and claim != real:
                    raise ValueError(f"{setting}: {r.failure.text}, {r.demand}: the table says {claim}, "
                                     f"the model says {real} ({g.text})")
            if DEMANDS[r.demand] and problems(r, setting):
                raise ValueError(f"{setting}: {r.failure.text}, {r.demand}: {problems(r, setting)}")
        times = []
        for setting in results:                             # what the two stop buttons reach, the slowest of the row
            slowest = max(r.seconds for s, r in mine if s == setting and DEMANDS[r.demand])
            times.append("already off" if g.at_once else f"{slowest:.2f} s")
        same = times[0] if len(set(times)) == 1 else ", ".join(times)
        rows.append(f"| {g.text} | {g.happens} | {same} | {g.noticed} |")
    return "\n".join(rows)


def main() -> int:
    verbose, bad = "-v" in sys.argv, 0
    for setting in DELAY:
        results = study(setting)
        count = len({r.failure.text for r in results}) - 1                  # without NOTHING
        print(f"\n{setting}: stop relay set to {DELAY[setting]:g} s, {count} single failures, {len(results)} trials")
        for r in results:
            wrong = problems(r, setting)
            if DEMANDS[r.demand]:
                bad += bool(wrong)
            if wrong or (verbose and r.demand == "first stop button"):
                time = "never" if r.seconds is None else f"{1000 * r.seconds:.0f} ms"
                mark = "FAIL" if wrong and DEMANDS[r.demand] else "note" if wrong else "    "
                print(f"  {mark} {r.failure.text} | {r.demand}: {time} | noticed {noticed(r)} "
                      f"{'| ' + '; '.join(wrong) if wrong else ''}")
    print("\nNo single failure keeps one of the two stop buttons from cutting the power." if not bad
          else f"\n{bad} FAIL")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
