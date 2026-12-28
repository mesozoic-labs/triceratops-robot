# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""All sizing that belongs to the rig, with its assumptions. Prints every result:

    python -m electrical.rig.sizing

Robot numbers come from robot/robot.yaml, wires, motors and braking from electrical/calc.py. What else goes in stands
here with its source: maker (data sheet), estimated or calculated. Nothing is measured yet.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Iterator
from itertools import product

from electrical import calc
from electrical.netlist import copper, neighbors, split
from electrical.rig import solve
from electrical.rig.net import SETUP, Rig, load_rig

SUPPLY = solve.SUPPLY               # V
LIMIT = solve.SUPPLY_LIMIT          # A
FIRST_LIMIT = 1.0                   # A, for the first power
OVP = calc.SUPPLY_OVP               # V, the supply's own over-voltage protection
BUS_C = calc.CLAMP_CAPACITOR        # F: the only capacitor of the rig sits on the clamp. The motor's own comes on top
SUPPLY_C, SUPPLY_ESR = 2.2e-3, 0.02         # F and ohm, output of the bench supply (estimated)
BUS_ESR = 0.03                      # ohm (estimated)
PAIR_L = 0.8e-6                     # H per metre, two wires side by side (typical)
PASSING = {"fuse": 0.006, "contactor": 0.0025, "clamp": 0.0017, "bar": 0.0005, "connector": 0.0006}    # ohm (typical)
USB_LIMIT = 0.20                    # A, what the isolator passes to the Teensy's side (a reader's review, not verified)
BOARD_AMPS = {"Teensy 4.1": 0.100, "CAN module": 0.060, "load-cell amplifier and load cell": 0.012,
              "thermistors": 0.001}         # A at 5 V: maker, estimated, calculated, calculated
CABLE = 3.0                         # m, motor lead
DELAY = 5e-9                        # s per metre (typical for a twisted pair)
LINE, DRIVER = 120.0, 45.0          # ohm: the pair's wave resistance, and a CAN chip that drives the line (typical)
DISC = 0.052                        # kg·m², the disc of cad/rig with its ring and screws, the heavier of its two sizes
# kg·m² of the rotor in front of the gear (maker). The X4's figure may be ten times too high: see cad/rig/calc.py
ROTOR = {"X4": (0.82e-5, 0.82e-4), "X6": (0.66e-4, 0.66e-4)}
DRAG = {"X4": 0.2, "X6": 1.6}       # N·m that turn the output of a drive without power (maker)
FIRST_BRAKING = (2.0, 5.0, 1.25)    # N·m, rpm, and how much faster at most from one try to the next: see README.md
ABOVE_REST = 3.0                    # V that the bus may rise then. A working clamp stays below it, a dead one does not
STOP_DAMPING = 2.0                  # N·m·s/rad with which the board brakes the rig's motor after a stop: kBoardKdMax in
# firmware/core/include/trike/controller.hpp


# --- 48 V side -------------------------------------------------------------------------------------------------------

def loads() -> list[tuple[str, float]]:
    """What the hardest tests take, in W at the motor. Only one motor works at a time."""
    x4, x6 = (joint_limit(d) for d in ("X4", "X6"))
    top4, top6 = (calc.ROBOT["drives"][d]["speed_limit_rpm"] for d in ("X4", "X6"))
    return [(f"X4, {x4:g} N·m against the locked arm, winding at 100 °C", calc.bus_power("X4", x4, 0, 100)),
            (f"X6, {x6:g} N·m against the locked arm, winding at 100 °C", calc.bus_power("X6", x6, 0, 100)),
            ("X4, 8 N·m against the brake at 30 rpm, 80 °C", calc.bus_power("X4", 8, 30, 80)),
            ("X6, 12 N·m against the brake at 30 rpm, 80 °C", calc.bus_power("X6", 12, 30, 80)),
            (f"X4, {x4:g} N·m on the disc at {top4:g} rpm, 20 °C", calc.bus_power("X4", x4, top4, 20)),
            (f"X6, {x6:g} N·m on the disc at {top6:g} rpm, 20 °C", calc.bus_power("X6", x6, top6, 20))]


def joint_limit(drive: str) -> float:
    """The highest torque that a joint of the robot asks of this drive."""
    return max(j["torque_limit"] for j in calc.ROBOT["joints"] if j["drive"] == drive)


def speed_at_limit(drive: str, torque: float) -> float:
    """rpm at which this torque takes all that the supply's current limit lets through, winding at 20 °C."""
    low, high = 0.0, calc.ROBOT["drives"][drive]["no_load_speed_rpm"]
    if calc.bus_power(drive, torque, high) < SUPPLY * LIMIT:
        return high
    for _ in range(40):
        middle = (low + high) / 2
        low, high = (middle, high) if calc.bus_power(drive, torque, middle) < SUPPLY * LIMIT else (low, middle)
    return low


def way(w: Rig, start: str, end: str) -> list[str]:
    """Terminal by terminal from start to end, every contact closed, the shortest way."""
    edges = copper(w, SETUP, inside=("link", "fuse", "no", "diode"))
    joined, came, todo = neighbors(edges), {start: ""}, [start]
    for here in todo:
        for other in sorted(joined[here]):
            if other not in came:
                came[other] = here
                todo.append(other)
    out = [end]
    while out[-1] != start:
        out.append(came[out[-1]])
    return out[::-1]


def resistance(w: Rig, start: str, end: str) -> float:
    """Ohm along the wires, contacts and terminals from start to end."""
    wires = {frozenset((x.start, x.end)): x for x in w.of(SETUP)}
    total, steps = 0.0, way(w, start, end)
    for a, b in zip(steps, steps[1:]):
        x = wires.get(frozenset((a, b)))
        if x:
            total += calc.GAUGES[x.awg].resistance * w.length(x) / 1000
        else:
            total += PASSING["connector" if split(a)[0] != split(b)[0] else w.devices[split(a)[0]]["kind"]]
    return total


def loop(w: Rig) -> float:
    """Ohm from the supply to the motor and back."""
    return resistance(w, "PS1.+", "M1.VCC") + resistance(w, "PS1.-", "M1.GND")


def inrush(w: Rig) -> tuple[float, float, float]:
    """START with the supply's output already on: the contactor closes on empty capacitors. Peak in A, time in s until
    half of it is over, and the heat value in A²s that a fuse feels. Series circuit, step by step."""
    lead = 1.5
    ohm = resistance(w, "PS1.+", "XD1.F") + resistance(w, "PS1.-", "XD0.3") + SUPPLY_ESR + BUS_ESR
    henry = PAIR_L * (lead + 0.5)
    amps = filled = given = heat = peak = 0.0
    dt, t, half = 1e-7, 0.0, 0.0
    while t < 2e-3:
        volts = SUPPLY - given / SUPPLY_C - filled / BUS_C - amps * ohm
        amps = max(0.0, amps + volts / henry * dt)
        given += amps * dt
        filled += amps * dt
        heat += amps ** 2 * dt
        if amps > peak:
            peak, half = amps, 0.0
        elif not half and amps < peak / 2:
            half = t
        t += dt
    return peak, half, heat


def rise_without_clamp(watts: float) -> float:
    """V per ms that the bus climbs at 50 V if nothing burns the braking power."""
    return watts / (BUS_C * 50) / 1000


def energy_to_limit() -> float:
    """J that lift the bus from the supply's voltage to the motors' limit if the clamp is dead."""
    top = min(d["max_voltage"] for d in calc.ROBOT["drives"].values())
    return 0.5 * BUS_C * (top ** 2 - SUPPLY ** 2)


def braked(drive: str, inertia: float, rpm: float, winding: float, farad: float) -> float:
    """V that the bus reaches with a dead clamp when the motor brakes from this speed with the torque of FIRST_BRAKING.
    What the windings burn and the gear's drag never get there. At low speed the windings burn everything: nothing comes
    back."""
    torque = FIRST_BRAKING[0]
    speed = max(0.0, rpm * math.tau / 60 - calc.copper_loss(drive, 1.0, winding) * torque)
    joules = inertia * torque / (torque + DRAG[drive]) * speed ** 2 / 2
    return math.sqrt(SUPPLY ** 2 + 2 * joules / farad)


def stopped(drive: str, inertia: float, rpm: float, winding: float, farad: float) -> float:
    """The same when somebody presses the red button at this speed: the faster the motor turns, the harder the board
    brakes it. As if K1 were open from the first moment and the board braked down to standstill: in truth it is less."""
    burnt = STOP_DAMPING * calc.copper_loss(drive, 1.0, winding)
    speed, slow = rpm * math.tau / 60, DRAG[drive] / STOP_DAMPING           # rad/s. Below `slow` the drag brakes more
    joules = inertia * (1 - burnt) * (speed ** 2 / 2 - slow * speed + slow ** 2 * math.log1p(speed / slow))
    return math.sqrt(SUPPLY ** 2 + 2 * joules / farad)


def first_tries(reaches: Callable[[str, float, float, float, float], float]) -> tuple[float, float]:
    """The clamp's first tests: from the first speed of FIRST_BRAKING, faster and faster, until the bus has risen by
    more than ABOVE_REST or the motor turns as fast as it may. The lowest and the highest voltage at the last try if the
    clamp is dead, over all that nobody knows: the rotors, up to 30 % heavier than the maker says, how warm the windings
    are, and the capacitors behind the clamp, 0.1 to 1.6 mF. With any load between nothing and the disc."""
    _, start, faster = FIRST_BRAKING
    last = []
    for drive, rotors in ROTOR.items():
        d = calc.ROBOT["drives"][drive]
        for rotor, load, winding, farad in product((*rotors, 1.3 * max(rotors)), [DISC * n / 12 for n in range(13)],
                                                   (20, 60, 100), [1e-4 * 2 ** (n / 4) for n in range(17)]):
            rpm, inertia = start, rotor * d["gear_ratio"] ** 2 + load
            while (volts := reaches(drive, inertia, rpm, winding, farad)) <= SUPPLY + ABOVE_REST \
                    and rpm < d["speed_limit_rpm"]:
                rpm = min(rpm * faster, d["speed_limit_rpm"])
            last.append(volts)
    return min(last), max(last)


def dark_after(volts: float = 6.0) -> float:
    """s until the bus has fallen to `volts` after a stop, with the voltmeter alone (no motor)."""
    return solve.VOLTMETER * BUS_C * math.log(SUPPLY / volts)


# --- 24 V and logic --------------------------------------------------------------------------------------------------

def amps_24() -> dict[str, float]:
    base, each = solve.RELAY_SUPPLY
    return {"coil of the contactor": 24 / solve.COIL, "relay module, two relays on": 24 / base + 2 * 24 / each,
            "watching contact": 24 / (4700 + 10300)}


def permit_level() -> float:
    """V at the relay module's input while the Teensy gives its permit."""
    return 3.3 * 1000 / (1000 + solve.OUTPUT)


def broken_ground_level(bus: float) -> float:
    """V at that input if the logic's way to 0 V (wire 406) is broken: then the bus divider feeds it all through R11."""
    return bus * 1000 / (100e3 + 1000)


def can_ringing() -> Iterator[tuple[str, float, float]]:
    """Both end resistors sit in the box, the far end of the lead is open. What is left of an edge after each round
    trip, and when less than 5 % is left, in ns."""
    round_trip = 2 * CABLE * DELAY
    for text, near in (("a chip drives the line", 1 / (1 / 60 + 1 / DRIVER)), ("nobody drives it", 60.0)):
        back = abs((near - LINE) / (near + LINE))
        yield text, back, round_trip * math.ceil(math.log(0.05) / math.log(back)) * 1e9


def main() -> None:
    w = load_rig()
    print(f"Supply {SUPPLY:g} V, limit {LIMIT:g} A, over-voltage protection {OVP:g} V. Loads at the motor (calculated)")
    for text, watts in loads():
        print(f"  {text:<62} {watts:5.0f} W {watts / SUPPLY:5.1f} A"
              f"{'' if watts < SUPPLY * LIMIT else '   more than the limit'}")
    for d in ("X4", "X6"):
        t = joint_limit(d)
        print(f"  {d} at {t:g} N·m takes {LIMIT:g} A from {speed_at_limit(d, t):.0f} rpm on")
    print(f"Supply to motor and back: {1000 * loop(w):.0f} mohm, {loop(w) * LIMIT:.1f} V lost at {LIMIT:g} A")
    for amps in (LIMIT, calc.blow_current(w.devices["F1"]["amps"])):
        hot = calc.AMBIENT + calc.temperature_rise(18, amps / calc.BUNDLED)
        print(f"  motor lead (18 AWG) at {amps:g} A: {hot:.0f} °C")
    peak, half, heat = inrush(w)
    print(f"START with OUTPUT on: about {peak:.0f} A for {1e6 * half:.0f} µs, {heat:.1f} A²s, "
          f"{0.5 * BUS_C * SUPPLY ** 2:.1f} J into the clamp's capacitors")
    print(f"Clamp works at {SUPPLY + calc.CLAMP_ON[0]:.2f} to {SUPPLY + calc.CLAMP_ON[1]:.2f} V. Dead clamp: "
          f"{energy_to_limit():.2f} J lift the bus to the motors' limit, 100 W by {rise_without_clamp(100):.1f} V "
          "per ms")
    torque, rpm, faster = FIRST_BRAKING
    print(f"  first braking from {rpm:g} rpm, then {100 * (faster - 1):.0f} % faster each time. With a dead clamp it "
          "ends")
    for text, reaches in ((f"with {torque:g} N·m", braked), ("with the red button", stopped)):
        low, high = first_tries(reaches)
        print(f"    {text}: at {low:.1f} to {high:.1f} V")
    print(f"After a stop without a motor the bus is below 6 V after {dark_after():.0f} s")
    amps = amps_24()
    print(f"24 V: {sum(amps.values()):.2f} A ({', '.join(f'{k} {v:.3f}' for k, v in amps.items())})")
    print(f"5 V from USB: {sum(BOARD_AMPS.values()):.2f} A, the isolator passes {USB_LIMIT:g} A")
    print(f"Permit: {permit_level():.2f} V at relay input 3. With wire 406 broken: "
          f"{broken_ground_level(SUPPLY):.2f} V at {SUPPLY:g} V, {broken_ground_level(calc.BUS['clamp']):.2f} V at the "
          "clamp's top")
    for text, back, ns in can_ringing():
        print(f"CAN, {text}: {100 * back:.0f} % comes back, below 5 % after {ns:.0f} ns of 1,000 ns per bit")


if __name__ == "__main__":
    main()
