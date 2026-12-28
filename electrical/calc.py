# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""All sizing of the electrics, with its assumptions. Prints every result:

    python -m electrical.calc

Robot numbers come from robot/robot.yaml. Everything else that goes in is written down here with its source:
maker (datasheet), estimated, or calculated. Nothing is measured yet.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from robot.definition import load

ROBOT = load()
BUS = ROBOT["bus_voltage"]

# --- assumptions -----------------------------------------------------------------------------------------------------
AMBIENT = 30.0                      # °C, air around the wires (estimated)
COPPER = 0.00393                    # 1/K, how copper's resistance grows with temperature
HOT_WINDING = 100.0                 # °C, a motor winding after minutes of hard work (the maker's test limit)
STALL_ARMS = {"X4": 21.2, "X6": 29.1}           # maker: phase current at the stall torque
EFFICIENCY = {"X4": 0.647, "X6": 0.727}         # maker: at the rated point
IDLE_CURRENT = {"X4": 0.9, "X6": 0.9}           # A, maker: turning freely at no-load speed

SUPPLY_VOLTAGE = 48.0               # V, what the 48 V supply is set to
SUPPLY_LIMIT = 15.0                 # A, the largest current limit of the supplies in bill.yaml
SUPPLY_OVP = 52.0                   # V, the supply's own over-voltage protection

BUS_CAPACITOR = 4.7e-3              # F, C1
CLAMP_CAPACITOR = 0.8e-3            # F, maker: on the clamp board
CAPACITOR_TOLERANCE = 0.20          # maker: ± on electrolytic capacitors
PRECHARGE = 22.0                    # ohm, R1
BLEEDER = 1000.0                    # ohm, R3 and R4
CLAMP_ON = (2.35, 2.50)             # V above the supply side, maker
CLAMP_OFF = (0.50, 0.75)            # V above the supply side, maker
BRAKE_RESISTOR = 2.0                # ohm, R2, comes with the clamp
CONTACTOR_AMPS = 20.0               # A, K1 and K2 at 48 to 75 V DC, three contacts in series (maker's catalog, found in
                                    # a search summary)
PLUG_AMPS = 15.0                    # A, XT30(2+2) for as long as you like (maker, from a search summary)
STANDBY = 0.2                       # A, bleeder, voltmeter and three idle drives' electronics (estimated)

WATCHDOG_HOLD = 0.20                # s, the longest that K3 stays on after the last heartbeat (simulate.py checks it)
REFERENCE = 2.495                   # V, TL431B
REFERENCE_TOLERANCE = 0.005         # maker
COMPARATOR_OFFSET = 0.005           # V, maker: LM339 at 25 °C
SENSE_TOP = 100e3                   # ohm, 0.1 %
SENSE_UPPER = 1.0e3                 # ohm, 0.1 %, above the 80 % tap
SENSE_LOWER = 3.9e3                 # ohm, 0.1 %, below the tap
RESISTOR_TOLERANCE = 0.001


# --- wires -----------------------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Gauge:
    """Fine-strand copper with silicone insulation (typical catalog values)."""

    awg: int
    area: float                     # mm²
    outside: float                  # mm

    @property
    def resistance(self) -> float:  # ohm per meter at 20 °C
        return 0.0175 / self.area


GAUGES = {g.awg: g for g in (
    Gauge(12, 3.31, 4.5), Gauge(14, 2.08, 3.5), Gauge(16, 1.31, 3.0), Gauge(18, 0.82, 2.3), Gauge(20, 0.52, 1.8),
    Gauge(22, 0.33, 1.7), Gauge(24, 0.20, 1.6), Gauge(26, 0.13, 1.5))}
BUNDLED = 0.7                       # current of a wire in a duct, a sleeve or a bundle of up to four, against free air
MAX_RISE = 40.0                     # K, what we allow. Silicone stands 180 °C, plugs and terminals want less than 85


def temperature_rise(awg: int, amps: float, ambient: float = AMBIENT) -> float:
    """How much warmer than the air a wire gets in the end, alone in still air, in K.

    Free convection from a thin cylinder (Churchill and Chu) and radiation. The insulation's own drop is small.
    """
    g = GAUGES[awg]
    d = g.outside / 1000
    rise = 1.0
    for _ in range(60):
        copper = ambient + rise
        heat = amps ** 2 * g.resistance * (1 + COPPER * (copper - 20))              # W per meter
        film = ambient + rise / 2
        k, nu, pr = 0.0242 + 7.5e-5 * film, (13.3 + 0.092 * film) * 1e-6, 0.71      # air
        rayleigh = 9.81 / (film + 273) * max(rise, 1e-3) * d ** 3 / nu ** 2 * pr
        nusselt = (0.60 + 0.387 * rayleigh ** (1 / 6) / (1 + (0.559 / pr) ** (9 / 16)) ** (8 / 27)) ** 2
        radiation = 0.9 * 5.67e-8 * ((copper + 273) ** 4 - (ambient + 273) ** 4) / max(rise, 1e-3)
        h = nusselt * k / d + radiation
        rise += 0.5 * (heat / (h * math.pi * d) - rise)
        if rise > 500:
            return math.inf
    return rise


def ampacity(awg: int, bundled: bool = True, rise: float = MAX_RISE) -> float:
    """The steady current that warms the wire by `rise`."""
    low, high = 0.0, 200.0
    for _ in range(40):
        middle = (low + high) / 2
        low, high = (middle, high) if temperature_rise(awg, middle) < rise else (low, middle)
    return low * (BUNDLED if bundled else 1.0)


def blow_current(rating: float) -> float:
    """What a blade fuse may carry for minutes before it opens (maker: 135 % within 10 minutes)."""
    return 1.35 * rating


# --- what the drives take from the bus -------------------------------------------------------------------------------

def copper_loss(drive: str, torque: float, winding: float = 20.0) -> float:
    """Heat in the three windings of one drive that gives this torque."""
    d = ROBOT["drives"][drive]
    amps = STALL_ARMS[drive] if torque == d["stall_torque"] else torque / d["torque_per_phase_arms"]
    phase = d["line_resistance"] / 2 * (1 + COPPER * (winding - 20.0))
    return 3 * amps ** 2 * phase


def bus_power(drive: str, torque: float, rpm: float = 0.0, winding: float = 20.0) -> float:
    """Copper loss, output power, and the friction that a free-running drive shows, scaled with speed."""
    d = ROBOT["drives"][drive]
    turning = abs(rpm) / d["no_load_speed_rpm"]
    friction = IDLE_CURRENT[drive] * d["rated_voltage"] * turning
    return copper_loss(drive, torque, winding) + torque * rpm * math.tau / 60 + friction


@dataclass(frozen=True)
class Load:
    text: str
    watts: float
    seconds: float | None           # None: for as long as you like

    def amps(self, volts: float) -> float:
        return self.watts / volts


def leg_joints(leg: str = "rl") -> list[dict]:
    """The joints of a leg. A hind leg (rl) has three X4. A front leg (fl) has two X4, and an X6 in its knee."""
    return [j for j in ROBOT["joints"] if j["leg"] == leg]


def leg_power(leg: str, torque: str = "torque_limit", speed: float = 2.0) -> float:
    """W that a leg takes, windings hot, while all its joints push with this torque and turn with this speed (rad/s)."""
    return sum(copper_loss(j["drive"], j[torque], HOT_WINDING) + j[torque] * speed for j in leg_joints(leg))


def leg_speed(leg: str, amps: float) -> float:
    """rpm at which all joints of a leg, each at its torque limit, together take these amperes at 48 V."""
    standing = leg_power(leg, speed=0.0)
    return (SUPPLY_VOLTAGE * amps - standing) / (leg_power(leg, speed=1.0) - standing) * 60 / math.tau


def knee_power(leg: str) -> float:
    """W that the drive of the knee takes at its torque limit and its speed limit at the same time, winding hot."""
    j = next(j for j in leg_joints(leg) if j["kind"] == "flexion")
    return bus_power(j["drive"], j["torque_limit"], ROBOT["drives"][j["drive"]]["speed_limit_rpm"], HOT_WINDING)


def loads() -> dict[str, Load]:
    x4, x6 = ROBOT["drives"]["X4"], ROBOT["drives"]["X6"]
    hold = x4["continuous_torque_by_rpm"][0]
    return {
        "x4_hold": Load(f"One X4 holds {hold:g} N·m", bus_power("X4", hold, 0, 80), None),
        "x4_rated": Load("One X4 at its rated 10.5 N·m and 83 rpm (maker's efficiency)",
                         10.5 * 83 * math.tau / 60 / EFFICIENCY["X4"], 600),
        "x4_limit": Load("One X4 at a leg's torque limit, 21 N·m, standing still, hot",
                         copper_loss("X4", 21, HOT_WINDING), 34),
        "x4_four": Load("Four X4 at this limit at the same time, the most that fits on one CAN line",
                        4 * copper_loss("X4", 21, HOT_WINDING), 34),
        "x4_stall": Load("One X4 at its stall torque, 36 N·m, hot", copper_loss("X4", x4["stall_torque"], HOT_WINDING),
                         5),
        "x6_rated": Load("One X6 at its rated 20 N·m and 153 rpm (maker's efficiency)",
                         20 * 153 * math.tau / 60 / EFFICIENCY["X6"], 600),
        "x6_half": Load("One X6 at 30 N·m, standing still, hot", copper_loss("X6", 30, HOT_WINDING), 15),
        "x6_cold": Load("One X6 at 60 N·m, standing still, winding at 20 °C", copper_loss("X6", x6["stall_torque"]), 5),
        "x6_stall": Load("One X6 at 60 N·m, standing still, winding at 100 °C",
                         copper_loss("X6", x6["stall_torque"], HOT_WINDING), 5),
        "leg": Load("The leg: all three X4 at their torque limits, hot, each at 2 rad/s", leg_power("rl"), 10),
        "leg_x6": Load("A leg with an X6 in its knee: two X4 and the X6 at their torque limits, hot, each at 2 rad/s",
                       leg_power("fl"), 10),
    }


def robot_loads() -> dict[str, Load]:
    """The whole robot, for the plan in robot.md."""
    joints = ROBOT["joints"]

    def limits(some: list[dict], winding: float) -> float:
        return sum(copper_loss(j["drive"], j["torque_limit"], winding) for j in some)

    in_a_leg = {leg: [j for j in joints if j["leg"] == leg and not j["name"].endswith("_roll")] for leg in ("fl", "rl")}
    return {
        "walk": Load("Walking, with computer and sensors (assumed in the design record: 150 to 280 W)", 280, None),
        "cold": Load("All twelve drives at their torque limits, standing still, 20 °C", limits(joints, 20), 30),
        "hot": Load("The same with windings at 100 °C", limits(joints, HOT_WINDING), 30),
        "stall": Load("All twelve at their stall torque, 20 °C",
                      sum(copper_loss(j["drive"], ROBOT["drives"][j["drive"]]["stall_torque"])
                                                                     for j in joints), 5),
        "front": Load("Branch of a front leg: pitch and elbow at their limits, 100 °C",
                      limits(in_a_leg["fl"], HOT_WINDING), 30),
        "hind": Load("Branch of a hind leg: pitch and knee at their limits, 100 °C",
                     limits(in_a_leg["rl"], HOT_WINDING), 30),
    }


# --- braking energy --------------------------------------------------------------------------------------------------

def regeneration(drive: str, at_no_load_speed: bool = False) -> tuple[float, float]:
    """The most power one drive can push back into the bus, and the torque where that happens.

    Braking at the firmware's speed limit, or at the highest speed the drive reaches by itself: what the shaft gives
    minus the copper loss. Friction in the gears, which helps, is left out.
    """
    d = ROBOT["drives"][drive]
    speed = d["no_load_speed_rpm" if at_no_load_speed else "speed_limit_rpm"] * math.tau / 60
    best = max((torque * speed - copper_loss(drive, torque), torque)
               for torque in [d["peak_torque"] * i / 200 for i in range(1, 200)])
    return best


def leg_regeneration(leg: str = "rl") -> float:
    """W, the most that all drives of a leg can push back at the same moment."""
    return sum(regeneration(j["drive"], at_no_load_speed=True)[0] for j in leg_joints(leg))


def clamp_power(supply: float = SUPPLY_VOLTAGE) -> float:
    """W that the clamp's resistor burns while it is on."""
    return (supply + CLAMP_ON[1]) ** 2 / BRAKE_RESISTOR


def time_to_limit(watts: float) -> float:
    """Seconds until this power takes the bus from the supply's voltage past the drives' limit, if nothing burns it."""
    limit = min(d["max_voltage"] for d in ROBOT["drives"].values())
    return 0.5 * bus_capacitance() * (limit ** 2 - SUPPLY_VOLTAGE ** 2) / watts


def bus_capacitance(low: bool = False) -> float:
    return (BUS_CAPACITOR + CLAMP_CAPACITOR) * (1 - CAPACITOR_TOLERANCE if low else 1)


def voltage_after(energy: float, start: float, capacitance: float) -> float:
    """Bus voltage after `energy` joules went into the capacitors and nothing took them out."""
    return math.sqrt(start ** 2 + 2 * energy / capacitance)


# --- thresholds of the supervisor board ------------------------------------------------------------------------------

def sense_ratio() -> float:
    lower = SENSE_UPPER + SENSE_LOWER
    return lower / (lower + SENSE_TOP)


def threshold(reference: float) -> tuple[float, float, float]:
    """Lowest, middle and highest voltage at which a comparator changes, for a reference voltage at its input."""
    ratio = sense_ratio()
    middle = reference / ratio
    spread = REFERENCE_TOLERANCE + 2 * RESISTOR_TOLERANCE + COMPARATOR_OFFSET / reference
    return middle * (1 - spread), middle, middle * (1 + spread)


def trip() -> tuple[float, float, float]:
    return threshold(REFERENCE)


def charged_fraction() -> float:
    """K2 closes when the bus has reached this share of the supply voltage."""
    return SENSE_LOWER / (SENSE_UPPER + SENSE_LOWER)


def precharge_time(supply: float = SUPPLY_VOLTAGE) -> float:
    """Seconds until the bus reaches the fraction at which K2 closes."""
    end = supply - STANDBY * PRECHARGE
    return -PRECHARGE * bus_capacitance() * math.log(1 - charged_fraction() * supply / end)


# --- CAN -------------------------------------------------------------------------------------------------------------

FRAME_BITS = (111, 135)             # standard frame, 8 bytes, with the pause after it: without and with all stuff bits


def can_load(drives: int, hz: float | None = None) -> tuple[float, float]:
    """Share of the bus that is busy: one command and one reply per drive and cycle."""
    hz = hz or ROBOT["control"]["loop_hz"]
    return tuple(2 * drives * hz * bits / ROBOT["control"]["can_bitrate"] for bits in FRAME_BITS)


# --- report ----------------------------------------------------------------------------------------------------------

def box_heat() -> dict[str, float]:
    """W inside the electronics box in normal use at 15 A (maker's and estimated values)."""
    return {"coils of K1 and K2": 2 * 5.4, "stop relay KS": 4.0, "coils of K3 and K5": 2.0,
            "both bleeders": 2 * 48 ** 2 / BLEEDER,
            "contacts, fuses, clamp at 15 A": 7.0, "5 V converter, Teensy, boards": 3.5}


def main() -> None:
    print("Loads at the bus (calculated)")
    for load_ in loads().values():
        lasts = "for as long as you like" if load_.seconds is None else f"for about {load_.seconds:g} s"
        print(f"  {load_.text:<66} {load_.watts:5.0f} W  {load_.amps(48):5.1f} A at 48 V  "
              f"{load_.amps(42):5.1f} A at 42 V  {lasts}")

    print("\nWires: steady current for 40 K above 30 °C air (calculated)")
    for awg, g in GAUGES.items():
        print(f"  {awg} AWG  {g.area:4.2f} mm²  {1000 * g.resistance:5.1f} mohm/m   "
              f"free {ampacity(awg, False):5.1f} A   bundled {ampacity(awg):5.1f} A")

    print("\nBraking (calculated)")
    for name in ("X4", "X6"):
        (watts, torque), (most, there) = regeneration(name), regeneration(name, at_no_load_speed=True)
        print(f"  {name}: at most {watts:.0f} W back into the bus at its speed limit ({torque:.0f} N·m), "
              f"{most:.0f} W at its no-load speed ({there:.0f} N·m). "
              f"Without a clamp the bus would pass 55 V after {1000 * time_to_limit(most):.0f} ms")
    print(f"  the three drives of the leg together: {leg_regeneration():.0f} W, with an X6 in the knee "
          f"{leg_regeneration('fl'):.0f} W")
    print(f"  the clamp's resistor takes {clamp_power():.0f} W while it is on")
    print(f"  the clamp switches on at {SUPPLY_VOLTAGE + CLAMP_ON[1]:.1f} V with the supply at {SUPPLY_VOLTAGE:g} V, "
          f"at {BUS['full'] + CLAMP_ON[1]:.1f} V with {BUS['full']:g} V")

    low, middle, high = trip()
    print(f"\nTrip: {low:.2f} to {high:.2f} V, middle {middle:.2f} V")
    print(f"K2 closes at {100 * charged_fraction():.0f} % of the supply, after about {1000 * precharge_time():.0f} ms")
    print(f"Precharge resistor: {SUPPLY_VOLTAGE / PRECHARGE:.1f} A and {SUPPLY_VOLTAGE ** 2 / PRECHARGE:.0f} W "
          f"at the first moment, {0.5 * bus_capacitance() * SUPPLY_VOLTAGE ** 2:.1f} J per charge")
    tau = BLEEDER * bus_capacitance()
    print(f"Bus with a broken clamp, without drives and voltmeter: below 10 V after {tau * math.log(48 / 10):.0f} s, "
          f"below 6 V after {tau * math.log(48 / 6):.0f} s")

    print("\nCAN load at full rate")
    for n in (1, 2, 3, 4):
        a, b = can_load(n)
        print(f"  {n} drives: {100 * a:.0f} to {100 * b:.0f} %")

    heat = box_heat()
    print(f"\nHeat in the box: {sum(heat.values()):.0f} W ({', '.join(f'{k} {v:.1f}' for k, v in heat.items())})")


if __name__ == "__main__":
    main()
