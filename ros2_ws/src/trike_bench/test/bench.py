# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""A whole evening at the bench, without a bench: scripted answers, the virtual board, and the tools as they are."""

from __future__ import annotations

import re
from collections.abc import Callable
from pathlib import Path

import numpy as np
import yaml
from world import World

from trike_bench import cli
from trike_bench.board import HAND_IN, Trouble
from trike_bench.book import Book
from trike_bench.link_messages import Input
from trike_bench.person import Person

# A hand goes behind the clear sheet of the rig, or to the leg, only while the contactor is open and the board gives no
# permit (SAFETY.md, rule 2): with the permit, START alone switches the power on. So every question comes in that state,
# and so does every word that sends a hand there (HAND), unless it begins with cutting the power. These may come with
# power, and this is why no hand is needed for them:
WITH_POWER = {
    "the last word before a motion, and it says that all hands are away": ("Type yes to start",),
    "somebody looks through the sheet": (
        "in which hole does the load line hang", "did it turn against the clock", "pencil line meet"),
    "somebody looks at his photo of the label, or only decides": (
        "What is the serial number on its label? Look at your photo", "Does its label say", "What does its label say?",
        "Is it the same one?", "Change its CAN number"),
    "the hand comes after this program": ("later, when the power is off",),
    "somebody listens": ("Did it turn evenly", "What did you hear", "creep evenly", "Did the leg do or sound anything"),
    "somebody reads the 48 V supply, or his own note": (
        "What does the supply show now", "did you write down last", "Look at your note"),
    "it is about what was done before, or about the room": (
        "from 12 to 3 on a clock", "How does the upper rod end sit?", "has been measured. The lower one",
        "Is the air still?", "Did you press the button?",
        "Has nobody moved the foot plate", "Are the motors still in the joints", "What has been done since?",
        "Which motor has got new gears?"),
    "somebody decides how to go on": ("What now?", "Go on all the same"),
    "leg only: a motor tells its angle only with power, and it is limp": (
        "let the leg hang still", "Hold it there", "Take hold of the foot", "Did you shake the leg?",
        "The motors have power and stay limp", "Move each joint slowly by hand"),
    "leg only: a finger, against 3 N·m at most": (
        "Set the gauge", "while you still push", "What did the gauge show", "Take gauge and fingers away")}
HAND = re.compile(r"dry fingers|by hand|[Uu]nplug|the sheet out|on the motor\b")


class Script(Person):
    """Answers at once. `answers` are looked up by a part of the question; what is asked and not in there gets yes.
    `deeds` are commands for the virtual board, done as soon as the program has told this. Three things happen by
    themselves: the thermistor that a program names goes between two fingers, somebody reads what the 48 V supply shows,
    and everybody presses and turns back the red button when a hand is wanted. In every test that uses this, no question
    and no word sends a hand to a motor that has power or could get it (WITH_POWER)."""

    def __init__(self, answers: dict[str, str | Callable[[str], str]] | None = None,
                 deeds: dict[str, str] | None = None) -> None:
        super().__init__()
        self.answers = answers or {}
        self.deeds = {"PRESS A RED BUTTON": "stop", "turn the button back": "release",
                      HAND_IN: "stop", "Turn the red button back": "release"} | (deeds or {})
        self.heard: list[str] = []
        self.world: World | None = None
        self.noted = 0.0            # A, what the supply showed the last time that the program said how warm the motor is

    def _hands(self, flat: str) -> None:
        board = self.board
        if board and board.identity and (board.sees(Input.CONTACTOR_CLOSED) or board.sees(Input.CONTACTOR_PERMITTED)):
            assert any(words in flat for known in WITH_POWER.values() for words in known), (
                f"with 48 V on, or with START alone in the way: {flat}")

    def _order(self, flat: str) -> None:
        """On the rig OUTPUT goes off before START: a contact that is stuck would bring the 48 V back at once."""
        if "START" in flat and not (self.board and self.board.profile in ("leg", "robot")):
            assert re.search(r"OUTPUT[^.]* off\b.*START", flat), f"START before OUTPUT off: {flat}"

    def tell(self, text: str) -> None:
        self.heard.append(text)
        flat = " ".join(text.split())
        self._order(flat)
        if HAND.search(flat) and HAND_IN not in flat:
            self._hands(flat)
        if held := re.search("take the end of thermistor ([1-4])|(Let go of it)", flat):
            self.world.command(f"finger {held[1] or 'off'}")
        if "it presses with" in flat:
            self.noted = self.world.present["supply_A"]
        for part, command in self.deeds.items():
            if part in flat:
                self.world.command(command)

    def _typed(self, prompt: str) -> str:
        self.heard.append(prompt)
        if self.board and self.board.identity:
            self.board.run(0.3)
        flat = " ".join(prompt.split())
        self._order(flat)
        self._hands(flat)
        assert self.heard[-20:].count(prompt) < 10, f"the answer to this is not accepted: {flat}"
        for part, answer in self.answers.items():
            if part in flat:
                return answer(flat) if callable(answer) else answer
        if "What does the supply show now" in flat:
            return f"{self.world.present['supply_A']:.2f}"
        if "did you write down last" in flat or "Look at your note" in flat:
            return f"{self.noted:.2f}"
        return "yes" if "Type yes" in flat else "y" if "(y or n)" in flat else ""

    @property
    def text(self) -> str:
        return " ".join(" ".join(self.heard).split())


TEMPLATE = yaml.safe_load((Path(__file__).resolve().parents[4] / "calibration/template.yaml").read_text("utf-8"))


def not_in_template(content: dict) -> list[str]:
    """What a tool wrote into the calibration file although calibration/template.yaml does not show it."""
    def compare(found, shown, where):
        if not isinstance(found, dict) or where.endswith(("as_delivered", "taken_back")):
            return []
        return ([f"{where}.{k}" for k in found if k not in shown]
                + [x for k, v in found.items() if k in shown for x in compare(v, shown[k], f"{where}.{k}")])

    parts = {k: next(iter(TEMPLATE[k].values())) for k in ("drives", "joints")}
    return (compare({k: v for k, v in content.items() if k not in parts}, TEMPLATE, "")
            + [x for k, shown in parts.items() for v in content[k].values() for x in compare(v, shown, k)])


SCALES = ("position_range", "velocity_range", "torque_range", "kp_max", "kd_max")
STIFF = {0.11: 6600.0, 0.16: 13200.0}       # N·m/rad of the locked arm, by its lever (cad/rig/constants.json)


def ordinary(dut: str = "x4", seed: int = 1) -> dict[str, float]:
    """What every motor and every rig has in life, and what the virtual board leaves out unless it is asked: a gear with
    play that gives, friction that sticks, that is not the same both ways and grows with the load, copper that resists
    more when it is warm, a motor with its own idea of an ampere, a room that gets warmer, and a load cell and rod ends
    as good as chapter 9 asks for. Drawn at random, and always the same for a seed."""
    rng = np.random.default_rng((seed, dut == "x6"))
    u = rng.uniform
    return {"kt": (1.8 if dut == "x4" else 2.1) * u(0.9, 1.1), "own_idea": u(0.9, 1.1),
            "friction": u(0.1, 0.5) if dut == "x4" else u(0.6, 2.0), "friction_static": u(1.0, 1.5),
            "friction_minus": u(1.0, 1.25), "friction_load": u(0.0, 0.03),
            "gear": float(np.exp(u(np.log(2900.0), np.log(25800.0)))),
            "play": np.radians(u(0.03, 0.25 if dut == "x4" else 0.17)), "copper": 0.00393, "kt_warm": u(-0.001, 0.0),
            "sensor": u(-1.0, 1.0), "air": u(18.0, 27.0), "air_rate": u(-0.5, 2.0), "cell_scale": u(0.996, 1.004),
            "cell_zero": u(-2.0, 2.0) / 245.25, "cell_creep": u(0.0, 0.001), "rod": 0.0072, "arm_inertia": 0.00157,
            "face_plate": 0.00016}


class Bench:
    """One motor on one rig over many tests, or one leg. The motors stay the same (seed), the setups change. On the rig
    it is an ordinary() one. real: what is different with this one."""

    def __init__(self, folder: Path, seed: int = 1, profile: str = "bench", real: dict | None = None, **world) -> None:
        self.folder, self.seed, self.profile, self.options = folder, seed, profile, world
        self.real = (ordinary(world.get("dut", "x4"), seed) if profile == "bench" else {}) | (real or {})
        self.path = folder / "calibration" / "test.yaml"
        self.world: World | None = None
        self.person: Script | None = None

    @property
    def book(self) -> Book:
        return Book.open(self.path)

    def know(self, *things: str, seen: bool = True) -> dict:
        """Writes the truth about the motors into the file, as if it had been measured already, after a good first run
        (unless `seen` is false). Returns the truth: of the one motor on the rig, or of all as {joint: truth}. The
        motor with CAN number 7 is called V7."""
        truth = {t["slot"]: t for t in World(self.profile, seed=self.seed, real=self.real, **self.options).truth["drives"]}
        for t in truth.values():        # what goes with the motor's own idea of an ampere
            for name in ("torque_range", "kp_max", "kd_max"):
                t[f"motion_{name}"] *= self.real.get("own_idea", 1.0)
        book = self.book
        book.content["synthetic"] = True
        for slot, t in truth.items():
            if not t["present"]:
                continue
            serial = f"V{t['node']}"
            drive = book.content["drives"].setdefault(serial, {})
            drive |= {"model": "X6" if "X6" in t["model"] else "X4", "name": t["model"], "can_id": t["node"]}
            known = {"direction": {"value": t["direction"]},
                     "torque_per_amp": {"value": t["torque_per_amp"], "error": 0.01 * t["torque_per_amp"],
                                        "friction": t["friction"]},
                     "motion": {n: t[f"motion_{n}"] for n in SCALES} | {"decided": list(SCALES)},
                     "first_motion": {"ms": 50}}
            drive |= {k: known[k] | {"date": "2026-01-01"} for k in ("first_motion",) * seen + things if k in known}
            if self.profile == "bench" and seen:
                rotor = self.real.get("inertia", t["inertia"])
                drive["feels"] = {"amps": rotor / t["torque_per_amp"], "date": "2026-01-01"}
            if self.profile == "bench":
                book.content["on_rig"] = serial
                book.content["load_cell"] = {"newton_per_mV_per_V": 245.25, "zero": 0.0, "date": "2026-01-01"}
            elif "zero" in things:
                book.content["joints"][slot] = {"drive": serial, "can_id": t["node"], "zero": t["drive_zero"],
                                                "date": "2026-01-01"}
        book.save()
        return truth["dut"] if self.profile == "bench" else truth

    def braked(self, *buttons: bool, made_on: str = "") -> None:
        """Good rows of `first-braking` with the disc, as if somebody had taken them long ago. buttons: with the red
        button? Without a word both rows."""
        for button in buttons or (False, True):
            run = self.folder / f"runs/2026-01-01_00000{button:d}_first-braking"
            run.mkdir(parents=True, exist_ok=True)
            about = {"command": "first-braking", "setup": "B", "date": "2026-01-01T00:00:00", "ended": "complete",
                     "made_on": made_on or self.book.marks()[0], "drive": {"serial": self.book.on_rig()},
                     "settings": {"button": button}}
            result = {"good": True, "setup": "B", "clamp": "works alone" if button else "works"}
            for name, content in (("run", about), ("result", result)):
                (run / f"{name}.yaml").write_text(yaml.safe_dump(content), encoding="utf-8")

    def run(self, command: str, *arguments: str, bench: str = "free", answers: dict | None = None,
            deeds: dict | None = None, prepare: Callable[[World], None] = lambda world: None, real: dict | None = None,
            **world) -> dict:
        options = self.options | world
        lever = options.get("arm_length", 0.16 if options.get("dut") == "x6" else 0.11)
        real = {"arm_stiffness": STIFF[lever]} | self.real | (real or {}) if self.profile == "bench" else real
        self.world = World(self.profile, bench=bench, seed=self.seed, real=real, **options)
        prepare(self.world)
        self.person = Script(answers, deeds)
        self.person.world = self.world
        if self.profile != "bench" and len(cli.COMMANDS[command].profiles) > 1:
            arguments = ("--profile", self.profile, *arguments)
        options = cli.parser().parse_args([command, *arguments])
        result = cli.perform(command, options, self.book, self.person, self.world, self.folder / "runs")
        assert not not_in_template(self.book.content)
        return result


__all__ = ["Bench", "Script", "Trouble", "World", "ordinary"]
