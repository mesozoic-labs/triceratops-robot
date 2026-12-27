"""A whole evening at the bench, without a bench: scripted answers, the virtual board, and the tools as they are."""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path

import yaml
from world import World

from trike_bench import cli
from trike_bench.board import Trouble
from trike_bench.book import Book
from trike_bench.person import Person


class Script(Person):
    """Answers at once. `answers` are looked up by a part of the question; what is asked and not in there gets yes.
    `deeds` are commands for the virtual board, done as soon as the program has told this."""

    def __init__(self, answers: dict[str, str | Callable[[str], str]] | None = None,
                 deeds: dict[str, str] | None = None) -> None:
        super().__init__()
        self.answers, self.deeds = answers or {}, deeds or {}
        self.heard: list[str] = []
        self.world: World | None = None

    def tell(self, text: str) -> None:
        self.heard.append(text)
        flat = " ".join(text.split())
        for part, command in self.deeds.items():
            if part in flat:
                self.world.command(command)

    def _typed(self, prompt: str) -> str:
        self.heard.append(prompt)
        if self.board and self.board.identity:
            self.board.run(0.3)
        flat = " ".join(prompt.split())
        assert self.heard[-20:].count(prompt) < 10, f"the answer to this is not accepted: {flat}"
        for part, answer in self.answers.items():
            if part in flat:
                return answer(flat) if callable(answer) else answer
        return "yes" if "Type yes" in flat else "y" if "(y or n)" in flat else ""

    @property
    def text(self) -> str:
        return " ".join(" ".join(self.heard).split())


TEMPLATE = yaml.safe_load((Path(__file__).resolve().parents[4] / "calibration/template.yaml").read_text("utf-8"))


def not_in_template(content: dict) -> list[str]:
    """What a tool wrote into the calibration file although calibration/template.yaml does not show it."""
    def compare(found, shown, where):
        if not isinstance(found, dict) or where.endswith("as_delivered"):
            return []
        return ([f"{where}.{k}" for k in found if k not in shown]
                + [x for k, v in found.items() if k in shown for x in compare(v, shown[k], f"{where}.{k}")])

    parts = {k: next(iter(TEMPLATE[k].values())) for k in ("drives", "joints")}
    return (compare({k: v for k, v in content.items() if k not in parts}, TEMPLATE, "")
            + [x for k, shown in parts.items() for v in content[k].values() for x in compare(v, shown, k)])


SCALES = ("position_range", "velocity_range", "torque_range", "kp_max", "kd_max")


class Bench:
    """One motor on one rig over many tests, or one leg. The motors stay the same (seed), the setups change."""

    def __init__(self, folder: Path, seed: int = 1, profile: str = "bench", **world) -> None:
        self.folder, self.seed, self.profile, self.options = folder, seed, profile, world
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
        truth = {t["slot"]: t for t in World(self.profile, seed=self.seed, **self.options).truth["drives"]}
        book = self.book
        book.content["synthetic"] = True
        for slot, t in truth.items():
            if not t["present"]:
                continue
            serial = f"V{t['node']}"
            drive = book.content["drives"].setdefault(serial, {})
            drive |= {"model": "X6" if "X6" in t["model"] else "X4", "name": t["model"], "can_id": t["node"]}
            known = {"direction": {"value": t["direction"]}, "torque_per_amp": {"value": t["torque_per_amp"],
                                                                                      "friction": t["friction"]},
                     "motion": {n: t[f"motion_{n}"] for n in SCALES} | {"decided": list(SCALES)},
                     "first_motion": {"ms": 50}}
            drive |= {k: known[k] | {"date": "2026-01-01"} for k in ("first_motion",) * seen + things if k in known}
            if self.profile == "bench":
                book.content["on_rig"] = serial
            elif "zero" in things:
                book.content["joints"][slot] = {"drive": serial, "can_id": t["node"], "zero": t["drive_zero"],
                                                "date": "2026-01-01"}
        book.save()
        return truth["dut"] if self.profile == "bench" else truth

    def run(self, command: str, *arguments: str, bench: str = "free", answers: dict | None = None,
            deeds: dict | None = None, prepare: Callable[[World], None] = lambda world: None, **world) -> dict:
        self.world = World(self.profile, bench=bench, seed=self.seed, **(self.options | world))
        prepare(self.world)
        self.person = Script(answers, deeds)
        self.person.world = self.world
        if self.profile != "bench" and len(cli.COMMANDS[command].profiles) > 1:
            arguments = ("--profile", self.profile, *arguments)
        options = cli.parser().parse_args([command, *arguments])
        result = cli.perform(command, options, self.book, self.person, self.world, self.folder / "runs")
        assert not not_in_template(self.book.content)
        return result


__all__ = ["Bench", "Script", "Trouble", "World"]
