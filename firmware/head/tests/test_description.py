# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""link.yaml, head.yaml and what the generator makes of them.

    python3 tests/test_description.py
"""

from __future__ import annotations

import copy
import ctypes
import re
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "firmware/head/python"))

try:
    import yaml  # noqa: F401
except ImportError:
    print("needs PyYAML")
    sys.exit(77)

from firmware.head import generate, write_doc  # noqa: E402
from trike_head_link import encode  # noqa: E402
from trike_head_link import messages as msg  # noqa: E402
from trike_head_link.link import PacketReader  # noqa: E402

HEAD, PLAN, DRIVE = "firmware/head/head.yaml", "robot/expression.yaml", "cad/head/drive.yaml"


class Description(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.data = generate.load()

    def test_everything_generated_is_up_to_date(self) -> None:
        for name, text in generate.outputs(self.data).items():
            with self.subTest(name):
                self.assertEqual((ROOT / name).read_text(encoding="utf-8"), text,
                                 "run `python3 -m firmware.head.generate`")

    def test_both_languages_put_every_field_in_the_same_place(self) -> None:
        header = (ROOT / "firmware/head/core/include/head/link_messages.hpp").read_text(encoding="utf-8")
        for number, kind in msg.MESSAGES.items():
            with self.subTest(kind.__name__):
                size = int(re.search(rf"static_assert\(sizeof\({kind.__name__}\) == (\d+)", header)[1])
                self.assertEqual(ctypes.sizeof(kind), size)
                self.assertLessEqual(size, generate.MAX_PAYLOAD)
                self.assertEqual(size % 4, 0)

    def test_limits_come_from_the_robot(self) -> None:
        plan = generate.read(ROOT / "robot/expression.yaml")
        for joint in self.data["joints"]:
            source = plan["joints"].get(joint["name"])
            if source:
                self.assertEqual(joint["range"], source["range_deg"])
                self.assertEqual(joint["stop"], source["stop_deg"])
        self.assertEqual(self.data["watchdog"], plan["data"]["watchdog"])
        self.assertEqual(self.data["guard"], plan["guard"])

    def test_no_servo_can_make_its_clutch_slip_or_break_its_maker_s_limits(self) -> None:
        plan = generate.read(ROOT / "robot/expression.yaml")
        for joint in self.data["joints"]:
            self.assertIn("clutch", joint)
            if joint["clutch"]:
                steepest = max(abs((b[1] - a[1]) / (b[0] - a[0])) for a, b in zip(joint["drive"], joint["drive"][1:]))
                self.assertLessEqual(joint["force"] * steepest, 0.8 * joint["clutch"] + 1e-9, joint["name"])
        # Together the small servos want more than their converter gives, so the firmware shares it out
        budget = self.data["head"]["safety"]["most_amps_5v"]
        self.assertLessEqual(budget, 0.9 * plan["power"]["small_servos"]["converter_amps"] + 1e-9)

    def test_neither_link_takes_a_packet_of_the_other_for_its_own(self) -> None:
        legs = ROOT / "ros2_ws/src/trike_bench"
        if not (legs / "trike_bench/framing.py").exists():
            self.skipTest("the legs' programs are not here")
        sys.path.insert(0, str(legs))
        from trike_bench import framing, link_messages
        for kind in msg.MESSAGES.values():
            self.assertEqual(framing.Decoder().feed(encode(kind(), 1, 2)), [], kind.__name__)
        for kind in link_messages.MESSAGES.values():
            self.assertEqual(PacketReader().feed(framing.encode(kind(), 1, 2)), [], kind.__name__)

    def changed(self, folder: str, file: str, place: tuple, change: dict) -> dict:
        """What the generator makes of the four files when one place in one of them reads differently."""
        for name in (HEAD, PLAN, DRIVE, "firmware/head/link.yaml"):
            data = part = generate.read(ROOT / name)
            if name == file:
                for step in place:
                    part = part[step]
                part.update(change)
            copied = Path(folder, name)
            copied.parent.mkdir(parents=True, exist_ok=True)
            copied.write_text(yaml.safe_dump(data), encoding="utf-8")
        return generate.load(Path(folder))

    def test_every_servo_that_may_sit_at_a_joint_works_there(self) -> None:
        for name, joint in self.data["head"]["joints"].items():
            for kind in joint["types"]:
                with self.subTest(f"{name}: {kind}"), tempfile.TemporaryDirectory() as folder:
                    data = self.changed(folder, DRIVE, ("joints", name), {"servo": f"{kind}-T"})
                    self.assertEqual([j["model"] for j in data["joints"] if j["name"] == name], [kind])

    def test_the_generator_refuses_what_cannot_work(self) -> None:
        head, plan, drive, joints = HEAD, PLAN, DRIVE, ("joints",)
        cases = [
            (plan, ("balance", "neck_pitch", "full"), {"friction": 0.5}, "too weak for the friction"),
            (plan, ("balance", "jaw"), {"per_radian": 0.4}, "too weak for the friction and the spring"),
            (plan, ("guard",), {"nose_up_plus_ear": 12}, "a rule that the firmware does not know"),
            (plan, ("guard", "with_half_the_turn"), {"jaw_plus_ear": 12}, "a rule that the firmware does not know"),
            (plan, ("guard", "with_half_the_turn"), {"nose_up_plus_tilt": 40}, "cannot reach their stops"),
            (plan, ("guard", "with_half_the_turn"), {"nose_down_plus_jaw": 24}, "guard, legs"),
            (drive, (*joints, "neck_pitch"), {"clutch_nm": 1.4}, "make its clutch slip"),
            (plan, (*joints, "left_lid"), {"speed": 2500}, "cannot turn that fast"),
            (plan, (*joints, "neck_roll"), {"range_deg": [-25, 30]}, "do not fit each other"),
            (drive, (*joints, "jaw"), {"servo": "XC430-W240-T"}, "allows XL330-M288 there, but no XC430-W240"),
            (drive, (*joints, "neck_pitch"), {"home": "low"}, "with the nose down"),
            (head, (*joints, "jaw"), {"servo": 15}, "share a servo number"),
            (head, (*joints, "jaw", "types"), {"XL330-M288": [0.4, 0.72]}, "is too soft"),
            (head, ("safety",), {"most_amps_5v": 6.0}, "leave the 5 V converter"),
            (head, ("safety",), {"most_amps_5v": -1}, "larger than zero"),
            (head, ("safety",), {"servo_watchdog": 0}, "larger than zero"),
            (head, ("safety",), {"servo_watchdog": float("inf")}, "larger than zero"),
            (head, ("safety", "dead"), {"time": -0.3}, "larger than zero"),
            (head, ("safety", "held", "thin"), {"time": 0}, "larger than zero"),
            (head, ("safety", "held"), {"give_way": [1.5, -3.0, 6.0]}, "larger than zero"),
            (head, ("safety", "held"), {"give_way": [6.0, 3.0, 1.5]}, "wait longer each time"),
            (head, ("safety", "held"), {"soft": 25}, "larger than 1"),
            (head, ("safety",), {"gone_12v": 12.0}, "count as switched off"),
            (head, (*joints, "neck_pitch"), {"hold": [0.55, 1.2]}, "more than its whole force"),
            (plan, ("data",), {"watchdog": 0}, "larger than zero"),
            (plan, (*joints, "jaw"), {"speed": -150}, "larger than zero"),
        ]
        for file, place, change, reason in cases:
            with self.subTest(change), tempfile.TemporaryDirectory() as folder:
                with self.assertRaisesRegex(generate.DescriptionError, reason):
                    self.changed(folder, file, place, change)

    def test_the_fingerprint_changes_with_every_number_but_not_with_an_explanation(self) -> None:
        def after(change) -> int:
            data = copy.deepcopy(self.data)
            change(data)
            return generate.fingerprint(data)

        now = self.data["fingerprint"]
        self.assertEqual(msg.FINGERPRINT, now)
        self.assertNotEqual(after(lambda d: d["head"]["safety"].update(hold=d["head"]["safety"]["hold"] + 0.01)), now)
        self.assertNotEqual(after(lambda d: d["joints"][3]["range"].reverse()), now)
        self.assertNotEqual(after(lambda d: d["link"]["enums"]["Mood"]["values"].update(CALM=[9, "Content"])), now)
        self.assertNotEqual(after(lambda d: d["link"]["messages"]["Move"]["fields"][0].update(name="other")), now)
        self.assertEqual(after(lambda d: d["link"]["enums"]["Mood"]["values"]["CALM"].__setitem__(1, "Other")), now)
        self.assertEqual(after(lambda d: d["link"]["messages"]["Move"].update(doc="Other words")), now)
        self.assertEqual(after(lambda d: d["link"]["messages"]["Move"]["fields"][0].update(doc="Other words")), now)

    def test_the_guide_explains_every_word_that_the_eyes_can_show(self) -> None:
        here = Path(__file__).resolve().parents[1]
        guide = (here / "README.md").read_text(encoding="utf-8")
        program = (here / "core/src/head.cpp").read_text(encoding="utf-8")
        words = set(re.findall(r'"([A-Z]{2,}(?: [A-Z]+)*)"', program))
        self.assertGreater(len(words), 20)
        for word in words - {"LOOKING"}:  # needs no explanation, it is gone after a moment
            self.assertIn(f"`{word}`", guide)

    def test_the_guide_names_tests_that_exist(self) -> None:
        here = Path(__file__).resolve().parent
        tests = "".join(file.read_text(encoding="utf-8") for file in here.glob("test_*.cpp"))
        rows = write_doc.limits(self.data)[2:-1]
        self.assertGreater(len(rows), 10)
        for row in rows:
            self.assertIn(f'TEST_CASE("{row.split(" | ")[-1].removesuffix(" |")}")', tests)

    def test_mistakes_in_the_description_are_found(self) -> None:
        def broken(change) -> None:
            data = copy.deepcopy(self.data)
            change(data)
            with self.assertRaises(generate.DescriptionError):
                generate.check_link(data)
                generate.check_head(data)

        broken(lambda d: d["link"]["messages"]["Move"].update(id=0x82))
        broken(lambda d: d["link"]["messages"]["Hello"].update(id=0x02))
        broken(lambda d: d["head"]["moods"]["GRUMPY"].update(pitch=40))
        broken(lambda d: d["head"]["moods"]["SURPRISED"].update(pitch=20))
        broken(lambda d: d["head"]["moods"].pop("CALM"))


if __name__ == "__main__":
    unittest.main()
