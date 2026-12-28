# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Whatever happened to the leg: a person who does what the answers of /trike/why and /trike/arm say gets it to work
again. Here somebody has to press START, as on the real box, and the launch is a program of its own."""

import contextlib
import os
import re
import signal
import subprocess
import time
from pathlib import Path

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from domain_coordinator import domain_id
from std_srvs.srv import Trigger


class Person:
    """Somebody with a USB cable, a red button, a START button and two terminals."""

    def __init__(self, folder: Path) -> None:
        self.folder, self.port, self.programs = folder, folder / "board", {}
        self.node = rclpy.create_node("person")

    def run(self, name: str, *words) -> None:
        """What it says goes into a file: a pipe that nobody reads would stop it."""
        with (self.folder / name).open("w", encoding="utf-8") as told:
            self.programs[name] = subprocess.Popen([str(w) for w in words], stdin=subprocess.PIPE, stdout=told,
                                                   stderr=subprocess.STDOUT, start_new_session=True)

    def told(self, name: str) -> str:
        return (self.folder / name).read_text(encoding="utf-8")

    def until(self, done, seconds: float, what: str) -> None:
        end = time.monotonic() + seconds
        while not done():
            assert time.monotonic() < end, f"after {seconds} s still not: {what}\n{self.told('launch')[-3000:]}"
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def switch_box_on(self) -> None:
        board = get_package_prefix("trike_hardware") + "/lib/trike_hardware/virtual_board"
        self.run("board.txt", "stdbuf", "-oL", board, "--profile", "leg", "--calibrated", "--start-by-hand", "--port",
                 self.port)
        self.until(self.port.exists, 10.0, "a port")

    def launch(self) -> None:
        self.run("launch", "ros2", "launch", "trike_bringup", "robot.launch.py", "profile:=leg", "rviz:=false",
                 f"port:={self.port}")

    def press(self, what: str) -> None:
        Path(f"{self.port}.control").write_text(what + "\n", encoding="utf-8")
        time.sleep(0.7)

    def call(self, name: str):
        client = self.node.create_client(Trigger, f"/trike/{name}")
        self.until(client.service_is_ready, 90.0, f"/trike/{name}")
        answer = client.call_async(Trigger.Request())
        self.until(answer.done, 40.0, f"an answer of /trike/{name}")
        print(f"/trike/{name}: {answer.result().success}, {answer.result().message}", flush=True)
        return answer.result()

    def obey(self) -> list[str]:
        """Arms, and does what the answers say, word by word, until the drives work."""
        heard = []
        for _ in range(8):
            answer = self.call("arm")
            if answer.success:
                return heard
            heard.append(answer.message)
            if seconds := re.search(r"wait (\d+) s", answer.message):
                time.sleep(int(seconds[1]))
            if "red button" in answer.message:
                self.press("release")
            if "/trike/clear" in answer.message:
                self.call("clear")
            if "START" in answer.message:
                self.press("start")
            if "USB cable" in answer.message:
                self.press("usb in")
        pytest.fail("the answers go round in a circle: " + "\n".join(heard))

    def contactor(self) -> str:
        """What the box's contactor did last: "0" is open."""
        return self.told("board.txt").split("CONTACTOR  ")[-1][:1]

    def end(self) -> None:
        for name, how in (("launch", signal.SIGINT), ("board.txt", signal.SIGTERM)):
            if (program := self.programs.get(name)) and program.poll() is None:
                program.send_signal(how)
                with contextlib.suppress(subprocess.TimeoutExpired):
                    program.wait(20)
                if program.poll() is None:
                    os.killpg(program.pid, signal.SIGKILL)
        self.node.destroy_node()


@pytest.fixture(scope="module")
def person(tmp_path_factory):
    """The launch comes first, when the box is not even plugged in."""
    with domain_id() as domain:                                 # nobody else on this computer hears us
        os.environ["ROS_DOMAIN_ID"] = str(domain)
        rclpy.init()
        somebody = Person(tmp_path_factory.mktemp("leg"))
        somebody.launch()
        yield somebody
        somebody.end()
        rclpy.shutdown()


def test_the_box_is_not_there_yet(person):
    assert not person.call("arm").success
    assert str(person.port) in person.call("why").message
    assert person.programs["launch"].poll() is None
    person.switch_box_on()
    assert any("START" in answer for answer in person.obey())


def stopped(person):
    person.press("stop")
    time.sleep(1.5)
    person.press("release")


def stopped_and_tried(person):
    person.press("stop")
    time.sleep(1.5)
    assert not person.call("arm").success


def started_again(person):
    person.press("reboot")
    time.sleep(1.5)


def started_again_at_rest(person):
    assert person.call("sit").success
    started_again(person)


def cable_out(person):
    person.press("usb out")
    time.sleep(3.0)


def cable_out_for_a_moment(person):
    person.press("usb out")
    person.press("usb in")


@pytest.mark.parametrize("trouble", [stopped, stopped_and_tried, started_again, started_again_at_rest, cable_out,
                                     cable_out_for_a_moment])
def test_the_answers_lead_out_of_every_trouble(person, trouble):
    person.obey()
    trouble(person)
    print(person.call("why").message)
    person.obey()


def launch(*words, **settings):
    """Another person, with settings of his own. Returns what he reads if the launch does not start."""
    environment = {name: value for name, value in (os.environ | settings).items() if value is not None}
    done = subprocess.run(["ros2", "launch", "trike_bringup", "robot.launch.py", "rviz:=false", *words],
                          capture_output=True, text=True, timeout=60, check=False, env=environment)
    assert done.returncode != 0
    return done.stdout + done.stderr


def test_only_one_launch(person, tmp_path):
    """Whoever practices with the virtual leg beside the real one calls /trike/arm for both. The second launch is
    refused, and what he types after that reaches the first one: he has to read so."""
    for settings in ({}, {"TMPDIR": str(tmp_path)}):        # another user or a container has other files
        said = launch("virtual:=true", f"port:={person.port}2", **settings)
        assert "already runs" in said and "GOES TO THE LEG OF THAT ONE" in said


@pytest.mark.parametrize("domain", [None, "", "0"])
def test_nobody_opens_the_leg_to_a_whole_network_by_mistake(domain):
    assert "export ROS_DOMAIN_ID=" in launch("network:=true", "port:=/dev/nothing", ROS_DOMAIN_ID=domain)


@pytest.mark.parametrize("how", [signal.SIGKILL, signal.SIGTERM])
def test_a_killed_launch_does_not_leave_the_leg_at_work(person, how):
    if person.programs["launch"].poll() is not None:
        person.launch()
    person.obey()
    assert person.contactor() == "1"
    person.programs["launch"].send_signal(how)
    person.until(lambda: person.contactor() == "0", 8.0, "the contactor opens")
    person.programs["launch"].wait(20)
    person.until(lambda: not {"operator", "controller_manager"} & set(person.node.get_node_names()), 20.0,
                 "its programs have ended too")
