"""Our own connection to a running PLEM, beside its Python class plem.drive.Bus, for what that does not offer."""

from __future__ import annotations

import threading
import time
from pathlib import Path

import rclpy
from controller_manager_msgs.srv import ListControllers
from plem.drive import Bus, DriveError
from plem_msgs.msg import RtEvent
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile

REASON = "LIMIT_STOP_REASON_"
NAMES = {v: k for k, v in vars(RtEvent).items() if k.isupper() and isinstance(v, int) and 64 <= v < 128}
LIMITS = {v: k.removeprefix(REASON) for k, v in vars(RtEvent).items() if k.startswith(REASON)}


def connect(name: str, seconds: float) -> Bus:
    """Waits for PLEM, which a person starts in another terminal."""
    end = time.monotonic() + seconds
    while True:
        try:
            return Bus(name, timeout=30)
        except DriveError:
            if time.monotonic() > end:
                raise


def control_node(bus: str) -> int:
    """The process that holds this bus. It has to run on this computer."""
    for entry in Path("/proc").iterdir():
        if entry.name.isdigit():
            try:
                words = (entry / "cmdline").read_text(errors="replace").split("\0")
            except OSError:         # it has just ended
                continue
            if words[0].endswith("/ros2_control_node") and f"__ns:=/{bus}" in words:
                return int(entry.name)
    raise ProcessLookupError(f"PLEM's process for {bus} does not run on this computer.")


class PlemNode:
    """Close it before the bus.

    It joins the bus's own ROS 2 context. A second one in the same program can lock both for good: that happened here
    once, inside the library that carries the messages (Fast DDS), after some dozen starts."""

    def __init__(self, bus: Bus) -> None:
        context = bus._context
        self.node = rclpy.create_node("plem_trial", namespace=bus._ns, context=context)
        self.events: list[RtEvent] = []
        self.node.create_subscription(RtEvent, "plem_drive/rt_events", self.events.append,
                                      QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._controllers = self.node.create_client(ListControllers, "controller_manager/list_controllers")
        self._executor, self._running = SingleThreadedExecutor(context=context), True
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _spin(self) -> None:
        while self._running:
            self._executor.spin_once(timeout_sec=0.1)

    def close(self) -> None:
        self._running = False
        self._thread.join()
        self._executor.shutdown()
        self.node.destroy_node()

    def __enter__(self) -> PlemNode:
        return self

    def __exit__(self, *_) -> None:
        self.close()

    def wait_for_stream(self, seconds: float = 30) -> None:
        """PLEM listens to speeds and torques only some seconds after the bus has started. What comes before is lost."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self._controllers.wait_for_service(timeout_sec=1):
                answer = self._controllers.call(ListControllers.Request(), timeout_sec=2)
                if answer and any(c.name == "stream_controller" and c.state == "active" for c in answer.controller):
                    return
            time.sleep(0.2)
        raise TimeoutError("PLEM does not listen to speeds or torques. Was it started in csv or cst mode?")

    def reasons(self, since_ns: int = 0) -> list[str]:
        """What PLEM reported since then, each thing once."""
        names = [NAMES[e.event_type] + (f" {LIMITS[e.error_code]}" if e.event_type == RtEvent.LIMIT_STOP else "")
                 for e in self.events if e.monotonic_ns >= since_ns and e.event_type != RtEvent.DEADLINE_MISS]
        return list(dict.fromkeys(names))
