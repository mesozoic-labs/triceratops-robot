"""The robot's walk, stepped with as little overhead as possible, and what it does to the motors and feet.

The physics, the command, the filter, the delay line and the per-episode draws are the environment's own. Only the
inner loop is written again: it copies contacts, torques and angles into arrays and leaves out the observation and the
reward, which the fixed guide does not read. ``check_lean.py`` compares the outcome with the official panel, number by
number. With a C compiler at hand the loop runs in inner.c, otherwise here, with the same result to the last bit.
"""

from __future__ import annotations

import ctypes
import hashlib
import math
import os
import shutil
import subprocess
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import mujoco
import numpy as np

from environments.shared.command_tracking_panel import plan_command_episode
from environments.shared.curriculum.command_tracking_gate import (
    FollowThresholds,
    classify_cruise_episode,
    classify_follow_episode,
    classify_stand_episode,
    panel_measurement,
    reduce_command_episode,
    thresholds_from_curriculum,
)
from environments.shared.direction_commands import (
    tracking_metrics,
    tracking_window_sample,
    windowed_tracking_metrics,
    wrap_angle,
)
from environments.shared.gait.constants import CONTACT_THRESHOLD_N
from environments.shared.gait.locomotion_metrics import episode_locomotion_metrics
from environments.triceratops_horridus.base_env import TriceratopsHorridusEnv
from environments.triceratops_horridus.robot.env import TriceratopsHorridusRobotEnv
from limits import held_up

LEGS = ("fl", "fr", "rl", "rr")
MAX_CONTACTS = 40


def _compiled() -> Any:
    """inner.c as a function, or None without a compiler."""
    source, package = Path(__file__).with_name("inner.c"), Path(mujoco.__file__).parent
    mark = hashlib.sha256(source.read_bytes() + mujoco.__version__.encode()).hexdigest()[:12]
    library = source.parent / "__pycache__" / f"inner-{mark}.so"
    if not library.exists():
        compiler, found = shutil.which("cc"), sorted(package.glob("libmujoco.so*"))
        if compiler is None or not found:
            return None
        library.parent.mkdir(exist_ok=True)
        part = library.with_suffix(f".{os.getpid()}")
        subprocess.run(
            [
                compiler,
                "-O2",
                "-shared",
                "-fPIC",
                f"-I{package / 'include'}",
                str(source),
                "-o",
                str(part),
                str(found[-1]),
                f"-Wl,-rpath,{package}",
            ],
            check=True,
        )
        part.rename(library)
    run = ctypes.CDLL(str(library)).run
    pointer = ctypes.c_void_p
    run.argtypes = [
        pointer,
        pointer,
        ctypes.c_int,
        pointer,
        ctypes.c_int,
        pointer,
        pointer,
        ctypes.c_int,
        *[pointer] * 7,
    ]
    run.restype = ctypes.c_int
    return run


INNER = _compiled()


class Probe:
    """What one episode did at every physics step, in arrays made once."""

    def __init__(self, env: Any):
        m = env.model
        n = env.max_episode_steps * env.frame_skip
        self.env, self.model, self.data = env, m, env.data
        self.force = np.zeros((n, m.nu), dtype=np.float32)
        self.velocity = np.zeros((n, m.nu), dtype=np.float32)
        self.angle = np.zeros((n, m.nq - 7), dtype=np.float32)
        self.ncon = np.zeros(n, dtype=np.int32)
        self.pairs = np.zeros((n, MAX_CONTACTS, 2), dtype=np.int32)
        self.normal = np.zeros((n, MAX_CONTACTS), dtype=np.float32)
        self.slide = np.zeros((n, MAX_CONTACTS, 2), dtype=np.float32)
        steps = env.max_episode_steps
        self.target = np.zeros((steps, m.nu))
        self.foot = np.zeros((steps, 4, 3))
        self.root = np.zeros((steps, 3))
        self.quat = np.zeros((steps, 4))
        self.shin = np.zeros((steps, 8, 3))
        self.turn = np.zeros((steps, 9))
        self.sites = [m.site(f"{leg}_load_cell").id for leg in LEGS]
        self.torso = m.body("torso").id
        self.shins = [m.body(f"{leg}_{part}").id for part in ("lower_link", "foot") for leg in LEGS]
        # Which leg a geom belongs to, -1 for none. The last entry answers for id -1.
        roots = {m.body(f"{leg}_roll_yoke").id: i for i, leg in enumerate(LEGS)}
        owner = np.full(m.nbody, -1)
        for body in range(1, m.nbody):
            owner[body] = roots.get(body, owner[m.body_parentid[body]])
        self.leg_of = np.append(owner[m.geom_bodyid], -1)
        self.floor = env.floor_geom_id
        self.terminating = np.zeros(m.ngeom + 1, dtype=bool)
        self.terminating[sorted(env._body_ground_geoms)] = True
        self.elliptic = m.opt.cone == mujoco.mjtCone.mjCONE_ELLIPTIC
        if not self.elliptic:
            raise ValueError("this reader understands elliptic friction cones only")
        d = env.data
        self._force, self._velocity, self._q = d.actuator_force, d.actuator_velocity, d.qpos
        self.i = 0

    def start(self) -> None:
        self.i = 0
        self.spawn_root = self.spawn_feet = None

    def sample(self) -> None:
        d, i = self.data, self.i
        if i == 0:
            self.spawn_root = d.xpos[self.torso].copy()
            self.spawn_feet = d.site_xpos[self.sites].copy()
        self.force[i] = self._force
        self.velocity[i] = self._velocity
        self.angle[i] = self._q[7:]
        n = d.ncon
        if n:
            if n > MAX_CONTACTS:
                raise ValueError(f"{n} contacts at once: raise MAX_CONTACTS")
            contact = d.contact
            self.pairs[i, :n] = contact.geom
            rows = contact.efc_address
            active = rows >= 0
            if active.all():
                self.normal[i, :n] = d.efc_force[rows]
                velocity = d.efc_vel
                self.slide[i, :n, 0] = velocity[rows + 1]
                self.slide[i, :n, 1] = velocity[rows + 2]
            else:
                self.normal[i, :n] = np.where(active, d.efc_force[np.maximum(rows, 0)], 0.0)
                self.slide[i, :n] = 0.0
        self.ncon[i] = n
        self.i = i + 1

    def many(self, ctrl: np.ndarray, springs: tuple[np.ndarray, np.ndarray] | None) -> None:
        """The physics steps of one control step at once, in C. springs: addresses, and one row of angles per step."""
        i, n = self.i, len(ctrl)
        if i == 0:
            # The loop in Python looks at the spawn after the first step, so this does too.
            self._run(ctrl[:1], None if springs is None else (springs[0], springs[1][:1]))
            self.spawn_root = self.data.xpos[self.torso].copy()
            self.spawn_feet = self.data.site_xpos[self.sites].copy()
            self._run(ctrl[1:], None if springs is None else (springs[0], springs[1][1:]))
        else:
            self._run(ctrl, springs)
        if self.i != i + n:
            raise RuntimeError("lost count of the physics steps")

    def _run(self, ctrl: np.ndarray, springs: tuple[np.ndarray, np.ndarray] | None) -> None:
        i, ctrl = self.i, np.ascontiguousarray(ctrl, dtype=np.float64)
        at = np.empty(0, dtype=np.int32) if springs is None else np.ascontiguousarray(springs[0], dtype=np.int32)
        turned = np.empty(0) if springs is None else np.ascontiguousarray(springs[1], dtype=np.float64)
        out = (self.force, self.velocity, self.angle, self.ncon, self.pairs, self.normal, self.slide)
        room = INNER(
            self.model._address,
            self.data._address,
            len(ctrl),
            ctrl.ctypes.data,
            len(at),
            at.ctypes.data,
            turned.ctypes.data,
            MAX_CONTACTS,
            *(array[i:].ctypes.data for array in out),
        )
        if room:
            raise ValueError(f"{room} contacts at once: raise MAX_CONTACTS")
        self.i = i + len(ctrl)

    def boundary(self, step: int) -> None:
        d = self.data
        self.foot[step] = d.site_xpos[self.sites]
        self.root[step] = d.xpos[self.torso]
        self.quat[step] = d.xquat[self.torso]
        self.shin[step] = d.xpos[self.shins]
        self.turn[step] = d.xmat[self.torso]

    def guard(self, steps: int) -> np.ndarray:
        """How far the lower legs of the left and the right side are apart, for each control step."""
        turn = self.turn[:steps].reshape(-1, 3, 3)
        place = np.einsum("tpi,tij->tpj", self.shin[:steps] - self.root[:steps, None], turn)[:, :, ::2]
        return np.stack(
            [segments_apart(place[:, s], place[:, s + 4], place[:, s + 2], place[:, s + 6]) for s in (0, 1)]
        )

    def floor_strike(self, first: int) -> int | None:
        """The first non-sole geom that met the floor in the physics steps from *first* on."""
        n = self.ncon[first : self.i]
        most = int(n.max())
        if not most:
            return None
        pairs = self.pairs[first : self.i, :most]
        live = np.arange(most) < n[:, None]
        a, b = pairs[..., 0], pairs[..., 1]
        hit = live & (((a == self.floor) & self.terminating[b]) | ((b == self.floor) & self.terminating[a]))
        if not hit.any():
            return None
        step, contact = np.argwhere(hit)[0]
        pair = pairs[step, contact]
        return int(pair[1] if pair[0] == self.floor else pair[0])


def segments_apart(a: np.ndarray, b: np.ndarray, c: np.ndarray, d: np.ndarray) -> np.ndarray:
    """The firmware's leg guard: how far two lower legs are apart, seen from the side. 0 if they cross."""

    def cross(p, q, r):
        return (q[:, 0] - p[:, 0]) * (r[:, 1] - p[:, 1]) - (q[:, 1] - p[:, 1]) * (r[:, 0] - p[:, 0])

    def to_line(p, q, r):
        along = r - q
        t = np.clip(((p - q) * along).sum(axis=1) / (along * along).sum(axis=1), 0.0, 1.0)
        return np.linalg.norm(p - q - t[:, None] * along, axis=1)

    apart = np.minimum.reduce([to_line(a, c, d), to_line(b, c, d), to_line(c, a, b), to_line(d, a, b)])
    crossed = (cross(a, b, c) * cross(a, b, d) < 0) & (cross(c, d, a) * cross(c, d, b) < 0)
    return np.where(crossed, 0.0, apart)


class _LeanStep(TriceratopsHorridusEnv):
    """BaseDinoEnv._step_body without observation, reward and per-substep sensor sums."""

    probe: Probe | None = None
    #: Wrong joint zeros in radians: the joint goes to its target plus this, and its encoder does not know.
    zero_error: np.ndarray | None = None
    #: Called before every physics step with the time in seconds. Moves the head and tail.
    gesture: Any = None
    #: The robot's own board computes the torques: (stiffness, damping). It gets a new angle every 4 ms, sends a new
    #: torque every 2 ms, and that torque acts on what the joint did 3 ms before. firmware/README.md, "How a joint gets
    #: its torque". None: the drive does it by itself all the time, as the model's servos do.
    board: tuple[float, float] | None = None
    #: The robot's controller allows less torque along the motion above half of a joint's speed limit, and none at the
    #: limit. These are the limits in rad/s. None: full torque at any speed, as in the training model.
    top_speed: np.ndarray | None = None

    def _step_body(self, action: np.ndarray):
        self._heading_before = self._heading()
        action = self._filter_action(action)
        if self._push_schedule_starts is not None:
            from environments.shared.perturbation import external_push_force

            self.data.xfrc_applied[self._push_root_body, 0:3] = external_push_force(
                self._step_count,
                self._push_schedule_starts,
                self._push_schedule_directions,
                duration_steps=self._push_duration_steps,
                force_newtons=self._push_force_n,
            )
        ctrl = self._scale_action(action)
        line = self._actuation_delay_fifo_for_step()
        target = np.array(ctrl, dtype=np.float64)
        model, data, probe = self.model, self.data, self.probe
        data.ctrl[:] = ctrl
        if self.zero_error is not None:
            model.actuator_biasprm[:, 0] = model.actuator_gainprm[:, 0] * self.zero_error
        first, live = probe.i, data.ctrl
        t0 = self._step_count * self.dt
        if self.board is not None:
            return self._finish_step(self._board_steps(line, target, first), first, target)
        if INNER is not None and self.top_speed is None:
            sent = np.empty((self.frame_skip, model.nu))
            for substep in range(self.frame_skip):
                line.append(target)
                sent[substep] = line[0]
            probe.many(sent, None if self.gesture is None else self.gesture.block(t0, self.frame_skip))
            return self._finish_step(None, first, target)
        full = model.actuator_forcerange.copy()
        for substep in range(self.frame_skip):
            line.append(target)
            live[:] = line[0]
            if self.gesture is not None:
                self.gesture(t0 + substep * 0.001)
            if self.top_speed is not None:
                speed = data.actuator_velocity
                left = np.clip(2 * (1 - np.abs(speed) / self.top_speed), 0, 1)
                model.actuator_forcerange[:, 0] = np.where(speed < 0, full[:, 0] * left, full[:, 0])
                model.actuator_forcerange[:, 1] = np.where(speed > 0, full[:, 1] * left, full[:, 1])
            mujoco.mj_step(model, data)
            probe.sample()
        model.actuator_forcerange[:] = full
        return self._finish_step(None, first, target)

    def _board_steps(self, line: Any, target: np.ndarray, first: int) -> None:
        """One control step with the torques worked out on the board instead of in the drives."""
        model, data = self.model, self.data
        q = np.array([model.jnt_qposadr[model.actuator_trnid[i, 0]] for i in range(model.nu)])
        v = np.array([model.jnt_dofadr[model.actuator_trnid[i, 0]] for i in range(model.nu)])
        gain, bias = model.actuator_gainprm.copy(), model.actuator_biasprm.copy()
        kp, kd = self.board
        # The episode's own error of the torque scale stays: gain / 150 (the walk's extra stiffness is switched off).
        kp = kp * gain[:, 0] / 150.0
        model.actuator_gainprm[:, 0], model.actuator_biasprm[:, :3] = 1.0, 0.0
        limited = model.actuator_ctrllimited.copy()
        model.actuator_ctrllimited[:] = 0
        if self._step_count == 0:
            self._seen = [(data.qpos[q].copy(), data.qvel[v].copy())] * 4
            self._angle, self._torque = data.qpos[q].copy(), np.zeros(model.nu)
        try:
            for substep in range(self.frame_skip):
                line.append(target)
                now = first + substep
                if now % 4 == 0:
                    self._angle = self._seen[-3][0]
                if now % 2 == 0:
                    self._torque = kp * (line[0] - self._angle) - kd * self._seen[-3][1]
                data.ctrl[:] = self._torque
                mujoco.mj_step(model, data)
                self._seen = [*self._seen[1:], (data.qpos[q].copy(), data.qvel[v].copy())]
                self.probe.sample()
        finally:
            model.actuator_gainprm[:], model.actuator_biasprm[:] = gain, bias
            model.actuator_ctrllimited[:] = limited
        data.ctrl[:] = line[0]

    def _finish_step(self, _: None, first: int, target: np.ndarray):
        data, probe = self.data, self.probe
        probe.target[self._step_count] = target
        probe.boundary(self._step_count)
        self._substep_floor_hit_geom = probe.floor_strike(first)
        self._step_count += 1
        self._substep_contact_step = self._step_count

        state = self._command_state
        heading = self._heading()
        yaw_rate = float(wrap_angle(heading - self._heading_before) / self.dt)
        metrics = tracking_metrics(state, data.qvel[:2], yaw_rate, current_heading=heading, **self.tracking_tolerances)
        asked = state.as_info()
        if self._tracking_window is not None:
            means = self._tracking_window.push(tracking_window_sample({**asked, **metrics}))
            metrics = windowed_tracking_metrics(metrics, means, **self.tracking_tolerances)
        info = {**asked, **metrics}
        info["heading_error_rad"] = float(wrap_angle(state.desired_heading - heading)) if state.heading_active else 0.0
        terminated, ending = self._is_terminated()
        info.update(ending)
        info["course_progress_m"] = float(np.linalg.norm(data.qpos[:2] - self._initial_pos_2d))
        info["speed_now"] = float(
            data.qvel[0] * math.cos(state.desired_heading) + data.qvel[1] * math.sin(state.desired_heading)
        )
        self._command = self._update_command()
        return None, 0.0, terminated, self._is_truncated(), info


class LeanRobot(TriceratopsHorridusRobotEnv, _LeanStep):
    """The robot's own environment, its guide, delay ramp and stiffness, over the lean inner loop."""


def _rolling_rms(squares: np.ndarray, width: int) -> np.ndarray:
    total = np.vstack([np.zeros(squares.shape[1]), np.cumsum(squares, axis=0, dtype=np.float64)])
    return np.sqrt((total[width:] - total[:-width]) / width)


def _roll_pitch(quat: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    w, x, y, z = quat.T
    roll = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
    return roll, pitch


class Bench:
    """One environment that rolls the fixed guide on given seeds and reduces each episode to one record."""

    def __init__(
        self,
        stage: dict[str, Any],
        hardware: Any,
        *,
        prepare: Any = None,
        robot: Any = None,
        firmware: dict[str, dict[str, float]] | None = None,
        **overrides: Any,
    ):
        self.firmware = firmware
        kwargs = {**stage["env_kwargs"], **overrides}
        self.env = (robot or LeanRobot)(**kwargs)
        if prepare is not None:
            prepare(self.env)
        self.env.reset(seed=0)  # caches, before the probe takes its views
        self.probe = Probe(self.env)
        self.env.probe = self.probe
        self.bias = self.env.initial_action_bias(kwargs)
        self.thresholds = thresholds_from_curriculum(stage["curriculum_kwargs"])
        self.command = kwargs["command_config"]
        self.measurement = panel_measurement(self.command, self.thresholds)
        m = self.env.model
        self.drives = [m.actuator(i).name for i in range(m.nu)]
        self.joints = [m.joint(m.actuator_trnid[i, 0]).name for i in range(m.nu)]
        self.address = np.array([m.jnt_qposadr[m.actuator_trnid[i, 0]] - 7 for i in range(m.nu)])
        self.rating = np.array(
            [hardware.drives[name].continuous_output_nm * hardware.drives[name].joint_factor for name in self.drives]
        )
        self.hinges = [m.joint(j).name for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE]

    def run(self, seed: int, *, zero_error: np.ndarray | None = None, gesture: Any = None) -> dict[str, Any]:
        env, probe = self.env, self.probe
        env.zero_error, env.gesture = zero_error, gesture
        env.reset(seed=int(seed))
        if hasattr(self.bias, "reset"):
            self.bias.reset()
        probe.start()
        horizon = env.max_episode_steps
        heading0, planned = plan_command_episode(env, horizon * env.dt)
        rows = []
        for step in range(horizon):
            _, _, terminated, truncated, info = env.step(self.bias.copy())
            info.update(time_s=(step + 1) * env.dt, reward=0.0, terminated=bool(terminated), truncated=bool(truncated))
            rows.append(info)
            if terminated or truncated:
                break
        if zero_error is not None:
            env.model.actuator_biasprm[:, 0] = 0.0
        if gesture is not None:
            gesture.stop()
        return self._reduce(int(seed), rows, planned, heading0)

    def _against_firmware(
        self, force: np.ndarray, velocity: np.ndarray, degrees: np.ndarray, target: np.ndarray
    ) -> dict[str, Any]:
        """What the board would have allowed: less and less torque along the motion from half the speed limit on, near
        a soft limit only the speed that the joint can still brake, and no joint that does not follow for long."""
        if self.firmware is None:
            return {}
        limit = np.array([self.firmware[name]["torque_limit"] for name in self.drives])
        top = np.array([self.firmware[name]["speed_limit_rpm"] for name in self.drives]) * math.pi / 30
        left = np.clip((top - np.abs(velocity)) / (0.5 * top), 0.0, 1.0)
        asked = np.where(force * velocity > 0, np.abs(force), 0.0)
        brake = {}
        if all("braking" in self.firmware[name] for name in self.drives):
            soft = np.radians([self.firmware[name]["soft_deg"] for name in self.drives])
            angle = np.radians(degrees)
            room = np.where(velocity > 0, soft[:, 1] - angle, angle - soft[:, 0])
            braking = np.array([self.firmware[name]["braking"] for name in self.drives])
            quick = np.abs(velocity) / np.sqrt(2 * braking * np.maximum(room, 1e-6))
            brake = {"brake_use": [round(float(x), 4) for x in quick.max(axis=0)]}
        stuck = {}
        if rule := self.firmware[self.drives[0]].get("blocked"):
            dt = float(self.env.model.opt.timestep)
            longest = held_up(np.radians(target), np.radians(degrees), velocity, force, limit, rule, dt)
            stuck = {"stuck_s": [round(float(x), 4) for x in longest]}
        return {
            **brake,
            **stuck,
            "board_cuts": [round(float(x), 7) for x in (asked > limit * left).mean(axis=0)],
            "board_use": [round(float(x), 4) for x in (asked / np.maximum(limit * left, 1e-3)).max(axis=0)],
        }

    def _reduce(self, seed: int, rows: list[dict], planned: Any, heading0: float) -> dict[str, Any]:
        env, p = self.env, self.probe
        steps, sub = len(rows), env.frame_skip
        n = steps * sub
        most = max(1, int(p.ncon[:n].max()))
        live = np.arange(most) < p.ncon[:n, None]
        a, b = p.pairs[:n, :most, 0], p.pairs[:n, :most, 1]
        on_floor = live & ((a == p.floor) | (b == p.floor))
        leg = np.where(a == p.floor, p.leg_of[b], p.leg_of[a])
        normal = np.where(on_floor, p.normal[:n, :most], 0.0)
        speed = np.hypot(p.slide[:n, :most, 0], p.slide[:n, :most, 1])
        load = np.stack([np.where(leg == k, normal, 0.0).sum(axis=1) for k in range(4)], axis=1)
        drag = np.stack([np.where(leg == k, normal * speed, 0.0).sum(axis=1) for k in range(4)], axis=1)
        touching = load > CONTACT_THRESHOLD_N
        slip = np.where(touching, drag / np.where(touching, load, 1.0), 0.0)
        la, lb = p.leg_of[a], p.leg_of[b]
        crossed = (live & (la >= 0) & (lb >= 0) & (la != lb)).any(axis=1)
        down = touching.reshape(steps, sub, 4).mean(axis=1)
        walking = np.array([row["desired_speed"] != 0.0 for row in rows], dtype=bool)
        trace = SimpleNamespace(
            leg_floor_mean=load.reshape(steps, sub, 4).mean(axis=1),
            leg_down_frac=down,
            labels=LEGS,
            dt=env.dt,
            touch=load.reshape(steps, sub, 4)[:, -1],
            root_quat=p.quat[:steps],
            root_pos=p.root[:steps],
            foot_pos=p.foot[:steps],
            spawn_root_pos=p.spawn_root,
            spawn_foot_pos=p.spawn_feet,
            interleg_substep_frac=crossed.reshape(steps, sub).mean(axis=1),
        )
        gait = episode_locomotion_metrics(trace, walking=walking).as_gait_metrics()
        episode = reduce_command_episode(
            rows,
            episode=0,
            seed=seed,
            dt=env.dt,
            horizon=env.max_episode_steps,
            planned_events=planned,
            initial_heading=heading0,
            measurement=self.measurement,
            gait_metrics=gait,
        )
        if isinstance(self.thresholds, FollowThresholds):
            reasons = classify_follow_episode(episode, self.thresholds, require_stop=True, require_turn=True)
        elif episode.family == "stand":
            reasons = classify_stand_episode(episode, self.thresholds)
        else:
            reasons = classify_cruise_episode(episode, self.thresholds)

        force, velocity = p.force[:n].astype(np.float64), p.velocity[:n].astype(np.float64)
        squares = force**2
        rms = np.sqrt(squares.mean(axis=0))
        second = _rolling_rms(squares, 1000).max(axis=0) if n >= 1000 else np.full(env.model.nu, np.nan)
        roll, pitch = _roll_pitch(p.quat[:steps])
        walks = np.repeat(walking, sub)
        angle = np.degrees(p.angle[:n])
        driven = angle[:, self.address]
        target = np.degrees(p.target[:steps])
        lo, hi = np.degrees(env.model.actuator_ctrlrange.T)
        held = [j for j, name in enumerate(self.hinges) if name not in self.joints]
        after = int(1.0 / env.dt)
        speeds = np.array([row["speed_now"] for row in rows])
        asked = np.array([row["desired_speed"] for row in rows])
        load_share = rms / self.rating
        hottest = int(load_share.argmax())
        limit = env.model.actuator_forcerange[:, 1]
        return {
            "seed": seed,
            "family": episode.family,
            "passed": not reasons,
            "reasons": [r.split(":")[0] for r in reasons],
            "survived": episode.survived,
            "ending": episode.termination_reason,
            "steps": steps,
            "asked": episode.desired_speed,
            "speed_along": episode.mean_speed_along_heading_mps,
            "asked_along": episode.mean_desired_speed_mps,
            "tracking": episode.tracking_fraction,
            "tracking_after": episode.tracking_fraction_after_settle,
            "settled": [episode.settled_events, episode.eligible_events],
            "turns": [episode.settled_turns, episode.eligible_turns],
            "stops": [episode.settled_stops, episode.eligible_stops],
            "mean_speed": float(speeds.mean()),
            "mean_speed_walking": float(speeds[walking].mean()) if walking.any() else None,
            "travel": float(np.linalg.norm(p.root[steps - 1, :2] - p.spawn_root[:2])),
            "path_speed": float(
                np.linalg.norm(np.diff(p.root[:steps, :2], axis=0), axis=1).sum() / max(steps - 1, 1) / env.dt
            ),
            "speed_error": float(np.abs(speeds - asked)[after:][walking[after:]].mean())
            if walking[after:].any()
            else None,
            "slip": float(slip[walks].mean()) if walks.any() else None,
            "slip_all": float(slip.mean()),
            "site_slip": gait["stance_slip_speed_mps"],
            "alternation": gait["pair_alternation_index"],
            "lead_swaps": gait["lead_swaps_per_stride"],
            "flight": gait["flight_fraction"],
            "min_duty": gait["min_limb_duty"],
            "legs_touch": gait["foot_contact_fraction"],
            "roll_range": float(np.ptp(roll)),
            "roll_range_after": float(np.ptp(roll[after:])) if steps > after else None,
            "roll_sd": float(roll[walking].std()) if walking.any() else None,
            "pitch_range": float(np.ptp(pitch)),
            "height": [float(p.root[:steps, 2].min()), float(p.root[:steps, 2].max())],
            "sideways": _sideways(p, steps, planned, heading0),
            "yaw_error_end": rows[-1].get("heading_error_rad"),
            "load": [round(float(x), 5) for x in load_share],
            "load_1s": [round(float(x), 5) for x in second / self.rating],
            "hottest": self.drives[hottest],
            "hottest_load": float(load_share[hottest]),
            "hottest_1s": float(np.nanmax(second / self.rating)),
            "peak_nm": [round(float(x), 3) for x in np.abs(force).max(axis=0)],
            "at_limit": [round(float(x), 6) for x in (np.abs(force) >= 0.98 * limit).mean(axis=0)],
            "peak_rpm": [round(float(x), 2) for x in np.abs(velocity).max(axis=0) * 30 / math.pi],
            "angle_min": [round(float(x), 3) for x in driven.min(axis=0)],
            "angle_max": [round(float(x), 3) for x in driven.max(axis=0)],
            "target_min": [round(float(x), 3) for x in target.min(axis=0)],
            "target_max": [round(float(x), 3) for x in target.max(axis=0)],
            "beyond_reach": float(((target <= lo + 1e-6) | (target >= hi - 1e-6)).any(axis=1)[walking].mean())
            if walking.any()
            else 0.0,
            "guard_mm": round(float(p.guard(steps).min()) * 1000, 2),
            **self._against_firmware(force, velocity, driven, target),
            "held_min": {self.hinges[j]: round(float(angle[:, j].min()), 3) for j in held},
            "held_max": {self.hinges[j]: round(float(angle[:, j].max()), 3) for j in held},
        }


def _sideways(p: Probe, steps: int, planned: Any, heading0: float) -> float:
    """How far left (+) or right of the first asked heading the walk ended."""
    first = planned[0].get("desired_heading")
    heading = heading0 if first is None else float(first)
    move = p.root[steps - 1, :2] - p.spawn_root[:2]
    return float(-math.sin(heading) * move[0] + math.cos(heading) * move[1])


class FloorRobot(LeanRobot):
    """The same robot on a heightfield whose first 0.8 m are flat."""

    floor: Any = None  # this episode's TerrainRealization

    def _ground_height_at(self, xy: np.ndarray) -> float:
        return 0.0 if self.floor is None else self.floor.height_at(float(xy[0]), float(xy[1]), outside=0.0)

    def _lowest_sole(self, data: Any) -> float:
        low = np.inf
        for leg in LEGS:
            geom = self.model.geom(f"{leg}_sole").id
            radius, half = self.model.geom_size[geom, :2]
            axis_z = abs(data.geom_xmat[geom].reshape(3, 3)[2, 2])
            low = min(low, float(data.geom_xpos[geom, 2]) - half * axis_z - radius)
        return low

    def _settle_root_on_ground(self, clearance: float | None = None) -> float:
        home = mujoco.MjData(self.model)
        mujoco.mj_resetDataKeyframe(self.model, home, self._reset_keyframe_id)
        mujoco.mj_kinematics(self.model, home)
        mujoco.mj_forward(self.model, self.data)
        shift = self._lowest_sole(home) - self._lowest_sole(self.data)
        self.data.qpos[2] += shift
        mujoco.mj_forward(self.model, self.data)
        return float(shift)


class FloorBench(Bench):
    def __init__(self, stage: dict[str, Any], hardware: Any, path: Any, config: Any, **more: Any):
        self.config = config
        robot = type("RobotOnFloor", (FloorRobot,), {"MODEL_PATH": path})
        super().__init__(stage, hardware, robot=robot, **more)

    def run(self, seed: int, **extra: Any) -> dict[str, Any]:
        from environments.shared.terrain import apply_terrain, generate_terrain

        self.env.floor = generate_terrain(self.config, run_seed=int(seed))
        apply_terrain(self.env.model, self.env.floor)
        record = super().run(seed, **extra)
        record["floor_relief_mm"] = round(float(np.ptp(self.env.floor.heights)) * 1000, 2)
        return record
