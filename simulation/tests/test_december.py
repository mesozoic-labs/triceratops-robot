# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""Proof of the generator: from the numbers of the December model it writes the December model.

The other side is the training model's source itself, built by hardware/triceratops_build/validation60 and held to the
fingerprint that the main repository checks (simulation/december.py). Both are compiled by MuJoCo and compared.
"""

from __future__ import annotations

import math
import re

import mujoco as mj
import numpy as np
import pytest
import yaml

from robot.generators import mujoco_model
from simulation import december


@pytest.fixture(scope="module")
def pair() -> tuple[mj.MjModel, mj.MjModel]:
    """The training model with the main repository's names, and ours from the data file."""
    names = "|".join(sorted((re.escape(n) for n in (*december.LEGS, *december.PARTS)), key=len, reverse=True))
    text = re.sub(rf'(?<=")({names})(?=[^"]*")', lambda m: december.LEGS.get(m[1]) or m[1], december.source())
    text = re.sub(r'(?<=")([^"\s]+)(?=")', lambda m: december.PARTS.get(m[1], m[1]), text)
    data = yaml.safe_load(december.DATA.read_text(encoding="utf-8"))
    ours = mujoco_model.model(data["robot"], data["expression"], data, data["meshes"])
    return mj.MjModel.from_xml_string(text), mj.MjModel.from_xml_string(ours)


def close(a, b, far: float = 1e-9) -> bool:
    """Equal to nine digits. far: the same in absolute terms, for numbers that are zero on one side."""
    return bool(np.allclose(a, b, rtol=1e-9, atol=far))


def turned(quat: np.ndarray) -> np.ndarray:
    r = np.zeros(9)
    mj.mju_quat2Mat(r, quat)
    return r.reshape(3, 3)


def test_the_data_file_is_what_the_december_program_says():
    """Letter by letter, but for the last digits of the numbers: those depend on the processor that adds them up."""
    from simulation.bodies import finish, text
    number = re.compile(r"(-?\d+\.\d+(?:e[-+]\d+)?)")
    ours = number.split(december.DATA.read_text(encoding="utf-8"))
    fresh = number.split(text(finish(december.data(), None), december.HEADER))
    assert ours[::2] == fresh[::2] and len(ours) > 1000
    near = lambda a, b: math.isclose(float(a), float(b), rel_tol=1e-9, abs_tol=1e-12)     # noqa: E731
    far = [(a, b) for a, b in zip(ours[1::2], fresh[1::2]) if not near(a, b)]
    assert not far, far[:5]


def test_options_and_order(pair):
    a, b = pair
    for option in ("timestep", "integrator", "solver", "iterations", "cone", "impratio", "gravity", "tolerance"):
        assert np.array_equal(getattr(a.opt, option), getattr(b.opt, option)), option
    for count in ("nbody", "njnt", "nv", "nu", "nsensor", "nsensordata", "nkey", "ntendon", "neq", "nmocap"):
        assert getattr(a, count) == getattr(b, count), count
    for kind, count in ((mj.mjtObj.mjOBJ_BODY, a.nbody), (mj.mjtObj.mjOBJ_JOINT, a.njnt),
                        (mj.mjtObj.mjOBJ_ACTUATOR, a.nu), (mj.mjtObj.mjOBJ_SENSOR, a.nsensor)):
        names = [[mj.mj_id2name(m, kind, i) for i in range(count)] for m in pair]
        assert names[0] == names[1]
    assert np.array_equal(a.key_qpos, b.key_qpos)


def test_bodies(pair):
    a, b = pair
    assert np.array_equal(a.body_parentid, b.body_parentid)
    for field in ("body_mass", "body_pos", "body_quat", "body_ipos"):
        assert close(getattr(a, field), getattr(b, field)), field
    for i in range(1, a.nbody):
        one, two = (turned(m.body_iquat[i]) @ np.diag(m.body_inertia[i]) @ turned(m.body_iquat[i]).T for m in pair)
        assert close(one, two, 1e-9 * np.trace(one)), a.body(i).name


def test_joints_and_drives(pair):
    a, b = pair
    for field in ("jnt_type", "jnt_limited"):
        assert np.array_equal(getattr(a, field), getattr(b, field)), field
    for field in ("jnt_pos", "jnt_axis", "jnt_range", "jnt_stiffness", "qpos_spring", "dof_damping", "dof_armature",
                  "dof_frictionloss", "jnt_solref", "jnt_solimp", "jnt_margin", "qpos0"):
        assert close(getattr(a, field), getattr(b, field)), field
    for field in ("actuator_trnid", "actuator_ctrllimited", "actuator_forcelimited"):
        assert np.array_equal(getattr(a, field), getattr(b, field)), field
    for field in ("actuator_gainprm", "actuator_biasprm", "actuator_forcerange", "actuator_gear", "actuator_dynprm"):
        assert close(getattr(a, field), getattr(b, field)), field
    # The old program rounded these, some to five digits.
    assert np.allclose(a.actuator_ctrlrange, b.actuator_ctrlrange, atol=5e-6)


def geoms(m: mj.MjModel) -> dict[str, int]:
    return {m.geom(i).name: i for i in range(m.ngeom)}


def test_shapes(pair):
    a, b = pair
    mine, theirs = geoms(b), geoms(a)
    # Two kinds of geoms only carried mass there: the inertias of jaw and lids, and the allowance.
    gone = {n for n in theirs if n.endswith("_inertia")} | {"build_allowance"}
    assert set(theirs) - set(mine) == gone and not set(mine) - set(theirs)
    for name in mine:
        i, j = theirs[name], mine[name]
        for field in ("geom_type", "geom_contype", "geom_conaffinity", "geom_condim", "geom_priority", "geom_bodyid"):
            assert getattr(a, field)[i] == getattr(b, field)[j], (name, field)
        for field in ("geom_friction", "geom_solref", "geom_solimp", "geom_margin", "geom_solmix", "geom_rgba"):
            assert close(getattr(a, field)[i], getattr(b, field)[j]), (name, field)
        for field in ("geom_pos", "geom_size"):                             # MuJoCo keeps outlines in 32 bits
            assert close(getattr(a, field)[i], getattr(b, field)[j], 1e-7), (name, field)
        assert close(turned(a.geom_quat[i]), turned(b.geom_quat[j]), 1e-6), name


def test_sensors(pair):
    a, b = pair
    for field in ("sensor_type", "sensor_objtype", "sensor_adr", "sensor_dim", "sensor_datatype"):
        assert np.array_equal(getattr(a, field), getattr(b, field)), field
    kinds = {mj.mjtObj.mjOBJ_SITE: "site", mj.mjtObj.mjOBJ_JOINT: "joint", mj.mjtObj.mjOBJ_ACTUATOR: "actuator"}
    for i in range(a.nsensor):
        look = kinds[mj.mjtObj(a.sensor_objtype[i])]
        one, two = (getattr(m, look)(m.sensor_objid[i]) for m in pair)
        assert one.name == two.name
        if look == "site":
            assert one.type == two.type and close(one.pos, two.pos) and close(one.quat, two.quat, 1e-8)
            if one.type == mj.mjtGeom.mjGEOM_BOX:                           # a load cell feels inside its box
                assert close(one.size, two.size)
    for name in ("oak_d_lite_rgb", "overview", "side"):
        one, two = (m.camera(name) for m in pair)
        assert close(one.pos, two.pos) and close(one.quat, two.quat, 1e-8) and close(one.fovy, two.fovy)


def test_mass_matrix_and_gravity_at_random_poses(pair):
    rng = np.random.default_rng(12)
    data = [mj.MjData(m) for m in pair]
    a = pair[0]
    full = [np.zeros((a.nv, a.nv)) for _ in pair]
    for _ in range(200):
        q = a.qpos0.copy()
        q[7:] = rng.uniform(*a.jnt_range[1:].T)
        q[3:7] = rng.normal(size=4)
        q[3:7] /= np.linalg.norm(q[3:7])
        v = rng.normal(size=a.nv)
        for m, d, f in zip(pair, data, full):
            d.qpos[:], d.qvel[:] = q, v
            mj.mj_forward(m, d)
            mj.mj_fullM(m, d, f)
        assert np.allclose(*full, rtol=1e-8, atol=1e-10)
        assert np.allclose(data[0].qfrc_bias, data[1].qfrc_bias, rtol=1e-8, atol=1e-7)


def test_both_fall_and_stand_the_same_way(pair):
    """Half a second from a small height with moving targets: every contact, stop and servo has its say."""
    data = [mj.MjData(m) for m in pair]
    rng = np.random.default_rng(3)
    for d in data:
        d.qpos[2] += 0.02
    for step in range(500):
        if step % 100 == 0:
            low, high = pair[0].actuator_ctrlrange.T
            ctrl = rng.uniform(low, high) * 0.7
        for m, d in zip(pair, data):
            d.ctrl[:] = ctrl
            mj.mj_step(m, d)
    assert data[0].ncon > 0 and np.allclose(data[0].qpos, data[1].qpos, atol=1e-5)
