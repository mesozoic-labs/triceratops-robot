# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: CERN-OHL-P-2.0

"""Linear finite elements for one solid: a mesh of tetrahedra with ten nodes, loads that are spread by area, and one
solution for all loads together. `stress.py` uses it for the parts of the leg.

Needs `gmsh` (Ubuntu package) and, for more than a few thousand nodes, `pypardiso` (from pip, for PCs with an Intel or
AMD processor). The rest is numpy and scipy. Units: mm, N, MPa. Directions: 0 is x, 1 is y, 2 is z.
"""

from __future__ import annotations

import subprocess
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from pathlib import Path

import cadquery as cq
import numpy as np
import scipy.sparse as sp

Spot = Callable[[np.ndarray], np.ndarray]   # from positions (n x 3) to true or false

# Corners 0 to 3, then the middles of these edges. The four sides: three corners and the middles between them.
EDGES = ((0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3))
SIDES = ((0, 1, 2, 4, 5, 6), (0, 1, 3, 4, 8, 7), (1, 2, 3, 5, 9, 8), (0, 2, 3, 6, 9, 7))
_A, _B = 0.5854101966249685, 0.1381966011250105
GAUSS = np.array([[_A, _B, _B, _B], [_B, _A, _B, _B], [_B, _B, _A, _B], [_B, _B, _B, _A]])
CHUNK, BLOCK = 20000, 8                     # elements, and loads, that are worked out at once: more needs more memory


@dataclass(frozen=True)
class Mesh:
    p: np.ndarray                           # positions of the nodes, n x 3
    t: np.ndarray                           # the ten nodes of every element

    @property
    def middles(self) -> np.ndarray:
        return self.p[self.t[:, :4]].mean(1)


# --- mesh -------------------------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Fine:
    """A ball in which the elements are small. Outside of it they grow until they reach the common size."""

    at: tuple[float, float, float]
    size: float = 0.7
    radius: float = 5.0


def mesh(shape: cq.Shape, size: float, folder: Path, fine: Iterable[Fine] = (), smallest: float = 1.4,
         layers: Iterable[cq.Shape] = (), around: int = 4) -> Mesh:
    """size: longest edge anywhere, in mm. smallest: how short an edge may get at holes and small radii as long as there
    are no fine places. around: how many edges go round a full circle. layers: parts of the shape whose borders the
    elements respect."""
    out, geo, lines, fields = folder / "body.inp", folder / "body.geo", ['SetFactory("OpenCASCADE");'], []
    for n, body in enumerate((shape, *layers)):
        cq.exporters.export(cq.Workplane(obj=body), str(folder / f"body{n}.step"))
        lines.append(f'v{n}() = ShapeFromFile("{folder / f"body{n}.step"}");')
    if n:
        others = ", ".join(f"v{k}()" for k in range(1, n + 1))
        lines.append(f"BooleanFragments{{ Volume{{v0()}}; Delete; }}{{ Volume{{{others}}}; Delete; }}")
    for k, f in enumerate(fine, 1):
        x, y, z = f.at
        lines.append(f"Field[{k}] = Ball; Field[{k}].Radius = {f.radius}; Field[{k}].Thickness = {2 * f.radius}; "
                     f"Field[{k}].VIn = {f.size}; Field[{k}].VOut = {size}; "
                     f"Field[{k}].XCenter = {x}; Field[{k}].YCenter = {y}; Field[{k}].ZCenter = {z};")
        fields.append(str(k))
    if fields:
        k = len(fields) + 1
        lines.append(f"Field[{k}] = Min; Field[{k}].FieldsList = {{{', '.join(fields)}}}; Background Field = {k};")
        smallest = min(smallest, *(f.size for f in fine))
    geo.write_text("\n".join(lines) + "\n")
    # The mesher sometimes trips over a small hole or leaves flat elements: then the next setting may do. Straight edges
    # (SecondOrderLinear), because curved ones turn inside out on small holes. Algorithm 10 is HXT, 1 is Delaunay.
    for volume, more, low in ((10, 0, 1.0), (1, 0, 1.0), (10, 1, 1.0), (1, 2, 0.8), (10, 3, 0.8), (1, 5, 0.7)):
        options = {"Mesh.SecondOrderLinear": 1, "Mesh.Algorithm3D": volume, "Mesh.MeshSizeFromCurvature": around + more}
        numbers = [w for key, v in options.items() for w in ("-setnumber", key, v)]
        command = ["gmsh", "-3", "-order", 2, *numbers, "-clmax", size, "-clmin", low * smallest, "-optimize",
                   "-format", "inp", "-o", out, geo]
        done = subprocess.run([str(word) for word in command], capture_output=True, timeout=1800)
        if done.returncode:
            continue
        found = _read(out)
        p, t = found.p, found.t
        if len(t) and np.linalg.det(p[t[:, 1:4]] - p[t[:, :1]]).min() > 1e-5:
            return found
    raise RuntimeError("gmsh found no good mesh")


def _read(path: Path) -> Mesh:
    """Nodes and tetrahedra from the file that gmsh writes for Abaqus and CalculiX."""
    nodes, tets = [], []
    for block in path.read_text().split("*")[1:]:
        head, _, body = block.partition("\n")
        words = head.replace(" ", "").upper()
        if words.startswith("NODE"):
            nodes.append(np.array(body.replace("\n", ",").rstrip(", ").split(","), float).reshape(-1, 4))
        elif "TYPE=C3D10" in words:
            tets.append(np.array(body.replace("\n", ",").rstrip(", ").split(","), int).reshape(-1, 11)[:, 1:])
    if not tets:
        return Mesh(np.zeros((0, 3)), np.zeros((0, 10), int))
    nodes, tets = np.concatenate(nodes), np.concatenate(tets)
    place = np.zeros(int(nodes[:, 0].max()) + 1, int)
    place[nodes[:, 0].astype(int)] = np.arange(len(nodes))
    used, t = np.unique(place[tets], return_inverse=True)
    return Mesh(nodes[used, 1:], t.reshape(-1, 10))


# --- loads ------------------------------------------------------------------------------------------------------------

def skin(m: Mesh) -> np.ndarray:
    """The outer triangles, six nodes each."""
    f = np.concatenate([m.t[:, list(side)] for side in SIDES])
    _, first, count = np.unique(np.sort(f[:, :3], axis=1), axis=0, return_index=True, return_counts=True)
    return f[first[count == 1]]


@dataclass(frozen=True)
class Patch:
    """A loaded part of the skin. `share`: how much of an even pressure each node gets. The shares add up to 1."""

    nodes: np.ndarray
    share: np.ndarray
    at: np.ndarray                          # positions of the nodes
    area: float                             # mm²

    @property
    def middle(self) -> np.ndarray:
        return self.share @ self.at


def patch(m: Mesh, outer: np.ndarray, spot: Spot) -> Patch:
    """The triangles whose three corners lie on the spot. The middle of a long edge may lie beside a round seat."""
    inside = spot(m.p)
    f = outer[inside[outer[:, :3]].all(1)]
    if not len(f):
        raise ValueError("a load or a support finds no triangle of the mesh")
    area = np.linalg.norm(np.cross(m.p[f[:, 1]] - m.p[f[:, 0]], m.p[f[:, 2]] - m.p[f[:, 0]]), axis=1) / 2
    # an even pressure on a flat triangle with six nodes loads the middles of its edges and not its corners
    share = np.bincount(f[:, 3:].ravel(), np.repeat(area / 3, 3), len(m.p))
    nodes = np.flatnonzero(share)
    return Patch(nodes, share[nodes] / share.sum(), m.p[nodes], float(area.sum()))


def spread(where: Patch, force: np.ndarray, moment: np.ndarray) -> np.ndarray:
    """Forces on the nodes of a patch (n x 3) that together make this force and this moment about the patch's middle. By
    area: where the mesh is finer, more nodes share the same force."""
    r, w = where.at - where.middle, where.share[:, None]
    inertia = (w * r ** 2).sum() * np.eye(3) - (w * r).T @ r
    turn = np.linalg.lstsq(inertia, moment, rcond=1e-9)[0]
    return w * (force + np.cross(turn, r))


# --- the equations ----------------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Metal:
    young: float
    poisson: float

    @property
    def matrix(self) -> np.ndarray:
        """Stress from strain, both as xx yy zz xy yz zx."""
        lam = self.young * self.poisson / ((1 + self.poisson) * (1 - 2 * self.poisson))
        mu = self.young / (2 * (1 + self.poisson))
        d = np.diag([2 * mu] * 3 + [mu] * 3)
        d[:3, :3] += lam
        return d


def within(shape: cq.Shape, points: np.ndarray) -> np.ndarray:
    """Which of the points lie inside a shape."""
    b, out = shape.BoundingBox(), np.zeros(len(points), bool)
    low, high = np.array([b.xmin, b.ymin, b.zmin]) - 1e-6, np.array([b.xmax, b.ymax, b.zmax]) + 1e-6
    for k in np.flatnonzero(((points > low) & (points < high)).all(1)):
        out[k] = any(solid.isInside(cq.Vector(*points[k]), 1e-6) for solid in shape.Solids())
    return out


def slippery(young: float, across: int) -> np.ndarray:
    """Like `Metal.matrix`, for a thin layer that passes pressure across itself and gives way sideways."""
    d = np.diag([1e-3, 1e-3, 1e-3, 3e-4, 3e-4, 3e-4]) * young
    d[across, across] = young
    return d


def _slopes(m: Mesh, t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Slopes of the four linear shape functions (elements x 4 x 3) and the volumes. All edges are straight."""
    edges = m.p[t[:, 1:4]] - m.p[t[:, :1]]
    inverse = np.linalg.inv(edges)
    return (np.concatenate([-inverse.sum(2, keepdims=True), inverse], axis=2).transpose(0, 2, 1),
            np.linalg.det(edges) / 6)


def _strain(slope: np.ndarray, at: np.ndarray) -> np.ndarray:
    """The matrix that makes strains out of the 30 movements of an element, at one point of it."""
    ten = [(4 * at[k] - 1) * slope[:, k] for k in range(4)]
    ten += [4 * (at[a] * slope[:, b] + at[b] * slope[:, a]) for a, b in EDGES]
    d, b = np.stack(ten, 1), np.zeros((len(slope), 6, 30))
    x, y, z = d[:, :, 0], d[:, :, 1], d[:, :, 2]
    b[:, 0, 0::3], b[:, 1, 1::3], b[:, 2, 2::3] = x, y, z
    b[:, 3, 0::3], b[:, 3, 1::3] = y, x
    b[:, 4, 1::3], b[:, 4, 2::3] = z, y
    b[:, 5, 0::3], b[:, 5, 2::3] = z, x
    return b


@dataclass(frozen=True)
class Hold:
    """A support. on_average: only the mean of the patch stays where it is, so that it may tilt, as a ball bearing or a
    bushing allows. Such a support may also hold in a slanted direction, given as (x, y, z)."""

    spot: Spot
    directions: tuple[int | tuple[float, float, float], ...]
    on_average: bool = False


HARD = 1e8                                  # N/mm, stiffness of a support that holds on average
DIGITS = 1e-9                               # how much of a load may be left over


def solve(m: Mesh, elastic: np.ndarray, holds: Iterable[Hold], loads: list[tuple[np.ndarray, np.ndarray]],
          at: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """elastic: a matrix from strain to stress for every element. loads: for every case some nodes and the forces on
    them.

    Returns the movement of all nodes (case x node x 3) and the stress at the nodes `at` (case x node x 6), the mean of
    the elements round a node."""
    n = 3 * len(m.p)
    dof = (3 * m.t[:, :, None] + np.arange(3)).reshape(-1, 30)
    row, col = np.triu_indices(30)
    stiff = sp.csr_matrix((n, n))
    for a in range(0, len(m.t), CHUNK):
        d, e = dof[a:a + CHUNK], elastic[a:a + CHUNK]
        slope, volume = _slopes(m, m.t[a:a + CHUNK])
        k = np.zeros((len(d), 30, 30))
        for point in GAUSS:
            b = _strain(slope, point)
            k += np.einsum("eki,ekl,elj,e->eij", b, e, b, volume / 4, optimize=True)
        i, j = d[:, row].ravel(), d[:, col].ravel()
        stiff = stiff + sp.csr_matrix((k[:, row, col].ravel(), (np.minimum(i, j), np.maximum(i, j))), shape=(n, n))
    fixed, outer = np.zeros(n, bool), skin(m)
    for h in holds:
        on = patch(m, outer, h.spot)
        for q in h.directions:
            if h.on_average:
                pull = np.outer(on.share, np.eye(3)[q] if isinstance(q, int) else q).ravel()
                where = (3 * on.nodes[:, None] + np.arange(3)).ravel()[pull != 0.0]
                pull = pull[pull != 0.0]
                i, j = np.triu_indices(len(pull))
                stiff = stiff + sp.csr_matrix((HARD * pull[i] * pull[j], (where[i], where[j])), shape=(n, n))
            else:
                corners = np.unique(outer[h.spot(m.p)[outer[:, :3]].all(1)])
                fixed[3 * corners + q] = True
    free = np.flatnonzero(~fixed)
    stiff = stiff[free][:, free].tocsr()
    answer, done = _equations(stiff)
    # stress at the integration points, on a straight line out to the corners, the middle of an edge halfway between
    out, count = np.linalg.inv(GAUSS), np.bincount(m.t.ravel(), minlength=len(m.p))
    moved, stress = np.zeros((len(loads), n), np.float32), np.zeros((len(loads), len(at), 6), np.float32)
    for first in range(0, len(loads), BLOCK):
        some = loads[first:first + BLOCK]
        moves, push = np.zeros((n, len(some))), np.zeros((n, len(some)))
        sums = np.zeros((len(some), len(m.p), 6), np.float32)
        for c, (nodes, forces) in enumerate(some):
            push[(3 * nodes[:, None] + np.arange(3)).ravel(), c] = forces.ravel()
        moves[free] = answer(push[free])
        moved[first:first + BLOCK] = moves.T
        for a in range(0, len(m.t), CHUNK):
            t, e = m.t[a:a + CHUNK], elastic[a:a + CHUNK]
            slope, _ = _slopes(m, t)
            u = moves[dof[a:a + CHUNK]]
            points = np.stack([np.einsum("ekl,elj,ejc->ekc", e, _strain(slope, g), u, optimize=True) for g in GAUSS], 1)
            corner = np.einsum("ag,egkc->eakc", out, points)
            every = np.concatenate([corner, np.stack([(corner[:, i] + corner[:, j]) / 2 for i, j in EDGES], 1)], axis=1)
            for c in range(len(some)):
                for k in range(6):
                    sums[c, :, k] += np.bincount(t.ravel(), every[:, :, k, c].ravel(), len(m.p))
        stress[first:first + BLOCK] = sums[:, at] / count[at, None]
    done()
    return moved.reshape(len(loads), -1, 3), stress


def across(m: Mesh, elastic: np.ndarray, moves: np.ndarray, face: np.ndarray, side: np.ndarray) -> np.ndarray:
    """What a flat joint inside a body carries: the forces (case x node x 3) that act at the nodes `face` on the parts
    to one side of it. side: all elements there that touch the face."""
    t, out = m.t[side], np.zeros((len(moves), len(m.p), 3))
    slope, volume = _slopes(m, t)
    u, force = moves[:, t].reshape(len(moves), len(t), 30).astype(float), 0.0
    for point in GAUSS:
        b = _strain(slope, point)
        force = force + np.einsum("ekj,ekl,elm,cem,e->cej", b, elastic[side], b, u, volume / 4, optimize=True)
    for case, each in zip(out, force.reshape(len(moves), -1, 3)):
        np.add.at(case, t.ravel(), each)
    return out[:, face]


def _equations(upper: sp.csr_matrix) -> tuple[Callable[[np.ndarray], np.ndarray], Callable[[], None]]:
    """What answers right sides, one in each column, and what gives the memory back. upper: the upper half of a
    symmetric matrix.

    The solver keeps its factors in single precision, which halves the memory. Some steps of conjugate gradients bring
    back the digits that this costs."""
    n = upper.shape[0]
    try:
        from pypardiso import PyPardisoSolver
    except ImportError:
        if n > 30000:
            raise RuntimeError("this many equations need the solver pypardiso: pip install pypardiso") from None
        from scipy.sparse.linalg import splu
        return splu((upper + sp.triu(upper, 1).T).tocsc()).solve, lambda: None
    solver, diagonal = PyPardisoSolver(mtype=2), upper.diagonal()
    for key, value in ((1, 1), (2, 2), (28, 1)):            # own settings, METIS sorts the equations, single precision
        solver.set_iparm(key, value)
    upper.sort_indices()
    scale = (1 / np.sqrt(diagonal))[:, None]                # ones on the diagonal, so that hard supports cost no digits
    single = (upper.data * np.repeat(scale[:, 0], np.diff(upper.indptr)) * scale[upper.indices, 0]).astype(np.float32)
    single = sp.csr_matrix((single, upper.indices, upper.indptr), upper.shape)

    def pardiso(phase: int, right: np.ndarray) -> np.ndarray:
        solver.set_phase(phase)
        return solver._call_pardiso(single, np.asfortranarray(right, np.float32))

    def nearly(right: np.ndarray) -> np.ndarray:
        size = np.maximum(abs(right).max(0), 1e-30)
        return pardiso(33, right * scale / size) * scale * size

    def answer(right: np.ndarray) -> np.ndarray:
        goal, x = DIGITS * np.linalg.norm(right, axis=0), np.zeros(right.shape)
        left, way, before = right.copy(), 0.0, 1.0
        for _ in range(100):
            open_ = np.linalg.norm(left, axis=0) > goal
            if not open_.any():
                return x
            better = nearly(left)
            now = np.where(open_, (left * better).sum(0), 0.0)
            way = better + way * (now / before)
            push = upper @ way + upper.T @ way - diagonal[:, None] * way
            step = np.divide(now, (way * push).sum(0), out=np.zeros(len(now)), where=open_)
            x, left, before = x + step * way, left - step * push, np.where(open_, now, 1.0)
        raise RuntimeError("the equations have no good answer: is the body held in every direction?")

    pardiso(12, np.zeros((n, 1)))
    return answer, lambda: solver.free_memory(everything=True)


def mises(s: np.ndarray) -> np.ndarray:
    """One number for a stress in all directions (von Mises), to compare with the yield point."""
    xx, yy, zz, xy, yz, zx = np.moveaxis(s, -1, 0)
    return np.sqrt(0.5 * ((xx - yy) ** 2 + (yy - zz) ** 2 + (zz - xx) ** 2) + 3 * (xy ** 2 + yz ** 2 + zx ** 2))
