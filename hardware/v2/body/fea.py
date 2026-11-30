"""Линейная упругость на вокселах (шестигранники 8 узлов): перемещения и напряжения по Мизесу.
Единицы: мм, Н, МПа. Решатель — алгебраический многосеточный (pyamg) с сопряжёнными градиентами."""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache

import numpy as np
import pyamg
from scipy.sparse import coo_matrix

E_PETG, NU_PETG = 2000.0, 0.38
CORNERS = np.array([(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)])


def _D(E: float, nu: float) -> np.ndarray:
    l, m = E * nu / ((1 + nu) * (1 - 2 * nu)), E / (2 * (1 + nu))
    D = np.zeros((6, 6))
    D[:3, :3] = l
    D[np.arange(3), np.arange(3)] = l + 2 * m
    D[np.arange(3, 6), np.arange(3, 6)] = m
    return D


def _B(xi, h: float) -> np.ndarray:
    """Матрица деформаций куба со стороной h в точке xi ∈ [0,1]³ (6×24)."""
    s = 2 * CORNERS - 1                                   # ±1
    x = 2 * np.asarray(xi) - 1
    dN = np.empty((8, 3))
    for a in range(8):
        dN[a, 0] = s[a, 0] * (1 + s[a, 1] * x[1]) * (1 + s[a, 2] * x[2]) / 8
        dN[a, 1] = s[a, 1] * (1 + s[a, 0] * x[0]) * (1 + s[a, 2] * x[2]) / 8
        dN[a, 2] = s[a, 2] * (1 + s[a, 0] * x[0]) * (1 + s[a, 1] * x[1]) / 8
    dN *= 2 / h                                           # d/dξ → d/dx
    B = np.zeros((6, 24))
    for a in range(8):
        bx, by, bz = dN[a]
        B[:, 3 * a:3 * a + 3] = [[bx, 0, 0], [0, by, 0], [0, 0, bz], [by, bx, 0], [0, bz, by], [bz, 0, bx]]
    return B


@lru_cache(maxsize=8)
def _Ke(h: float, E: float, nu: float) -> np.ndarray:
    D, g = _D(E, nu), (1 - 1 / np.sqrt(3)) / 2
    K = np.zeros((24, 24))
    for xi in ((a, b, c) for a in (g, 1 - g) for b in (g, 1 - g) for c in (g, 1 - g)):
        B = _B(xi, h)
        K += B.T @ D @ B * (h ** 3) / 8
    return K


@dataclass
class Result:
    nodes: np.ndarray        # координаты узлов, мм
    u: np.ndarray            # перемещения узлов (N×3), мм
    elem_centers: np.ndarray
    von_mises: np.ndarray    # по элементам, МПа

    @property
    def max_disp(self) -> float:
        return float(np.linalg.norm(self.u, axis=1).max())

    @property
    def vm99(self) -> float:
        return float(np.percentile(self.von_mises, 99))

    def disp_at(self, pts: np.ndarray) -> np.ndarray:
        from scipy.spatial import cKDTree
        return self.u[cKDTree(self.nodes).query(pts)[1]]


def _select(nodes: np.ndarray, spec) -> np.ndarray:
    kind = spec[0]
    if kind in ("x<", "y<", "z<"):
        return nodes[:, "xyz".index(kind[0])] <= spec[1]
    if kind in ("x>", "y>", "z>"):
        return nodes[:, "xyz".index(kind[0])] >= spec[1]
    if kind == "ball":
        return np.linalg.norm(nodes - np.asarray(spec[1], float), axis=1) <= spec[2]
    raise ValueError(f"непонятный выбор узлов: {spec}")


def solve(solid: np.ndarray, origin, h: float, supports, loads, E: float = E_PETG, nu: float = NU_PETG,
          tol: float = 1e-8) -> Result:
    """solid — булева сетка элементов (nx, ny, nz); элемент (i,j,k) занимает [origin + (i,j,k)·h, +h].
    supports — заделки: ("x<", v) | ("x>", v) | ("ball", центр, радиус); loads — те же выборки + вектор силы (Н),
    сила делится поровну между выбранными узлами."""
    origin = np.asarray(origin, float)
    ei = np.argwhere(solid)
    if not len(ei):
        raise ValueError("пустая сетка")
    shape = np.array(solid.shape) + 1
    node_grid = (ei[:, None, :] + CORNERS[None]).reshape(-1, 3)
    flat = np.ravel_multi_index(node_grid.T, shape)
    used, inv = np.unique(flat, return_inverse=True)
    conn = inv.reshape(-1, 8)
    nodes = origin + np.array(np.unravel_index(used, shape)).T * h
    n = len(nodes)
    dof = (3 * conn[:, :, None] + np.arange(3)[None, None]).reshape(-1, 24)
    Ke = _Ke(h, E, nu)
    rows = np.repeat(dof, 24, axis=1).ravel().astype(np.int32)
    cols = np.tile(dof, (1, 24)).ravel().astype(np.int32)
    vals = np.tile(Ke.ravel(), len(dof))
    K = coo_matrix((vals, (rows, cols)), shape=(3 * n, 3 * n)).tocsr()
    del rows, cols, vals

    fixed = np.zeros(3 * n, bool)
    for spec in supports:
        sel = _select(nodes, spec)
        if not sel.any():
            raise ValueError(f"заделка {spec} не попала ни в один узел")
        fixed[(3 * np.nonzero(sel)[0][:, None] + np.arange(3)).ravel()] = True
    f = np.zeros(3 * n)
    for spec in loads:
        sel = _select(nodes, spec[:-1])
        if not sel.any():
            raise ValueError(f"нагрузка {spec[:-1]} не попала ни в один узел")
        idx = np.nonzero(sel)[0]
        f[(3 * idx[:, None] + np.arange(3)).ravel()] += np.tile(np.asarray(spec[-1], float) / len(idx), len(idx))
    free = ~fixed
    Kff = K[free][:, free].tocsr()
    # моды твёрдого тела — для многосеточного решателя упругости
    c = nodes - nodes.mean(axis=0)
    B = np.zeros((3 * n, 6))
    B[0::3, 0] = B[1::3, 1] = B[2::3, 2] = 1
    B[0::3, 3], B[1::3, 3] = -c[:, 1], c[:, 0]
    B[1::3, 4], B[2::3, 4] = -c[:, 2], c[:, 1]
    B[0::3, 5], B[2::3, 5] = c[:, 2], -c[:, 0]
    ml = pyamg.smoothed_aggregation_solver(Kff, B=B[free], symmetry="symmetric", max_coarse=500)
    u = np.zeros(3 * n)
    u[free] = ml.solve(f[free], tol=tol, accel="cg", maxiter=400)

    D = _D(E, nu)
    Bc = _B((0.5, 0.5, 0.5), h)
    eps = np.einsum("ij,ej->ei", Bc, u[dof])
    s = eps @ D.T
    vm = np.sqrt(0.5 * ((s[:, 0] - s[:, 1]) ** 2 + (s[:, 1] - s[:, 2]) ** 2 + (s[:, 2] - s[:, 0]) ** 2)
                 + 3 * (s[:, 3] ** 2 + s[:, 4] ** 2 + s[:, 5] ** 2))
    return Result(nodes, u.reshape(-1, 3), origin + (ei + 0.5) * h, vm)
