"""Сетка Вороного на поверхности: точки по поверхности с переменным шагом, от оболочки остаются только рёбра
вдоль границ ячеек (как на сетчатых органических конструкциях)."""
from __future__ import annotations

from typing import Callable

import numpy as np
import trimesh
from scipy.spatial import cKDTree

from body.sdf import Field


def seeds(surface: trimesh.Trimesh, spacing: Callable[[np.ndarray], np.ndarray], seed: int = 0,
          oversample: int = 40) -> np.ndarray:
    """Выборка Пуассона на поверхности: кандидаты равномерно по площади, точка берётся, если ближе spacing(точки)
    к ней нет уже взятых."""
    smin = float(np.min(spacing(surface.vertices)))
    n = int(oversample * surface.area / (smin ** 2))
    cand = surface.sample(n, seed=seed)
    rng = np.random.default_rng(seed)
    cand = cand[rng.permutation(len(cand))]
    sp = spacing(cand)
    taken: list[np.ndarray] = []
    tree, batch = None, []
    for p, s in zip(cand, sp):
        if tree is not None and tree.query_ball_point(p, s, return_length=True):
            continue
        if batch and np.min(np.linalg.norm(np.array(batch) - p, axis=1)) < s:
            continue
        batch.append(p)
        if len(batch) >= 64:                      # дерево перестраивается пачками
            taken += batch
            tree, batch = cKDTree(np.array(taken)), []
    taken += batch
    return np.array(taken)


def voronoi_skin(envelope: Field, pts: np.ndarray, thickness: float, width: float) -> Field:
    """Оболочка толщины thickness вдоль нуля envelope, от которой остаются полосы шириной width вдоль границ ячеек
    Вороного точек pts. (F2 − F1)/2 — расстояние до серединного перпендикуляра между двумя ближайшими точками."""
    tree = cKDTree(pts)

    def f(p):
        shell = np.abs(envelope(p)) - thickness / 2
        d, _ = tree.query(p, k=2)
        edge = (d[:, 1] - d[:, 0]) / 2 - width / 2
        return np.maximum(shell, edge)
    return f
