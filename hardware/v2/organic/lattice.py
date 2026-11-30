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


def drop_islands(f: Field, lo, hi, step: float = 0.5, max_drop_mm3: float = 20.0) -> Field:
    """Убрать из тела всё, что не связано с самой большой частью (висящие обрезки рёбер): связность — по сетке
    шага step, обрезки с запасом в одну ячейку становятся пустотой; остальное поле не меняется. Кусок крупнее
    max_drop_mm3 — не обрезок, а оторвавшаяся деталь (держатель, рамка): ошибка."""
    from scipy.ndimage import binary_dilation, label, map_coordinates
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    axes = [np.arange(lo[i], hi[i] + step / 2, step) for i in range(3)]
    g = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)
    solid = (f(g) < 0).reshape([len(a) for a in axes])
    lab, n = label(solid)
    if n <= 1:
        return f
    sizes = np.bincount(lab.ravel())[1:]
    main = np.argmax(sizes) + 1
    big = [i + 1 for i, n in enumerate(sizes) if i + 1 != main and n * step ** 3 > max_drop_mm3]
    if big:
        c = np.argwhere(lab == big[0]).mean(0) * step + lo
        raise ValueError(f"от тела оторвался кусок {sizes[big[0] - 1] * step ** 3:.0f} мм³ у {c.round(1)}")
    islands = binary_dilation((lab > 0) & (lab != main)) & ~binary_dilation(lab == main)
    mask = islands.astype(np.float32)

    def g2(p):
        v = f(p)
        hit = map_coordinates(mask, ((p - lo) / step).T, order=0, mode="constant") > 0.5
        return np.where(hit, np.maximum(v, step), v)
    return g2


def keep_main(m: trimesh.Trimesh) -> trimesh.Trimesh:
    """Оставить в печатной сетке самую большую часть: тонкие обрезки на краях вырезов (0,2–0,4 мм) на шаге 0,2
    отделяются и печатались бы мусором. Если отпадает что-то толще 1 мм и крупнее 5 мм³ — это ошибка формы."""
    parts = m.split(only_watertight=False)
    if len(parts) <= 1:
        return m
    parts = sorted(parts, key=lambda p: abs(p.volume), reverse=True)
    for p in parts[1:]:
        if min(p.extents) > 1.0 and abs(p.volume) > 5.0:
            raise ValueError(f"от детали отделяется кусок {abs(p.volume):.1f} мм³ у {p.centroid.round(1)} — форма разорвана")
    return parts[0]

