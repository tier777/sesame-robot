"""Каркас Sesame v3: функциональное ядро рамы v2.1 (дека, гнёзда серв с костями, бобышки, гнёзда звука, места плат)
без коробчатых стенок, а вокруг — сетчатая оболочка Вороного по гладкому силуэту низа корпуса. Ячейки мельче у точек
нагрузки (фланцы серв, саморезы), крупнее вдали. Ноги — вариант двойника legs_v3 (бёдра и лапы v3, 50/71).
  python -m organic.frame_v3  → organic/out/frame_v3.stl, bay_lid_v3.stl"""
from __future__ import annotations

from functools import lru_cache
from pathlib import Path

import numpy as np

from body import frame_v2 as F2
from body import sdf as S
from body.interfaces import load
from organic.lattice import keep_main, seeds, voronoi_skin

OUT = Path(__file__).parent / "out"
P2 = F2.Params(walls=False)
SKIN_T, STRUT_W = 2.6, 2.6
SPACING_NEAR, SPACING_FAR, SPACING_REACH = 6.0, 16.0, 30.0
ROUND, BLEND = 6.0, 6.0


def bounds():
    lo, hi = load().frame_mesh.bounds
    return np.array([lo[0] - 4, lo[1] - 4, P2.bay_floor_z - P2.lid_t - 4]), np.array([hi[0] + 4, hi[1] + 4, P2.deck_top + 3])


def envelope() -> S.Field:
    """Гладкий силуэт низа корпуса: капсула отсека во всю длину и «подушки» вокруг гнёзд серв, слитые с радиусом 6."""
    v1 = load()
    lo, hi = v1.frame_mesh.bounds
    half_y = P2.bay_half[1] + SKIN_T / 2                     # внутренняя грань оболочки — по стенке кармана отсека
    z0, z1 = P2.bay_floor_z - SKIN_T / 2, P2.deck_top
    core = S.box((hi[0] - lo[0], 2 * half_y, z1 - z0), ((lo[0] + hi[0]) / 2, 0, (z0 + z1) / 2), r=ROUND)
    pods = []
    for s in v1.servos.values():
        blo, bhi = s.body_lo - P2.servo_gap - P2.wall, s.body_hi + P2.servo_gap + P2.wall
        blo[2] = s.body_lo[2] - 1.5
        bhi[2] = P2.deck_top
        pods.append(S.box(bhi - blo, (blo + bhi) / 2, r=4.0))
    f = core
    for pod in pods:
        f = S.smooth_union(f, pod, BLEND)
    return f


def load_points() -> np.ndarray:
    v1 = load()
    pts = [h for s in v1.servos.values() for h in s.flange_holes]
    pts += [np.array([x, y, P2.deck_top - 1]) for x, y in v1.cover_screws]
    pts += [np.array([x, y, P2.bay_floor_z + 2]) for x, y in P2.lid_screws]
    return np.array(pts, float)


def spacing(p: np.ndarray) -> np.ndarray:
    from scipy.spatial import cKDTree
    d = cKDTree(load_points()).query(p)[0]
    return SPACING_NEAR + (SPACING_FAR - SPACING_NEAR) * np.clip((d - 4.0) / SPACING_REACH, 0, 1)


@lru_cache(maxsize=1)
def _seeds() -> np.ndarray:
    lo, hi = bounds()
    surf = S.mesh(envelope(), lo, hi, 1.0)
    return seeds(surf, spacing, seed=7)


def skin() -> S.Field:
    return voronoi_skin(envelope(), _seeds(), SKIN_T, STRUT_W)


def lid_clearance() -> S.Field:
    """Место крышки отсека: оболочку там убираем, крышка ложится на низ каркаса."""
    v1 = load()
    lo, hi = v1.frame_mesh.bounds
    z = P2.bay_floor_z - P2.lid_t / 2
    return S.box((hi[0] - lo[0] - 0.4, 2 * P2.bay_outer[1] + 0.6, P2.lid_t + 0.6), ((lo[0] + hi[0]) / 2, 0, z - 0.3))


@lru_cache(maxsize=1)
def frame_field() -> S.Field:
    return S.difference(F2.frame_field(P2, extra=skin()), lid_clearance())


def lid_field() -> S.Field:
    return F2.lid_field(P2)


def build(out_dir: Path = OUT, step: float = 0.2) -> dict:
    from body.check import fits
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    problems = fits(frame_field(), lid_field(), P2)
    if problems:
        raise ValueError("каркас v3 не собирается:\n- " + "\n- ".join(problems))
    lo, hi = bounds()
    frame = keep_main(S.mesh(frame_field(), lo, hi, step))
    lid = F2.slim(S.mesh(lid_field(), lo, [hi[0], hi[1], P2.bay_floor_z + 2], step), 60_000)
    for name, m in (("frame_v3", frame), ("bay_lid_v3", lid)):
        if not m.is_watertight:
            raise ValueError(f"{name}: сетка не замкнута")
        m.export(out_dir / f"{name}.stl")
    return {"frame": out_dir / "frame_v3.stl", "lid": out_dir / "bay_lid_v3.stl", "meshes": (frame, lid)}


if __name__ == "__main__":
    from twin import params as P
    import sys
    v = sys.argv[1] if len(sys.argv) > 1 else "legs_v3"
    P.use_variant(v)
    # legs_best — корпус по растянутым авторским ногам в out/base: его обходят кости бёдер v3 (organic.leg_parts)
    r = build(OUT if v == "legs_v3" else OUT / "base")
    f, l = r["meshes"]
    print(f"каркас v3: {f.volume / 1000:.1f} см³, крышка отсека: {l.volume / 1000:.1f} см³ → {r['frame'].parent}")
