import numpy as np
import pytest
import trimesh
from scipy.spatial import cKDTree

from body.sdf import mesh
from organic.lattice import seeds, voronoi_skin

R, STEP = 30.0, 10.0


@pytest.fixture(scope="module")
def sphere():
    return trimesh.creation.icosphere(subdivisions=5, radius=R)


@pytest.fixture(scope="module")
def pts(sphere):
    return seeds(sphere, lambda p: np.full(len(p), STEP), seed=1)


def ball(p):
    return np.linalg.norm(p, axis=1) - R


def test_seed_spacing_and_cover(sphere, pts):
    d, _ = cKDTree(pts).query(pts, k=2)
    assert d[:, 1].min() >= 0.8 * STEP
    probe = sphere.sample(3000, seed=2)
    assert cKDTree(pts).query(probe)[0].max() <= 1.2 * STEP


def test_struts_on_bisectors_cells_open(pts):
    skin = voronoi_skin(ball, pts, thickness=2.6, width=2.6)
    tree = cKDTree(pts)
    _, nb = tree.query(pts, k=2)
    a, b = pts, pts[nb[:, 1]]
    mid = (a + b) / 2
    mid = mid / np.linalg.norm(mid, axis=1)[:, None] * R
    assert (skin(mid) < 0).mean() > 0.95                       # на середине между соседями — ребро
    assert (skin(pts) > 0).mean() > 0.95                       # в центре ячейки — дыра
    u = (b - a) / np.linalg.norm(b - a, axis=1)[:, None]
    assert (skin(mid + u * 2.0) > 0).mean() > 0.9              # в 2 мм от ребра (полширины 1,3) — уже дыра


def test_open_fraction_and_connected(pts):
    skin = voronoi_skin(ball, pts, thickness=2.6, width=2.6)
    m = mesh(skin, (-33, -33, -33), (33, 33, 33), 0.4)
    assert len(m.split(only_watertight=False)) == 1
    full = 4 * np.pi * R ** 2 * 2.6
    assert 0.20 < m.volume / full < 0.55


def test_drop_islands():
    from organic.lattice import drop_islands
    big = lambda p: np.linalg.norm(p, axis=1) - 10.0
    small = lambda p: np.linalg.norm(p - np.array([20.0, 0, 0]), axis=1) - 1.2          # обрезок ~7 мм³
    f = drop_islands(lambda p: np.minimum(big(p), small(p)), (-14, -14, -14), (26, 14, 14), 0.5)
    m = mesh(f, (-14, -14, -14), (26, 14, 14), 0.25)
    assert len(m.split(only_watertight=False)) == 1
    assert f(np.array([[0.0, 0, 0], [9.5, 0, 0]])).max() < 0          # основное тело не тронуто
    assert f(np.array([[20.0, 0, 0]]))[0] > 0


def test_keep_main_drops_flakes_only():
    from organic.lattice import keep_main
    big = trimesh.creation.icosphere(radius=10)
    flake = trimesh.creation.box((2, 2, 0.4))
    flake.apply_translation([20, 0, 0])
    m = keep_main(trimesh.util.concatenate([big, flake]))
    assert len(m.split(only_watertight=False)) == 1 and abs(m.volume - big.volume) < 1e-6
    chunk = trimesh.creation.box((5, 5, 5))
    chunk.apply_translation([20, 0, 0])
    with pytest.raises(ValueError):
        keep_main(trimesh.util.concatenate([big, chunk]))



def test_drop_islands_refuses_big_parts():
    from organic.lattice import drop_islands
    big = lambda p: np.linalg.norm(p, axis=1) - 10.0
    part = lambda p: np.linalg.norm(p - np.array([20.0, 0, 0]), axis=1) - 4.0
    with pytest.raises(ValueError):
        drop_islands(lambda p: np.minimum(big(p), part(p)), (-14, -14, -14), (26, 14, 14), 0.5)
