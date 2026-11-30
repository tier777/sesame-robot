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
