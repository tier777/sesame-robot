import numpy as np
import pytest

from body.check import fits, overhang_patches
from body.interfaces import load
from body.sdf import mesh
from twin import params as P


@pytest.fixture(scope="module", autouse=True)
def long_legs():
    P.use_variant("legs_best")
    yield
    P.use_variant("v1")


@pytest.fixture(scope="module")
def v3():
    from organic import frame_v3 as F3
    return F3


@pytest.fixture(scope="module")
def coarse(v3):
    lo, hi = v3.bounds()
    return mesh(v3.frame_field(), lo, hi, 0.5)


def _box(lo, hi, step=0.5):
    ax = [np.arange(lo[i], hi[i] + 1e-9, step) for i in range(3)]
    return np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 3)


def test_fits(v3):
    assert fits(v3.frame_field(), v3.lid_field()) == []


def test_servos_holder_screws(v3):
    f = v3.frame_field()
    for s in load().servos.values():
        assert (f(_box(s.body_lo + 0.05, s.body_hi - 0.05)) > 0).all()
    assert (f(_box((-29.0, -15.5, -2.35), (29.0, 15.5, 13.55))) > 0).all()
    for x, y in load().cover_screws:
        assert (f(np.array([(x, y, z) for z in np.arange(-2.0, 20.95, 0.5)])) > 0).all()
    assert (f(_box((-40, -34, 23.08), (40, 34, 23.08), 0.5)) > 0).all()


def test_long_leg_sweep_empty(v3):
    from body.sweep import keep_out
    pts = _box((-46, -46, -8), (46, 46, 36), 1.0)          # вся область, где ноги могут встретить корпус
    inside = keep_out()(pts) < -1.0
    assert inside.any() and (v3.frame_field()(pts[inside]) > 0).all()


def test_one_piece(coarse):
    assert len(coarse.split(only_watertight=False)) == 1


def test_cells_visible(v3):
    env = v3.envelope()
    lo, hi = v3.bounds()
    surf = mesh(env, lo, hi, 1.0)
    pts = surf.sample(4000, seed=3)
    side = pts[(np.abs(pts[:, 1]) > 12) & (pts[:, 2] > 0) & (pts[:, 2] < 20)]
    open_share = (v3.frame_field()(side) > 0).mean()
    assert open_share >= 0.40, f"ячеек видно мало: открыто {open_share:.0%} боковой поверхности"


def test_printable(coarse):
    assert overhang_patches(coarse, bed_z=23.0) <= 20.0


def test_strength(v3):
    from body import strength as S
    lo, hi = v3.bounds()
    solid, origin = S.voxels_from_field(v3.frame_field(), lo, hi)
    for r in S.analyze(solid, origin, S.V2_BATTERY).values():
        assert r.vm99 <= 5.0 and r.von_mises.max() <= 15.0 and r.max_disp <= 0.2
