import numpy as np
import pytest

from body.interfaces import load
from body.sdf import mesh
from twin import params as P


@pytest.fixture(scope="module", autouse=True)
def long_legs():
    P.use_variant("legs_best")
    yield
    P.use_variant("v1")


@pytest.fixture(scope="module")
def sh():
    from organic import shell_v3 as S3
    return S3


def _box(lo, hi, step=0.5):
    ax = [np.arange(lo[i], hi[i] + 1e-9, step) for i in range(3)]
    return np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 3)


def test_electronics_room(sh):
    # DevKit на штырях с разъёмами серв, зарядка, MPU, усилитель — под панцирем пусто
    for lo, hi in sh.ELECTRONICS:
        assert (sh.shell_field()(_box(lo, hi, 1.0)) > 0).all()


def test_leg_sweep_empty(sh):
    from body.sweep import keep_out
    pts = _box((-46, -44, 23), (46, 44, 56), 1.0)
    inside = keep_out()(pts) < -1.0
    assert (sh.shell_field()(pts[inside]) > 0).all()


def test_screw_pilots(sh):
    f = sh.shell_field()
    for x, y in load().cover_screws:
        axis = np.array([(x, y, z) for z in np.arange(23.2, 28.0, 0.4)])
        ring = np.array([(x + 2.0 * np.cos(a), y + 2.0 * np.sin(a), 26.0) for a in np.linspace(0, 6.28, 8, endpoint=False)])
        assert (f(axis) > 0).all() and (f(ring) < 0).all()


def test_windows_through(sh):
    f = sh.shell_field()
    for c, d in ((sh.OLED_CENTER, (1, 0, 0)), (sh.SWITCH_CENTER, (-1, 0, 0))):
        line = np.array([np.asarray(c) + np.asarray(d) * t for t in np.arange(-3, 6, 0.25)])
        assert (f(line) > 0).all()


def test_sits_on_deck_only(sh):
    pts = _box((-40, -19, 22.0), (40, 19, 22.9), 0.5)
    assert (sh.shell_field()(pts) > 0).all()


def test_one_piece_and_open(sh):
    m = mesh(sh.shell_field(), *sh.bounds(), 0.5)
    assert len(m.split(only_watertight=False)) == 1
    env = mesh(sh.envelope(), *sh.bounds(), 1.0)
    pts = env.sample(3000, seed=4)
    top = pts[pts[:, 2] > 30]
    assert (sh.shell_field()(top) > 0).mean() >= 0.40


def test_strength_drop(sh):
    from body import strength as S
    from body.fea import solve
    solid, origin = S.voxels_from_field(sh.shell_field(), *sh.bounds())
    solid, _ = S.largest_component(solid)
    sup = [("ball", (x, y, 25.0), 3.0) for x, y in load().cover_screws]
    r = solve(solid, origin, S.H, sup, [("ball", (0.0, 0.0, sh.TOP - 1.0), 6.0, (0, -20.0, 0))])
    assert r.vm99 <= 5.0 and r.von_mises.max() <= 15.0 and r.max_disp <= 0.5


def test_oled_holder_and_switch_frame_present(sh):
    # держатель платы OLED (боковые стенки гнезда) и рамка выключателя на месте, не отвалились
    f = sh.shell_field()
    x1 = load().frame_mesh.bounds[1][0]
    xb = x1 - sh.SKIN_T - sh.OLED_BOARD[2] / 2
    yr = sh.OLED_BOARD[0] / 2 + 0.6
    zs = np.arange(sh.OLED_CENTER[2] - 8, sh.OLED_CENTER[2] + 8, 2.0)
    assert (f(np.array([(xb, s * yr, z) for s in (-1, 1) for z in zs])) < 0).all()
    xs, _, zc = sh.SWITCH_CENTER
    for y, z in ((0.0, zc + sh.SWITCH_CUT[1] / 2 + 2), (0.0, zc - sh.SWITCH_CUT[1] / 2 - 2),
                 (sh.SWITCH_CUT[0] / 2 + 2, zc), (-sh.SWITCH_CUT[0] / 2 - 2, zc)):
        ray = np.array([(x, y, z) for x in np.arange(xs - 6, xs + 4, 0.2)])      # сквозь заднюю стенку
        assert (f(ray) < 0).sum() >= 8                                          # стенка не тоньше ~1,6 мм
