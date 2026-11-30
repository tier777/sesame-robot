import numpy as np
import pytest

from body.fea import solve


def _bar(L, b, t, h):
    nx, ny, nz = round(L / h), round(b / h), round(t / h)
    return np.ones((nx, ny, nz), bool), np.zeros(3)


def test_cantilever_tip_deflection():
    # балка 40×4×4, заделка x=0, 1 Н вниз на торце: Эйлер–Бернулли δ = F·L³ / (3·E·I) = 0,500 мм
    h = 0.5
    solid, origin = _bar(40, 4, 4, h)
    r = solve(solid, origin, h, supports=[("x<", 0.01)], loads=[("x>", 39.99, (0, 0, -1.0))], E=2000, nu=0.3)
    tip = r.disp_at(np.array([[40, 2, 2]]))[0]
    assert 0.40 < -tip[2] < 0.55


def test_uniaxial_stress():
    # стержень 20×4×4 растянут силой 16 Н: σ = 1 МПа
    h = 0.5
    solid, origin = _bar(20, 4, 4, h)
    r = solve(solid, origin, h, supports=[("x<", 0.01)], loads=[("x>", 19.99, (16.0, 0, 0))], E=2000, nu=0.3)
    assert np.median(r.von_mises) == pytest.approx(1.0, rel=0.1)


def test_sphere_selectors():
    h = 0.5
    solid, origin = _bar(20, 4, 4, h)
    r = solve(solid, origin, h, supports=[("ball", (0, 2, 2), 1.5)], loads=[("ball", (20, 2, 2), 1.5, (0, 0, -0.1))])
    assert r.max_disp > 0 and np.isfinite(r.von_mises).all()


def test_floating_island_dropped():
    from body.strength import largest_component
    s = np.zeros((10, 4, 4), bool)
    s[:6] = True
    s[8:] = True                       # отдельный кусок
    kept, dropped = largest_component(s)
    assert kept.sum() == 6 * 16 and dropped == 2 * 16
