import numpy as np
import pytest

from twin import params as P


@pytest.fixture(scope="module")
def iface():
    P.use_variant("legs_best")
    from organic import leg_parts as LP
    yield LP.interfaces()
    P.use_variant("v1")


def _radial(pts, anchor, axis):
    rel = pts - anchor
    return np.linalg.norm(rel - np.outer(rel @ axis, axis), axis=1)


def test_lengths(iface):
    assert np.linalg.norm((iface.knee_anchor - iface.hip_anchor)[:2]) == pytest.approx(50.0, abs=0.3)
    rel = iface.tip - iface.knee_anchor
    assert np.linalg.norm(rel - (rel @ iface.knee_axis) * iface.knee_axis) == pytest.approx(71.0, abs=1.0)


def test_horns_on_their_axes(iface):
    assert _radial(iface.hip_horn.vertices, iface.hip_anchor, iface.hip_axis).min() < 3.0
    assert _radial(iface.knee_horn.vertices, iface.knee_anchor, iface.knee_axis).min() < 3.0


def test_knee_servo_shaft_on_knee_axis(iface):
    # серва колена едет с лапой: её корпус рядом с осью колена, не у бедра
    c = iface.servo.bounds.mean(0)
    assert np.linalg.norm(c - iface.knee_anchor) < 20.0
    assert len(iface.femur_screws) == 3 and len(iface.foot_screws) == 3


def test_hardware_not_stretched(iface):
    # качалки и винты — жёсткие детали: длина качалки как у MG90S (~20 мм), винт ~4 мм
    assert iface.hip_horn.extents.max() < 22.0 and iface.knee_horn.extents.max() < 22.0
    assert all(s.extents.max() < 9.0 for s in iface.femur_screws + iface.foot_screws)


@pytest.fixture(scope="module")
def parts(iface):
    from organic import leg_parts as LP
    return LP


def _surface(m, n=4000):
    import trimesh
    return trimesh.sample.sample_surface_even(m, n, seed=5)[0]


def test_femur_clears_horns_and_screws(iface, parts):
    f = parts.femur_field()
    for horn in (iface.hip_horn, iface.knee_horn):
        assert (f(_surface(horn)) > 0.1).all()
    for s in iface.femur_screws:
        assert (f(_surface(s, 800)) > 0.0).all()
    # гнёзда открыты к серве: качалка, сдвинутая к серве, тоже свободна
    assert (f(_surface(iface.hip_horn) - [0, 0, 0.8]) > 0).all()
    assert (f(_surface(iface.knee_horn) - iface.knee_axis * 0.8) > 0).all()
    # и держат: над качалкой бедра и за качалкой колена есть пластик
    v = iface.hip_horn.vertices
    away = np.min([np.linalg.norm(v[:, :2] - sc.bounds.mean(0)[:2], axis=1) for sc in iface.femur_screws], axis=0) > 3.5
    top = v[away][np.argmax(v[away][:, 2])] + [0, 0, 1.2]
    assert f(top[None])[0] < 0


def test_foot_clears_servo_and_bites_flange_screws(iface, parts):
    f = parts.foot_field()
    assert (f(_surface(iface.servo, 8000)) > 0.15).all()
    k = iface.knee_anchor
    flange = [s for s in iface.foot_screws if np.linalg.norm(s.bounds.mean(0) - k) > 5.0]
    assert len(flange) == 2
    for s in flange:
        c = s.bounds.mean(0)
        axis_pts = c + np.outer(np.linspace(-1.5, 1.5, 7), iface.knee_axis)
        assert (f(axis_pts) > 0).all()                    # ось винта свободна (пилот)
        ring = c - iface.knee_axis * 2.0 + np.array([np.cross(iface.knee_axis, [0, 0, 1.0]) * 1.0, [0, 0, 1.0]])
        assert (f(ring) < 0).all()                         # а на радиусе 1 мм — пластик: саморез режет резьбу


def test_foot_never_hits_femur(iface, parts):
    from body.sdf import mesh
    from organic.leg_parts import _rotate
    P_ = P
    foot = mesh(parts.foot_field(), *parts.foot_region(), 0.5)
    pts = _surface(foot, 6000)
    ff = parts.femur_field()
    k, a = iface.knee_anchor, iface.knee_axis
    st = P_.fw_to_rad(parts.KNEE, P_.CAD_POSE_FW[parts.KNEE])
    for fw in range(0, 181, 5):
        q = _rotate(pts, k, a, P_.fw_to_rad(parts.KNEE, fw) - st)
        assert (ff(q) > 0.3).all(), fw


def test_one_piece(parts):
    from body.sdf import mesh
    for f, reg in ((parts.femur_field(), parts.femur_region()), (parts.foot_field(), parts.foot_region())):
        assert len(mesh(f, *reg, 0.4).split(only_watertight=False)) == 1


def test_bones_thick_enough(parts):
    assert 2 * parts.BONE_R >= 3.0 and 2 * min(parts.SHIN_R) >= 3.0 and parts.HEEL_R * 2 == 8.0


def test_strength(parts):
    # обычная нагрузка — в пределах; удар 10 Н вбок по кончику 71-мм лапы: лапа в пределах, бедро — не слабее
    # авторского бедра той же длины (оно само этот удар не проходит: 14,5 / 31 МПа)
    r = parts.strength()
    old = parts.strength(old_femur=True)["бедро, вбок"]
    for name, res in r.items():
        if name == "бедро, вбок":
            assert res.vm99 <= old.vm99 and res.von_mises.max() <= old.von_mises.max() and res.max_disp <= old.max_disp
        else:
            assert res.vm99 <= 5.0 and res.von_mises.max() <= 15.0, (name, res.vm99, res.von_mises.max())


def test_mirrors_match_twin_axes(parts):
    # зеркала: оси коленей в двойнике совпадают с зеркалами оси колена R4
    g = P.geometry()
    for hip, (knee, (sx, sy)) in parts.LEGS.items():
        ax = np.array([sx, sy, 1.0]) * parts.interfaces().knee_axis
        assert np.allclose(ax, g["joints"][knee]["axis"], atol=1e-3)
        hip_m = np.array([sx, sy, 1.0]) * parts.interfaces().hip_anchor
        assert np.linalg.norm(hip_m - g["joints"][hip]["anchor_mm"]) < 0.1


def test_front_and_rear_femurs_never_meet(iface, parts):
    # переднее и заднее бедро одной стороны (зеркала) при всех сочетаниях углов из поз — не ближе 1 мм
    from scipy.spatial import cKDTree
    from body.sdf import mesh
    from body.sweep import TRACES, _states
    from organic.leg_parts import _rotate
    m = mesh(parts.femur_field(), *parts.femur_region(), 0.4)
    rear = m.sample(8000, seed=1)
    tree = cKDTree(rear)
    front = rear * [-1, 1, 1]                                  # переднее бедро — зеркало через x = 0
    g = P.geometry()
    rel = lambda j, fw: P.fw_to_rad(j, fw) - P.fw_to_rad(j, P.CAD_POSE_FW[j])
    for f, r in (("R1", "R2"), ("L1", "L2")):
        ys = 1 if f == "R1" else -1
        pairs = {(s[P.CHANNEL[f]], s[P.CHANNEL[r]]) for s in _states(TRACES)}
        for a1, a2 in pairs:
            w = _rotate(front * [1, ys, 1], g["joints"][f]["anchor_mm"], [0, 0, 1], rel(f, a1))
            loc = _rotate(w, g["joints"][r]["anchor_mm"], [0, 0, 1], -rel(r, a2)) * [1, ys, 1]
            assert tree.query(loc)[0].min() > 1.0, (f, r, a1, a2)


def test_femur_screws_clamp(iface, parts):
    # под головкой каждого винта качалки — пластик (отвёртка не съела опору), над гнездом качалки — тоже
    f = parts.femur_field()
    for s in iface.femur_screws:
        c, out, top = parts.screw_head(s)
        side = np.cross(out, [1.0, 0, 0] if abs(out[0]) < 0.9 else [0, 1.0, 0])
        side /= np.linalg.norm(side)
        ring = lambda r, t: np.array([c + out * t + r * (np.cos(q) * side + np.sin(q) * np.cross(out, side))
                                      for q in np.linspace(0, 2 * np.pi, 12, endpoint=False)])
        assert (f(ring(2.6, top - 0.6)) < 0).all()
        horn = iface.hip_horn if out[2] > 0.5 else iface.knee_horn
        pocket_top = ((horn.vertices - c) @ out).max() + parts.HORN_GAP
        assert (f(ring(2.3, pocket_top + 0.3)) < 0).all()


def test_femur_clears_servo_tops(iface, parts):
    # пластины не трут неподвижные корпуса серв: серва колена (повёрнутая на любой угол) и серва бедра
    from organic.leg_parts import _rotate, _fw_range
    f = parts.femur_field()
    k, a = iface.knee_anchor, iface.knee_axis
    pts = _surface(iface.servo, 8000)
    rel = pts - k
    pts = pts[np.linalg.norm(rel - np.outer(rel @ a, a), axis=1) > 3.2]          # вал — в качалке
    st = P.fw_to_rad(parts.KNEE, P.CAD_POSE_FW[parts.KNEE])
    for fw in range(0, 181, 10):
        assert (f(_rotate(pts, k, a, P.fw_to_rad(parts.KNEE, fw) - st)) > 0.15).all(), fw
    hs = _surface(iface.hip_servo, 8000)
    rel = hs - iface.hip_anchor
    hs = hs[np.linalg.norm(rel - np.outer(rel @ iface.hip_axis, iface.hip_axis), axis=1) > 3.2]
    sh = P.fw_to_rad(parts.HIP, P.CAD_POSE_FW[parts.HIP])
    f0, f1 = _fw_range(parts.HIP)
    for fw in range(f0, f1 + 1, 10):
        assert (f(_rotate(hs, iface.hip_anchor, iface.hip_axis, -(P.fw_to_rad(parts.HIP, fw) - sh))) > 0.15).all(), fw


def test_femur_lies_flat(iface, parts):
    from body.sdf import mesh
    m = mesh(parts.femur_field(), *parts.femur_region(), 0.4)
    assert m.bounds[1][2] <= iface.hip_horn.bounds[1][2] + parts.PAD_T + 0.05
