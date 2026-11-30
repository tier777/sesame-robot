import hashlib
import json

import numpy as np
import pytest

from organic.legs import choose, coxa, stretch_geometry, tibia
from twin import params as P

BASE = P.HERE / "out_v2"


def _digest(d):
    return hashlib.md5((d / "geometry.json").read_bytes()).hexdigest()


@pytest.fixture(scope="module")
def stretched(tmp_path_factory):
    out = tmp_path_factory.mktemp("legs")
    before = (_digest(P.HERE / "out"), _digest(BASE))
    g = stretch_geometry(BASE, coxa_mm=50.0, tibia_mm=63.0, out_dir=out)
    return g, out, before


def test_lengths(stretched):
    g, out, _ = stretched
    for hip, foot in (("R1", "R3"), ("L2", "L4")):
        assert coxa(g, hip) == pytest.approx(50.0, abs=0.3)
        assert tibia(out, g, foot) == pytest.approx(63.0, abs=1.0)


def test_knee_servo_moves_with_knee(stretched):
    g, _, _ = stretched
    base = json.loads((BASE / "geometry.json").read_text())
    for foot in ("R3", "L4"):
        rel_new = np.array(g["servos"][foot]["case_center_mm"]) - g["joints"][foot]["anchor_mm"]
        rel_old = np.array(base["servos"][foot]["case_center_mm"]) - base["joints"][foot]["anchor_mm"]
        assert np.allclose(rel_new, rel_old, atol=0.2)


def test_femur_knee_pocket_rigid(stretched):
    # гнездо сервы колена в бедре едет целиком вместе с осью колена, не растягивается (иначе лапа задевает его)
    import trimesh
    g, out, _ = stretched
    base = json.loads((BASE / "geometry.json").read_text())
    for hip, foot in (("R1", "R3"), ("L2", "L4")):
        old = trimesh.load(BASE / base["links"][f"femur_{hip}"]["visual"]).vertices
        new = trimesh.load(out / g["links"][f"femur_{hip}"]["visual"]).vertices
        shift = np.array(g["joints"][foot]["anchor_mm"]) - base["joints"][foot]["anchor_mm"]
        near = np.linalg.norm(old - base["joints"][foot]["anchor_mm"], axis=1) < 15.0
        assert near.sum() > 100
        assert np.allclose(new[near] - old[near], shift, atol=0.2)


def test_femur_volume_scales(stretched):
    g, _, _ = stretched
    base = json.loads((BASE / "geometry.json").read_text())
    ratio = g["links"]["femur_R1"]["printed_volume_cm3"] / base["links"]["femur_R1"]["printed_volume_cm3"]
    assert ratio == pytest.approx(50.0 / 37.7, rel=0.15)


def test_base_untouched(stretched):
    _, _, before = stretched
    assert before == (_digest(P.HERE / "out"), _digest(BASE))


def _row(c, t, **kw):
    r = {"coxa": c, "tibia": t, "fell": False, "knee_mean_stand_pct": 20, "knee_mean_walk_pct": 30,
         "stall_s": 0.0, "collisions": 0, "margin_stand_mm": 55}
    r.update(kw)
    return r


def test_choose_longest_passing():
    rows = [_row(38, 47), _row(44, 63), _row(50, 63), _row(50, 71, knee_mean_stand_pct=55), _row(44, 71, fell=True)]
    assert (choose(rows)["coxa"], choose(rows)["tibia"]) == (50, 63)


def test_choose_rejects_collisions_and_stall():
    rows = [_row(38, 47), _row(44, 55, collisions=2), _row(38, 55, stall_s=0.4)]
    assert (choose(rows)["coxa"], choose(rows)["tibia"]) == (38, 47)


def test_choose_none_passing_keeps_current():
    rows = [_row(44, 55, fell=True)]
    c = choose(rows)
    assert c["coxa"] == pytest.approx(37.7) and "ни один" in c["why"]


def test_choose_verified_falls_back_when_full_poses_fail():
    from organic.legs import choose_verified
    rows = [_row(50, 71, margin_stand_mm=52), _row(50, 63, margin_stand_mm=53), _row(44, 55)]
    checked = []

    def verify(c, t):
        checked.append((c, t))
        return [] if (c, t) == (50, 63) else ["dance"]
    best = choose_verified(rows, verify)
    assert (best["coxa"], best["tibia"]) == (50, 63) and checked == [(50, 71), (50, 63)]
    assert "dance" in best["rejected"][0][1]


def test_stretched_links_marked(stretched):
    g, _, _ = stretched
    assert all("stretch" in g["links"][f"femur_{h}"] for h in P.HIPS)
    assert all("stretch" in g["links"][f"foot_{f}"] for f in ("R3", "R4", "L3", "L4"))


def test_calibration_uses_stretched_meshes():
    # калибровка (упоры) должна видеть удлинённые бедро и лапу, а не детали из STEP
    import trimesh
    from twin import calibrate as C
    P.use_variant("legs_best")
    try:
        g = P.geometry()
        for link in ("femur_R1", "foot_R3"):
            vis = trimesh.load(P.OUT / g["links"][link]["visual"])
            got = trimesh.util.concatenate(C._link_meshes(link))
            assert np.allclose(got.bounds, vis.bounds, atol=0.3)
    finally:
        P.use_variant("v1")
