import numpy as np
import pytest

from body import frame_v2 as F
from body import strength as S


def _solid(p):
    lo, hi = F.load().frame_mesh.bounds
    return S.voxels_from_field(F.frame_field(p), [lo[0] - 2, lo[1] - 2, -5], [hi[0] + 2, hi[1] + 2, 24])


@pytest.fixture(scope="module")
def results():
    boxy = F.Params(bones=False, blend_k=1.5, window_threshold=0.3)     # v2 как была
    organic = F.Params()
    out = {}
    for name, p in (("boxy", boxy), ("organic", organic)):
        s, o = _solid(p)
        out[name] = (S.analyze(s, o, S.V2_BATTERY), s.sum() * S.H ** 3 / 1000)
    return out


def test_organic_is_default():
    p = F.Params()
    assert p.bones and p.blend_k >= 3.0


def test_bones_make_it_stiffer(results):
    stance = "стойка на двух ногах ×3 g"
    assert results["organic"][0][stance].max_disp < 0.75 * results["boxy"][0][stance].max_disp


def test_not_heavier(results):
    assert results["organic"][1] <= results["boxy"][1] * 1.10


def test_absolute_strength(results):
    for r in results["organic"][0].values():
        assert r.vm99 <= 5.0 and r.von_mises.max() <= 15.0 and r.max_disp <= 0.2


def test_bones_printable():
    for a, b in F.bone_segments(F.Params()):
        d = np.asarray(b) - np.asarray(a)
        assert abs(d[2]) / np.linalg.norm(d) >= np.sin(np.radians(45)) - 1e-6
