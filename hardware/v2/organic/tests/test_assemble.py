import trimesh

from organic import assemble as A


def test_slim_keeps_shape():
    m = trimesh.creation.icosphere(subdivisions=6, radius=20)
    s = A.slim(m, 2000)
    assert len(s.faces) <= 2200
    assert abs(s.volume - m.volume) / m.volume < 0.02


def test_twin_replaces_body_parts():
    assert set(A.REPLACE) == {"frame_v2", "bay_lid_v2", "=>[0:1:1:108]"}
    assert {n.split(" ")[0].split("-")[0] for n in A.DROP} == {"Display_OLED_0.96_128x64", "OLED", "KCD1", "S2"}
