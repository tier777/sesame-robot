import zipfile

import trimesh

from organic import render as R


def test_plates(tmp_path):
    frame = trimesh.creation.box((82, 70, 26))
    frame.apply_translation([0, 0, 10])
    lid = trimesh.creation.box((79, 35, 2))
    shell = trimesh.creation.box((84, 40, 38))
    shell.apply_translation([0, 0, 42])
    paths = R.plates({"frame_v3": frame, "bay_lid_v3": lid, "shell_v3": shell}, tmp_path)
    assert [p.name for p in paths] == ["plate_frame_v3.3mf", "plate_shell_v3.3mf"]
    with zipfile.ZipFile(paths[0]) as z:
        xml = z.read("3D/3dmodel.model").decode()
    assert xml.count("<object ") == 2
    with zipfile.ZipFile(paths[1]) as z:
        xml = z.read("3D/3dmodel.model").decode()
    zs = [float(v.split('"')[0]) for v in xml.split(' z="')[1:]]
    assert min(zs) == 0.0 and abs(max(zs) - 38) < 1e-3          # панцирь ободом на стол
