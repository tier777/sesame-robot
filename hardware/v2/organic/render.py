"""Картинки Sesame v3 и плиты для печати (3MF на стол K1 Max).  python -m organic.render
Каркас — декой вниз, без поддержек; крышка отсека — как стоит; панцирь — ободом на стол, древовидные поддержки;
бёдра — пластиной бедра на стол, лапы — плашмя обоймой на стол, обе с древовидными поддержками."""
from __future__ import annotations

import subprocess
from pathlib import Path

import trimesh

from body.render import plate_3mf, print_pose

OUT = Path(__file__).parent / "out"
PARTS = ("frame_v3", "bay_lid_v3", "shell_v3")
VIEWS = {                       # камера OpenSCAD: сдвиг x,y,z, поворот x,y,z, расстояние
    "assembly": "0,0,30,62,0,35,330",
    "side": "0,0,30,90,0,0,300",
    "front": "0,0,30,90,0,90,280",
    "bottom": "0,0,10,125,0,35,300",
    "shell_top": "0,0,40,40,0,210,240",
}


def leg_print_pose(m: trimesh.Trimesh, down) -> trimesh.Trimesh:
    """Повернуть так, чтобы направление down смотрело в стол; длинной стороной — вдоль Y."""
    import numpy as np
    m = m.copy()
    m.apply_transform(trimesh.geometry.align_vectors(np.asarray(down, float), [0, 0, -1.0]))
    if m.extents[0] > m.extents[1]:
        m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 0, 1]))
    m.apply_translation(-m.bounds[0])
    return m


def leg_plate(out: Path = OUT) -> Path:
    """Восемь деталей ног: ряд бёдер (пластина бедра — верх — на столе), ряд лап (обоймой на столе)."""
    import numpy as np
    from organic import leg_parts as LP
    a = LP.interfaces().knee_axis
    objs = {}
    for part, down in (("femur", lambda s: [0, 0, 1.0]), ("foot", lambda s: -np.array(s) * a)):
        for hip, (knee, (sx, sy)) in LP.LEGS.items():
            leg = hip if part == "femur" else knee
            objs[f"{part}_v3_{leg}"] = leg_print_pose(trimesh.load(out / f"{part}_v3_{leg}.stl"),
                                                      down([sx, sy, 1.0]))
    return plate_3mf(objs, out / "plate_legs_v3.3mf", gap=8.0, cols=4)


def plates(meshes: dict[str, trimesh.Trimesh], out: Path = OUT) -> list[Path]:
    out = Path(out)
    a = plate_3mf({"frame_v3": print_pose(meshes["frame_v3"], True),
                   "bay_lid_v3": print_pose(meshes["bay_lid_v3"], False)}, out / "plate_frame_v3.3mf")
    b = plate_3mf({"shell_v3": print_pose(meshes["shell_v3"], False)}, out / "plate_shell_v3.3mf")
    return [a, b]


def renders(out: Path = OUT) -> list[Path]:
    """Сборка в позе stand: каркас, панцирь, крышка отсека, ноги 50/71 и сервы из двойника v3."""
    import json
    from twin import params as P
    twin = P.HERE / "out_v3"
    g = json.loads((twin / "geometry.json").read_text())
    tmp = out / "render_parts"
    tmp.mkdir(parents=True, exist_ok=True)
    legs = [twin / info["visual"] for link, info in g["links"].items() if link != "torso"]
    trimesh.util.concatenate([trimesh.load(p) for p in legs]).export(tmp / "legs.stl")
    from body.interfaces import load
    trimesh.util.concatenate([s.case for s in load().servos.values()]).export(tmp / "hip_servos.stl")
    scad = tmp / "v3.scad"
    scad.write_text(f'''view = "assembly";
module frame() color("#e8892b") import("{out / 'frame_v3.stl'}");
module lid() color("#9ad14b") import("{out / 'bay_lid_v3.stl'}");
module shell() color("#f2efe6") import("{out / 'shell_v3.stl'}");
module legs() {{ color("#7a7f87") import("{tmp / 'legs.stl'}"); color("#3b7dd8") import("{tmp / 'hip_servos.stl'}"); }}
if (view == "shell_top") shell();
else if (view == "bottom") {{ frame(); lid(); legs(); }}
else {{ frame(); lid(); shell(); legs(); }}
''')
    res = []
    for view, cam in VIEWS.items():
        dst = out / "renders" / f"{view}.png"
        dst.parent.mkdir(exist_ok=True)
        subprocess.run(["openscad", "--colorscheme=Tomorrow", "--imgsize=1400,1000", f"--camera={cam}",
                        "--viewall", "--autocenter", "-D", f'view="{view}"', "-o", str(dst), str(scad)],
                       check=True, capture_output=True)
        res.append(dst)
    return res


def main() -> None:
    meshes = {n: trimesh.load(OUT / f"{n}.stl") for n in PARTS}
    for p in [*plates(meshes), leg_plate()]:
        print(f"плита: {p.relative_to(OUT.parents[2])} ({p.stat().st_size / 1e6:.1f} МБ)")
    for p in renders():
        print(f"картинка: {p.relative_to(OUT.parent)}")


if __name__ == "__main__":
    main()
