"""Картинки Sesame v3 и плиты для печати (3MF на стол K1 Max).  python -m organic.render
Каркас — декой вниз, без поддержек; крышка отсека — как стоит; панцирь — ободом на стол, древовидные поддержки."""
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
    for p in plates(meshes):
        print(f"плита: {p.relative_to(OUT.parents[2])} ({p.stat().st_size / 1e6:.1f} МБ)")
    for p in renders():
        print(f"картинка: {p.relative_to(OUT.parent)}")


if __name__ == "__main__":
    main()
