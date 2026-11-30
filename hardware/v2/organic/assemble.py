"""Двойник v3: ноги v3 (legs_v3: органические бёдра и лапы 50/71) + каркас, панцирь и крышка отсека v3 вместо корпуса v2.
  python -m organic.assemble  → twin/out_v3/geometry.json (дальше — калибровка и позы: tools/twin.sh v3)"""
from __future__ import annotations

from pathlib import Path

import fast_simplification
import trimesh

OUT = Path(__file__).parent / "out"
# имя детали в звене torso варианта legs_v3 (корпус там ещё v2) → деталь v3
REPLACE = {"frame_v2": "frame_v3", "bay_lid_v2": "bay_lid_v3", "=>[0:1:1:108]": "shell_v3"}
# детали автора, которых в v3 нет на прежних местах: экран и выключатель стоят в панцире по-новому, платы — DevKit
DROP = ("Display_OLED_0.96_128x64 v5:1", "OLED-128x64-0.96 v1:1", "KCD1-B2-3P-On v1:1", "S2 Mini Board_no_hdr v1:2")
TWIN_FACES = 200_000          # двойнику (картинка и выпуклые части) хватает; печатные STL — полные


def slim(m: trimesh.Trimesh, faces: int) -> trimesh.Trimesh:
    if len(m.faces) <= faces:
        return m
    v, f = fast_simplification.simplify(m.vertices, m.faces, target_reduction=1 - faces / len(m.faces))
    return trimesh.Trimesh(v, f)


def twin_parts(out: Path = OUT / "twin_parts") -> dict[str, Path]:
    out.mkdir(parents=True, exist_ok=True)
    res = {}
    for old, new in REPLACE.items():
        dst = out / f"{new}.stl"
        slim(trimesh.load(OUT / f"{new}.stl"), TWIN_FACES).export(dst)
        res[old] = dst
    return res


def build() -> dict:
    from twin import geometry as G
    from twin import params as P
    replace = twin_parts()
    return G.build_variant(P.HERE / "out_legs_v3", replace, P.HERE / "out_v3", drop=DROP)


if __name__ == "__main__":
    g = build()
    print(f"двойник v3: {g['links']['torso']['printed_volume_cm3']:.1f} см³ печатного корпуса → twin/out_v3")
