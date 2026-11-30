"""Прочность рамы: v1 (рама + нижняя крышка автора) против v2 в одних и тех же нагрузках.
  python -m body.strength  → body/out/strength.md и карты напряжений"""
from __future__ import annotations

from pathlib import Path

import numpy as np

from body.fea import Result, solve
from body.interfaces import load

OUT = Path(__file__).parent / "out"
H = 0.8
G3 = 9.81 * 3 / 1000            # Н на грамм при перегрузке 3 g


def voxels_from_field(field, lo, hi, h: float = H):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    n = np.ceil((hi - lo) / h).astype(int)
    c = [lo[i] + (np.arange(n[i]) + 0.5) * h for i in range(3)]
    g = np.stack(np.meshgrid(*c, indexing="ij"), -1).reshape(-1, 3)
    return (field(g) < 0).reshape(n), lo


def voxels_from_meshes(meshes, h: float = H):
    lo = np.min([m.bounds[0] for m in meshes], axis=0) - h
    hi = np.max([m.bounds[1] for m in meshes], axis=0) + h
    n = np.ceil((hi - lo) / h).astype(int)
    solid = np.zeros(n, bool)
    for m in meshes:
        v = m.voxelized(h).fill()
        idx = np.floor((v.points - lo) / h).astype(int)
        ok = ((idx >= 0) & (idx < n)).all(axis=1)
        solid[tuple(idx[ok].T)] = True
    return solid, lo


def cases(battery_points) -> dict:
    """Нагрузки и опоры. battery_points — где отсек с банками опирается на раму (у v1 и v2 по-разному)."""
    v1 = load()
    holes = {hip: [np.array([h[0], h[1], 22.6]) for h in s.flange_holes] for hip, s in v1.servos.items()}
    ball = lambda p, r=2.6: ("ball", tuple(p), r)
    screws = [np.array([x, y, 22.5]) for x, y in v1.cover_screws]
    stance = {
        "supports": [ball(p) for hip in ("R1", "L2") for p in holes[hip]],
        "loads": [(*ball(p, 3.0), (0, 0, -50 * G3 / len(battery_points))) for p in battery_points]
        + [(*ball(p, 3.0), (0, 0, -40 * G3 / 4)) for p in screws]
        + [(*ball(p), (0, 0, -30 * G3 / 2)) for hip in ("R2", "L1") for p in holes[hip]],
    }
    drop = {
        "supports": [ball(p) for hip in holes for p in holes[hip]],
        "loads": [(*ball(p, 3.0), (0, -20.0 / 4, 0)) for p in screws],
    }
    return {"стойка на двух ногах ×3 g": stance, "падение на бок, 20 Н": drop}


def largest_component(solid: np.ndarray) -> tuple[np.ndarray, int]:
    """Оставить самую большую связную часть: отдельно висящие кусочки делают задачу вырожденной."""
    from scipy.ndimage import label
    lab, n = label(solid)
    if n <= 1:
        return solid, 0
    sizes = np.bincount(lab.ravel())[1:]
    keep = lab == (np.argmax(sizes) + 1)
    return keep, int(solid.sum() - keep.sum())


def analyze(solid, origin, battery_points, h: float = H) -> dict[str, Result]:
    solid, dropped = largest_component(solid)
    if dropped:
        print(f"отброшено {dropped} вокселов, не связанных с рамой")
    return {name: solve(solid, origin, h, c["supports"], c["loads"]) for name, c in cases(battery_points).items()}


def v1_solid():
    from twin import geometry as G
    from twin import params as P
    g = P.geometry()
    rot, origin = np.array(g["frame"]["cad_to_twin"]), np.array(g["frame"]["origin_mm"])
    parts = [G._to_twin(p.mesh, rot, origin) for p in G.read_parts(P.STEP) if p.name == "Internal-Frame:1"]
    return voxels_from_meshes(parts)


V1_BATTERY = [(-31.0, 0.0, 9.0), (29.2, 0.0, 9.0)]          # бобышки саморезов нижней крышки v1 в раме
V2_BATTERY = [(0.0, 20.0, 0.0), (0.0, -20.0, 0.0)]          # бобышки саморезов крышки отсека v2


def stress_map(res: Result, path: Path, title: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    c, vm = res.elem_centers, res.von_mises
    lim = np.percentile(vm, 99)
    for a, (i, j, lab) in zip(ax, ((0, 1, "сверху (x, y)"), (0, 2, "сбоку (x, z)"))):
        order = np.argsort(vm)                                  # сверху видно самое нагруженное
        s = a.scatter(c[order, i], c[order, j], c=vm[order], s=2, cmap="inferno", vmin=0, vmax=lim)
        a.set_aspect("equal"); a.set_title(lab)
    fig.colorbar(s, ax=ax, label="напряжение по Мизесу, МПа")
    fig.suptitle(title)
    fig.savefig(path, dpi=110); plt.close(fig)


def main() -> None:
    from body import frame_v2 as F
    lo, hi = load().frame_mesh.bounds
    box = ([lo[0] - 2, lo[1] - 2, -5], [hi[0] + 2, hi[1] + 2, 24])
    variants = {"v1 (рама автора)": (v1_solid(), V1_BATTERY),
                "v2 (коробчатая)": (voxels_from_field(F.frame_field(F.Params(bones=False, blend_k=1.5, window_threshold=0.3)), *box), V2_BATTERY),
                "v2.1 (органическая)": (voxels_from_field(F.frame_field(), *box), V2_BATTERY)}
    rows, results = [], {}
    for name, ((solid, origin), battery) in variants.items():
        res = analyze(solid, origin, battery)
        results[name] = res
        vol = largest_component(solid)[0].sum() * H ** 3 / 1000
        for case, r in res.items():
            rows.append(f"| {name} | {vol:.1f} | {case} | {r.max_disp:.3f} | {r.vm99:.2f} | {r.von_mises.max():.2f} |")
    for case, r in results["v2.1 (органическая)"].items():
        stress_map(r, OUT / f"stress_v21_{'stance' if 'стойка' in case else 'drop'}.png", f"v2.1: {case}")
    text = ["# Прочность рамы", "",
            f"Линейная упругость на вокселах {H} мм, PETG E = 2000 МПа, ν = 0,38. Только рама: крышки и саморезы не считаются.",
            "Стойка: опоры — фланцы серв R1 и L2; ×3 g: отсек 50 г, электроника и верхняя крышка 40 г, поднятые ноги 2×30 г.",
            "Падение: 20 Н вбок по саморезам верхней крышки, опоры — фланцы всех серв.", "",
            "| Рама | Пластик, см³ | Случай | Перемещение макс., мм | Напряжение 99 %, МПа | Напряжение макс., МПа |",
            "| --- | --- | --- | --- | --- | --- |", *rows, "",
            "Предел текучести PETG около 50 МПа. Карты v2.1: `stress_v21_stance.png`, `stress_v21_drop.png`."]
    (OUT / "strength.md").write_text("\n".join(text) + "\n")
    print(f"готово: {OUT / 'strength.md'}")


if __name__ == "__main__":
    main()
