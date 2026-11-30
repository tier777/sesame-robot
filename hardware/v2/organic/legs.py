"""Sesame v3, этап A: подбор длин ног в двойнике.
Растягивает бедро (ось бедра → ось колена) и голень (ось колена → кончик лапы) в геометрии двойника,
гоняет ключевые позы и выбирает самые длинные ноги, которые MG90S держат с запасом.
  python -m organic.legs   → organic/out/legs.md и twin/out_legs_best/"""
from __future__ import annotations

import json
import shutil
from pathlib import Path

import numpy as np
import trimesh

from twin import geometry as G
from twin import params as P

OUT = Path(__file__).parent / "out"
COXA0, TIBIA0 = 37.7, 47.3
COXAS, TIBIAS = (38.0, 44.0, 50.0), (47.0, 55.0, 63.0, 71.0)
STUDY_POSES = ("stand", "walk", "walk_backward", "turn_left", "turn_right", "pushup", "bow", "rest")
KNEES = (4, 5, 6, 7)
FOOT_OF = {v: k for k, v in P.PARENT_HIP.items()}
STAND_LIMIT, WALK_LIMIT, MARGIN_V1 = 40.0, 45.0, 50.0


def coxa(g: dict, hip: str) -> float:
    a, k = np.array(g["joints"][hip]["anchor_mm"]), np.array(g["joints"][FOOT_OF[hip]]["anchor_mm"])
    return float(np.linalg.norm((k - a)[:2]))


def _tip_vec(out_dir: Path, g: dict, foot: str) -> np.ndarray:
    j = g["joints"][foot]
    mesh = trimesh.load(Path(out_dir) / g["links"][f"foot_{foot}"]["visual"])
    a, k = np.array(j["anchor_mm"]), np.array(j["axis"])
    rel = mesh.vertices - a
    rel -= np.outer(rel @ k, k)
    return rel[np.argmax(np.linalg.norm(rel, axis=1))]


def tibia(out_dir: Path, g: dict, foot: str) -> float:
    return float(np.linalg.norm(_tip_vec(out_dir, g, foot)))


def _spec(origin, direction, t0: float, t1: float, delta: float, shift=(0.0, 0.0, 0.0)) -> dict:
    """Растяжение звена (twin.geometry.apply_stretch): вершины с проекцией на direction от t0 до t1 сдвигаются линейно
    от 0 до delta, дальше t1 — на delta целиком; потом всё звено — на shift."""
    return {"origin": np.round(origin, 4).tolist(), "direction": np.round(direction, 6).tolist(), "t0": round(t0, 4),
            "t1": round(t1, 4), "delta": round(delta, 4), "shift": np.round(shift, 4).tolist()}


def stretch_geometry(base: Path, coxa_mm: float, tibia_mm: float, out_dir: Path) -> dict:
    base, out_dir = Path(base), Path(out_dir)
    g = json.loads((base / "geometry.json").read_text())
    (out_dir / "meshes").mkdir(parents=True, exist_ok=True)
    for f in (base / "meshes").glob("*.stl"):
        shutil.copy(f, out_dir / "meshes" / f.name)
    for hip in P.HIPS:
        foot = FOOT_OF[hip]
        ja, jk = g["joints"][hip], g["joints"][foot]
        a, k = np.array(ja["anchor_mm"]), np.array(jk["anchor_mm"])
        u = np.array([*(k - a)[:2], 0.0])
        u /= np.linalg.norm(u)
        dc = coxa_mm - float(np.linalg.norm((k - a)[:2]))
        # голень: тянется часть за сервой колена, вдоль направления на кончик лапы
        tip = _tip_vec(base, g, foot)
        w = tip / np.linalg.norm(tip)
        dt = tibia_mm - float(np.linalg.norm(tip))
        sc = np.array(g["servos"][foot]["case_center_mm"])
        # бедро: тянется перемычка между качалкой бедра и гнездом сервы колена; гнездо едет целиком
        t_pocket = max(float((sc - a) @ u) - max(g["servos"][foot]["case_size_mm"]) / 2 - 1.0, 9.0)
        t_servo = float((sc - k) @ w) + max(g["servos"][foot]["case_size_mm"]) / 2
        specs = {f"femur_{hip}": _spec(a, u, 8.0, t_pocket, dc),
                 f"foot_{foot}": _spec(k, w, t_servo, float(np.linalg.norm(tip)), dt, u * dc)}
        for link, spec in specs.items():
            info = g["links"][link]
            for f in [info["visual"], *info["hulls"]]:
                m = trimesh.load(base / f)
                m.vertices = G.apply_stretch(m.vertices, spec)
                m.export(out_dir / f)
            info["stretch"] = spec          # калибровка растягивает так же детали из STEP
        g["links"][f"femur_{hip}"]["printed_volume_cm3"] *= coxa_mm / COXA0
        g["links"][f"foot_{foot}"]["printed_volume_cm3"] *= tibia_mm / TIBIA0
        jk["anchor_mm"] = (k + u * dc).round(4).tolist()
        g["servos"][foot]["case_center_mm"] = (sc + u * dc).round(4).tolist()
    (out_dir / "geometry.json").write_text(json.dumps(g, indent=1, ensure_ascii=False))
    return g


def choose(rows: list[dict]) -> dict:
    """Самая длинная голень (потом бедро) среди вариантов без падений, перегруза колен, упоров, столкновений
    и с запасом устойчивости в stand не хуже v1."""
    ok = [r for r in rows if not r["fell"] and r["knee_mean_stand_pct"] <= STAND_LIMIT
          and r["knee_mean_walk_pct"] <= WALK_LIMIT and r["stall_s"] == 0 and r["collisions"] == 0
          and r["margin_stand_mm"] >= MARGIN_V1 - 1]
    if not ok:
        return {"coxa": COXA0, "tibia": TIBIA0, "why": "ни один вариант не прошёл — оставлены длины Sesame"}
    best = max(ok, key=lambda r: (r["tibia"], r["coxa"]))
    return {**best, "why": "самая длинная голень, потом бедро, из прошедших все условия"}


def _passes(r: dict) -> bool:
    return (not r["fell"] and r["knee_mean_stand_pct"] <= STAND_LIMIT and r["knee_mean_walk_pct"] <= WALK_LIMIT
            and r["stall_s"] == 0 and r["collisions"] == 0 and r["margin_stand_mm"] >= MARGIN_V1 - 1)


def choose_verified(rows: list[dict], verify) -> dict:
    """Кандидаты быстрого перебора — от самой длинной голени и бедра — проверяются на всех позах (verify(c, t) → список
    упавших поз); берётся первый, у которого не падает ни одна."""
    rejected = []
    for r in sorted((r for r in rows if _passes(r)), key=lambda r: (r["tibia"], r["coxa"]), reverse=True):
        fell = verify(r["coxa"], r["tibia"])
        if not fell:
            return {**r, "why": "самая длинная голень, потом бедро, которая прошла все условия и не падает ни в одной позе",
                    "rejected": rejected}
        rejected.append(((r["coxa"], r["tibia"]), ", ".join(fell)))
    return {"coxa": COXA0, "tibia": TIBIA0, "why": "ни один вариант не прошёл все позы — оставлены длины Sesame",
            "rejected": rejected}


def verify_all_poses(c: float, t: float) -> list[str]:
    """Все 19 поз без видео: какие падают."""
    from twin.simulate import run
    name = f"legs_c{c:.0f}_t{t:.0f}"
    stretch_geometry(P.HERE / "out_v2", c, t, P.HERE / f"out_{name}")
    P.use_variant(name)
    fell = []
    for f in sorted((P.HERE / "traces").glob("*.json")):
        if run(json.loads(f.read_text())).status != "ok":
            fell.append(f.stem)
    P.use_variant("v1")
    print(f"бедро {c:.0f}, голень {t:.0f}: все позы — {'падает: ' + ', '.join(fell) if fell else 'стоит'}")
    return fell


def metrics(stats: dict, logs: dict) -> dict:
    """stats — PoseStats по позам (twin.report.analyze), logs — их логи."""
    walk = [n for n in stats if n.startswith(("walk", "turn"))]
    knee_mean = lambda n: float(np.mean([stats[n].servos[c].torque_mean_pct for c in KNEES]))
    return {
        "fell": any(s.status != "ok" for s in stats.values()),
        "knee_mean_stand_pct": knee_mean("stand"),
        "knee_mean_walk_pct": max(knee_mean(n) for n in walk),
        "stall_s": max(stats[n].servos[c].stall_s for n in ["stand", *walk] for c in KNEES),
        "collisions": sum(len(s.collisions) for s in stats.values()),
        "margin_stand_mm": stats["stand"].margin_typical_mm,
        "height_mm": float(logs["stand"].torso_pos[-1, 2] * 1000),
        "walk_mm_per_cycle": stats["walk"].walk_dx_mm_per_cycle,
    }


def study(poses=STUDY_POSES) -> list[dict]:
    from twin.report import analyze
    from twin.simulate import run
    rows = []
    for c in COXAS:
        for t in TIBIAS:
            name = f"legs_c{c:.0f}_t{t:.0f}"
            stretch_geometry(P.HERE / "out_v2", c, t, P.HERE / f"out_{name}")
            P.use_variant(name)
            stats, logs = {}, {}
            for pose in poses:
                trace = json.loads((P.HERE / "traces" / f"{pose}.json").read_text())
                logs[pose] = run(trace)
                stats[pose] = analyze(logs[pose], walk_cycles=trace["walk_cycles"] if pose.startswith(("walk", "turn")) else None)
            row = {"coxa": c, "tibia": t, **metrics(stats, logs)}
            print(f"бедро {c:.0f}, голень {t:.0f}: колени stand {row['knee_mean_stand_pct']:.0f} %, ходьба "
                  f"{row['knee_mean_walk_pct']:.0f} %, падение {row['fell']}, столкновений {row['collisions']}")
            rows.append(row)
    P.use_variant("v1")
    return rows


def write(rows: list[dict], best: dict) -> Path:
    OUT.mkdir(parents=True, exist_ok=True)
    L = ["# v3: длины ног", "",
         f"Бедро — от оси бедра до оси колена в плане, голень — от оси колена до кончика лапы. Сейчас (Sesame): "
         f"{COXA0} и {TIBIA0} мм. Корпус — v2.1 (батарея внутри). Позы: {', '.join(STUDY_POSES)}.",
         f"Условия: без падений; средний момент колена stand ≤ {STAND_LIMIT:.0f} %, ходьба ≤ {WALK_LIMIT:.0f} % от упора "
         f"0,2 Н·м; в упоре 0 с; без столкновений; запас устойчивости в stand ≥ {MARGIN_V1:.0f} мм.", "",
         "| Бедро, мм | Голень, мм | Колени stand, % | Колени ходьба, % | В упоре, с | Столкн. | Запас stand, мм | Высота корпуса, мм | Шаг, мм/цикл | Падает |",
         "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for r in rows:
        L.append(f"| {r['coxa']:.0f} | {r['tibia']:.0f} | {r['knee_mean_stand_pct']:.0f} | {r['knee_mean_walk_pct']:.0f} | "
                 f"{r['stall_s']:.2f} | {r['collisions']} | {r['margin_stand_mm']:.0f} | {r['height_mm']:.0f} | "
                 f"{(r['walk_mm_per_cycle'] or 0):+.0f} | {'да' if r['fell'] else 'нет'} |")
    L += [""] + [f"- бедро {c[0]:.0f}, голень {c[1]:.0f}: на всех позах падает в {why}" for c, why in best.get("rejected", [])]
    L += ["", f"**Выбрано: бедро {best['coxa']:.0f} мм, голень {best['tibia']:.0f} мм** — {best['why']}."]
    path = OUT / "legs.md"
    path.write_text("\n".join(L) + "\n")
    (OUT / "legs.json").write_text(json.dumps({"rows": rows, "best": best}, indent=1, ensure_ascii=False, default=float))
    return path


def main() -> None:
    saved = OUT / "legs.json"
    rows = json.loads(saved.read_text())["rows"] if saved.exists() else study()   # быстрый перебор уже был — не повторять
    best = choose_verified(rows, verify_all_poses)
    print(f"готово: {write(rows, best)}")
    # ноги v3 — из params_v3: после перебора позы прошивки поправлены под самые длинные 50/71 (organic.poses)
    from organic import params_v3 as V3
    stretch_geometry(P.HERE / "out_v2", V3.COXA_MM, V3.TIBIA_MM, P.HERE / "out_legs_best")


if __name__ == "__main__":
    main()
