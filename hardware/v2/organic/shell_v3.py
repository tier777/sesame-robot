"""Панцирь Sesame v3: обтекаемая сетчатая оболочка над декой каркаса. Сплошные: обод по низу (ложится на деку),
бобышки под 4 самореза снизу, морда с окном экрана и гнездом под плату OLED, задняя рамка выключателя, окно USB-C.
Ячейки мельче у саморезов и морды. Печать — с древовидными поддержками.
  python -m organic.shell_v3  → organic/out/shell_v3.stl"""
from __future__ import annotations

from functools import lru_cache
from pathlib import Path

import numpy as np

from body import sdf as S
from body.interfaces import load
from body.sweep import keep_out
from organic.lattice import drop_islands, keep_main, seeds, voronoi_skin

OUT = Path(__file__).parent / "out"
DECK = 23.0
TOP = 60.0                                  # как у крышки v1 (61): выключатель встаёт над DevKit
HALF_Y = 18.7                               # как у крышки v1: стоит на тех же саморезах
SKIN_T, STRUT_W = 2.6, 2.6
RIM_H = 3.0
OLED_CENTER = (38.6, 0.0, 37.0)            # окно экрана 23×12 в морде
OLED_WIN = (23.0, 12.0)
OLED_BOARD = (27.5, 27.8, 3.4)            # плата 0,96″ (27,3 шир.) с зазором: шире — тонко у передних саморезов
SWITCH_CENTER = (-38.6, 0.0, 49.0)         # KCD1 в вырез 19,2×13,2 на плоской задней стенке
SWITCH_CUT = (19.2, 13.2)
# объём электроники над декой (коробки должны остаться пустыми, вырезаются с зазором 0,8):
# DevKit 55×28 на штырях над MPU с разъёмами серв до ~41, усилитель спереди; зарядка 32×22 у задней стенки
ELECTRONICS = [
    (np.array([-28.0, -14.5, DECK + 0.2]), np.array([30.0, 14.5, 41.5])),
    (np.array([-38.0, -11.5, DECK + 0.2]), np.array([-5.0, 12.5, 33.5])),
    (np.array([-36.0, -8.0, 42.0]), np.array([-14.0, 8.0, 56.0])),      # корпус KCD1 с клеммами за задней стенкой
    (np.array([22.0, -6.0, 45.0]), np.array([33.3, 6.0, 51.5])),       # штырьки или провода OLED за платой (вверху)
]


def _x_range():
    lo, hi = load().frame_mesh.bounds
    return lo[0], hi[0]


def bounds():
    x0, x1 = _x_range()
    return np.array([x0 - 4, -HALF_Y - 4, DECK - 1]), np.array([x1 + 4, HALF_Y + 4, TOP + 4])


def envelope() -> S.Field:
    """Купол над декой: скруглённый короб на весь размер деки, плоская морда спереди под экран и плоская задняя
    стенка под выключатель."""
    x0, x1 = _x_range()
    dome = S.box((x1 - x0, 2 * HALF_Y, (TOP - DECK) * 2), ((x0 + x1) / 2, 0, DECK), r=11.0)
    face = S.box((6.0, 2 * HALF_Y - 4, TOP - DECK - 6), (x1 - 3.0, 0, (DECK + TOP) / 2 - 1), r=3.0)
    back = S.box((6.0, 24.0, TOP - DECK - 4), (x0 + 3.0, 0, (DECK + TOP) / 2 + 0.5), r=3.0)
    return S.difference(S.smooth_union(S.smooth_union(dome, face, 5.0), back, 5.0), S.slab_z(DECK - 30, DECK))


def _load_points():
    pts = [np.array([x, y, DECK + 3]) for x, y in load().cover_screws]
    pts += [np.array(OLED_CENTER), np.array(SWITCH_CENTER), np.array([0.0, 0.0, TOP])]   # макушка — удар при падении
    return np.array(pts, float)


def spacing(p):
    from scipy.spatial import cKDTree
    d = cKDTree(_load_points()).query(p)[0]
    return 7.0 + 9.0 * np.clip((d - 6.0) / 28.0, 0, 1)


@lru_cache(maxsize=1)
def _seeds():
    surf = S.mesh(envelope(), *bounds(), 1.0)
    return seeds(surf, spacing, seed=11)


@lru_cache(maxsize=1)
def shell_field() -> S.Field:
    env = envelope()
    band = lambda p: np.abs(env(p)) - SKIN_T / 2                      # сплошная оболочка
    lattice = voronoi_skin(env, _seeds(), SKIN_T, STRUT_W)
    rim = S.intersection(band, S.slab_z(DECK, DECK + RIM_H))
    x0, x1 = _x_range()
    face = S.intersection(band, S.box((8.0, 2 * HALF_Y, TOP - DECK), (x1 - 2.0, 0, (DECK + TOP) / 2)))
    back = S.intersection(band, S.box((8.0, SWITCH_CUT[0] + 8, SWITCH_CUT[1] + 8), (x0 + 2.0, 0, SWITCH_CENTER[2])))
    bosses = [S.cylinder(3.2, 7.0, (x, y, DECK + 3.5)) for x, y in load().cover_screws]
    solid = S.smooth_union(S.union(lattice, rim, face, back), S.union(*bosses), 2.0)
    # гнездо платы OLED за окном: плата вставляется снизу и прижимается к морде
    xf = x1 - SKIN_T
    board = S.box((OLED_BOARD[2], OLED_BOARD[0], OLED_BOARD[1] + 8), (xf - OLED_BOARD[2] / 2, 0, OLED_CENTER[2] - 4))
    holder = S.difference(S.box((OLED_BOARD[2] + 2.4, OLED_BOARD[0] + 2.4, OLED_BOARD[1]), (xf - OLED_BOARD[2] / 2, 0, OLED_CENTER[2])), board)
    solid = S.smooth_union(solid, holder, 1.0)
    cuts = [
        S.box((10, OLED_WIN[0], OLED_WIN[1]), OLED_CENTER),
        board,
        S.box((10, SWITCH_CUT[0], SWITCH_CUT[1]), SWITCH_CENTER),
        S.box((10, *(lambda w: (w[2] - w[1] + 1.0, w[4] - w[3] + 0.5))(load().cover_usb_window)),
              (x0 + 1, (load().cover_usb_window[1] + load().cover_usb_window[2]) / 2, (load().cover_usb_window[3] + load().cover_usb_window[4]) / 2)),
        S.slab_z(DECK - 30, DECK),
    ]
    cuts += [S.box(hi - lo + 1.6, (lo + hi) / 2, r=0.5) for lo, hi in ELECTRONICS]
    cuts += [S.cylinder(0.85, 9.0, (x, y, DECK + 4)) for x, y in load().cover_screws]   # пилот M2 снизу
    return drop_islands(S.difference(solid, *cuts, keep_out()), *bounds(), 0.5)


def build(out_dir: Path = OUT, step: float = 0.2) -> dict:
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    m = keep_main(S.mesh(shell_field(), *bounds(), step))
    if not m.is_watertight:
        raise ValueError("shell_v3: сетка не замкнута")
    m.export(out_dir / "shell_v3.stl")
    return {"shell": out_dir / "shell_v3.stl", "mesh": m}


if __name__ == "__main__":
    from twin import params as P
    import sys
    v = sys.argv[1] if len(sys.argv) > 1 else "legs_v3"
    P.use_variant(v)
    # legs_best — корпус по растянутым авторским ногам в out/base: его обходят кости бёдер v3 (organic.leg_parts)
    r = build(OUT if v == "legs_v3" else OUT / "base")
    print(f"панцирь v3: {r['mesh'].volume / 1000:.1f} см³ → {r['shell']}")
