"""Рама Sesame v2 и крышка отсека: отсек 2×14500 внутри между сервами бёдер, открытые гнёзда серв,
пустая зона хода ног, окна облегчения по топооптимизации, места под зарядку, плату защиты, MPU-6500 и звук.
Оси двойника: X — к мордочке, Y — влево, Z — вверх; 0 по Z — низ нижней крышки v1. Мм.

Пересборка: python -m body.frame_v2  (STL в body/out/)
"""
from __future__ import annotations

from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter, zoom

from body import sdf as S
from body.check import fits
from body.interfaces import load
from body.sweep import keep_out
from body.topopt import wall_density

OUT = Path(__file__).parent / "out"


@dataclass(frozen=True)
class Params:
    # отсек: держатель 58×31×16 с зазором 0,4
    holder: tuple = (58.0, 31.0, 16.0)
    holder_gap: float = 0.4
    bay_floor_z: float = -2.4          # низ держателя = верх крышки отсека
    lid_t: float = 1.6
    wall: float = 1.6
    deck_top: float = 23.0
    deck_t: float = 2.0
    fillet: float = 1.5                # скругления вырезов
    blend_k: float = 3.0               # плавное слияние стенок, гнёзд и деки (органика)
    bones: bool = True                 # раскосы-«кости» под гнёздами серв
    walls: bool = True                 # коробчатые стенки отсека (v3 заменяет их сеткой-оболочкой)
    bone_r: float = 1.4                # ⌀2,8
    servo_gap: float = 0.3
    servo_wall_bottom_z: float = 15.0  # стенки гнезда сервы — до середины корпуса, ниже открыто
    flange: tuple = (32.1, 12.4)       # фланец MG90S
    flange_bottom_z: float = 22.2      # как у v1: сервы на тех же высотах
    pilot: float = 1.7                 # саморез M2 в пластик
    clear: float = 2.3                 # проход M2
    keep_out_margin: float = 1.5
    window_threshold: float = 0.45       # с костями стенки отсека можно облегчить сильнее
    # платы (до замера — с запасом)
    charger: tuple = (32.0, 22.0, 8.0)     # LX-USC-V2 (IP2326), USB-C назад в окно крышки
    bms: tuple = (46.0, 22.0, 5.0)         # плата защиты 2S, лежит на держателе в отсеке
    mpu: tuple = (25.0, 16.0, 3.0)
    amp: tuple = (19.0, 18.0, 3.0)         # MAX98357A
    speaker: tuple = (20.0, 4.5)           # ⌀ × толщина
    mic: tuple = (14.0, 3.0)               # INMP441, ⌀ × толщина
    speaker_z: float = 9.0
    mic_z: float = 9.0
    lid_screws: tuple = ((0.0, 20.0), (0.0, -20.0))

    @property
    def bay_half(self) -> np.ndarray:      # внутренняя полуширина кармана отсека (x, y)
        return np.array([self.holder[0] / 2 + self.holder_gap, self.holder[1] / 2 + self.holder_gap])

    @property
    def bay_outer(self) -> np.ndarray:
        return self.bay_half + self.wall


DEFAULT = Params()


def _wall_windows(p: Params) -> S.Field:
    """Окна в длинных стенках отсека там, где топооптимизация оставила плотность ниже порога."""
    d = gaussian_filter(wall_density(), 1.0)
    length, height = d.shape[1], d.shape[0]
    up = 4                                                     # 0,25 мм
    fine = zoom(d, up, order=1)
    hole = fine < p.window_threshold
    # рамка по краю стенки остаётся сплошной: 2 мм сверху/снизу, 3 мм по торцам
    edge = int(2 * up)
    hole[:edge] = hole[-edge:] = False
    hole[:, :3 * up] = hole[:, -3 * up:] = False
    inside = distance_transform_edt(hole) / up
    outside = distance_transform_edt(~hole) / up
    signed = np.where(hole, -inside, outside)                  # минус — внутри окна
    x0, z0 = -length / 2, p.bay_floor_z
    step = 1 / up
    grid2 = S.from_grid(signed[None].transpose(2, 0, 1), (x0, 0, z0), step)  # оси (x, -, z)
    band = p.bay_outer[1]

    def f(q):
        qq = np.stack([q[:, 0], np.zeros(len(q)), q[:, 2]], 1)
        in_wall = np.abs(np.abs(q[:, 1]) - (band - p.wall / 2)) - p.wall
        return np.maximum(grid2(qq), in_wall)
    return f


def _servo_parts(p: Params):
    v1 = load()
    solids, cuts = [], []
    for s in v1.servos.values():
        lo, hi = s.body_lo - p.servo_gap, s.body_hi + p.servo_gap
        c = (lo + hi) / 2
        out = np.sign(c[1])
        # стенки вокруг корпуса сервы: снаружи и по торцам, от деки до середины высоты
        wl = np.array([lo[0] - p.wall, min(lo[1], hi[1]) - p.wall, p.servo_wall_bottom_z])
        wh = np.array([hi[0] + p.wall, max(lo[1], hi[1]) + p.wall, p.deck_top])
        solids.append(S.box(wh - wl, (wl + wh) / 2, r=0.8))
        cuts.append(S.box(hi - lo + [0, 0, 20], c + [0, 0, 10]))                       # корпус насквозь вверх
        fl = np.array([p.flange[0] + 2 * p.servo_gap, p.flange[1] + 2 * p.servo_gap, 20.0])
        hc = (s.flange_holes[0] + s.flange_holes[1]) / 2                                   # фланец — по его отверстиям
        cuts.append(S.box(fl, (hc[0], hc[1], p.flange_bottom_z + 10)))                    # высота как у v1
        for h in s.flange_holes:
            cuts.append(S.cylinder(p.pilot / 2, 12, (h[0], h[1], p.deck_top - 6)))
        # внутренняя сторона (к отсеку) — без стенки, провод свободно уходит вниз и вбок
        cuts.append(S.box((hi[0] - lo[0], p.wall + 0.5, p.deck_top - p.servo_wall_bottom_z - p.deck_t),
                          (c[0], c[1] - out * ((hi[1] - lo[1]) / 2 + p.wall / 2),
                           (p.servo_wall_bottom_z + p.deck_top - p.deck_t) / 2)))
    return solids, cuts


def _deck(p: Params) -> S.Field:
    """Дека: полоса под крышку во всю длину и выносы под фланцы серв, углы скруглены."""
    z = (p.deck_top - p.deck_t / 2)
    v1 = load()
    lo, hi = v1.frame_mesh.bounds
    body = S.box((hi[0] - lo[0], 37.4, p.deck_t), ((lo[0] + hi[0]) / 2, 0, z), r=0.8)
    tabs = []
    for s in v1.servos.values():
        c = (s.body_lo + s.body_hi) / 2
        tabs.append(S.box((p.flange[0] + 4, 15.6, p.deck_t), (c[0], c[1], z), r=0.8))
    return S.union(body, *tabs)


def bone_segments(p: Params = DEFAULT) -> list[tuple]:
    """Раскосы под гнёздами серв: с обоих концов гнезда от низа наружной стенки наискосок к низу стенки отсека.
    Превращают вынос деки с сервой из консоли в треугольник; наклон ≥ 45°, печатаются без поддержек."""
    if not p.bones:
        return []
    out = []
    for s in load().servos.values():
        lo, hi = s.body_lo - p.servo_gap, s.body_hi + p.servo_gap
        side = np.sign((lo[1] + hi[1]) / 2)
        y_out = side * (max(abs(lo[1]), abs(hi[1])) + p.wall - p.bone_r)
        y_in = side * p.bay_outer[1]
        for x in (lo[0] - p.wall / 2, hi[0] + p.wall / 2):
            out.append(((x, y_out, p.servo_wall_bottom_z + p.bone_r), (x, y_in, p.bay_floor_z + p.bone_r)))
    return out


def sound_seats(p: Params = DEFAULT) -> dict:
    """Гнёзда звука вдоль X: (x сзади, x спереди, z центра). Динамик — вплотную к передней стенке изнутри,
    микрофон — вплотную к задней стенке изнутри."""
    v1 = load()
    fx, rx = v1.frame_mesh.bounds[1][0], v1.frame_mesh.bounds[0][0]
    front_inner = fx - 0.3 - p.wall
    rear_inner = rx + 0.3 + p.wall
    return {"speaker": (front_inner - p.speaker[1] - 0.4, front_inner, p.speaker_z),
            "mic": (rear_inner, rear_inner + p.mic[1] + 0.4, p.mic_z)}


def frame_field(p: Params = DEFAULT, extra: S.Field | None = None) -> S.Field:
    """extra — дополнительная форма (оболочка v3), вливается в раму до вырезов: посадки и зона хода остаются точными."""
    return _frame_cached(p, extra)


@lru_cache(maxsize=4)
def _frame_cached(p: Params, extra: S.Field | None = None) -> S.Field:
    v1 = load()
    deck = _deck(p)
    bo, bi = p.bay_outer, p.bay_half
    zc = (p.bay_floor_z + p.deck_top - p.deck_t) / 2
    zh = p.deck_top - p.deck_t - p.bay_floor_z
    bay_walls = S.difference(S.box((2 * bo[0], 2 * bo[1], zh + 0.5), (0, 0, zc + 0.25), r=0.8),
                             S.box((2 * bi[0], 2 * bi[1], zh + 2), (0, 0, zc)))
    # стенки под звук: передняя с решёткой динамика и задняя с отверстием микрофона, от низа до деки
    fx, rx = v1.frame_mesh.bounds[1][0], v1.frame_mesh.bounds[0][0]
    front = S.box((p.wall, 2 * bo[1], zh + 0.5), (fx - p.wall / 2 - 0.3, 0, zc + 0.25), r=0.6)
    rear = S.box((p.wall, 2 * bo[1], zh + 0.5), (rx + p.wall / 2 + 0.3, 0, zc + 0.25), r=0.6)
    sides = [S.box((fx - rx - 0.6, p.wall, zh + 0.5), (0.5 * (fx + rx), s * (bo[1] - p.wall / 2), zc + 0.25), r=0.6)
             for s in (1, -1)]
    bosses = [S.cylinder(2.6, zh + 0.5, (x, y, zc + 0.25)) for x, y in p.lid_screws]
    seats = sound_seats(p)
    backstops = []
    for name, (dia, _), in (("speaker", p.speaker), ("mic", p.mic)):
        xb, xf, z = seats[name]
        x0, x1 = (xb - 1.5, xb) if name == "speaker" else (xf, xf + 1.5)
        backstops.append(S.box((x1 - x0, dia + 3.0, zh + 0.5), ((x0 + x1) / 2, 0, zc + 0.25), r=0.4))
    servo_solids, servo_cuts = _servo_parts(p)
    bones = [S.capsule(a, b, p.bone_r) for a, b in bone_segments(p)]
    walls = S.union(bay_walls, front, rear, *sides, *bosses, *backstops) if p.walls else \
        S.union(front, rear, *bosses, *backstops)
    cradles = S.union(*servo_solids, *bones) if bones else S.union(*servo_solids)
    shell = S.smooth_union(deck, S.smooth_union(walls, cradles, p.blend_k), p.blend_k)
    if extra is not None:
        shell = S.smooth_union(shell, extra, p.blend_k)
    # плавное слияние приподнимает стык над декой — срезаем всё выше деки: на ней лежит крышка, ею рама ложится на стол
    shell = S.difference(shell, S.slab_z(p.deck_top, p.deck_top + 60))

    cuts = list(servo_cuts)
    pocket_lo, pocket_hi = p.bay_floor_z - 3, p.deck_top - p.deck_t                        # карман отсека до низа деки
    cuts.append(S.box((2 * bi[0], 2 * bi[1], pocket_hi - pocket_lo), (0, 0, (pocket_lo + pocket_hi) / 2)))
    if p.walls:
        cuts.append(_wall_windows(p))
    for x, y in v1.cover_screws:                                                           # саморезы крышки снизу
        cuts.append(S.cylinder(p.clear / 2, 10, (x, y, p.deck_top - 2)))
        lo_z, hi_z = p.bay_floor_z - 5, p.deck_top - p.deck_t                              # колодец под отвёртку
        cuts.append(S.cylinder(2.8, hi_z - lo_z, (x, y, (lo_z + hi_z) / 2)))
    for x, y in p.lid_screws:
        cuts.append(S.cylinder(p.pilot / 2, 12, (x, y, p.bay_floor_z + 5.5)))
    for y in (8.0, -8.0):                                                                  # провода из отсека на деку
        cuts.append(S.cylinder(3.0, 6, (-24.0, y, p.deck_top - 1)))
    # динамик и микрофон: гнездо вплотную к стенке (решётка / отверстие напротив), сзади упор; вставляются снизу,
    # снизу их держит крышка отсека
    seats = sound_seats(p)
    for name, (dia, t), side in (("speaker", p.speaker, 1), ("mic", p.mic, -1)):
        xb, xf, z = seats[name]
        r = dia / 2 + 0.3
        cuts.append(S.cylinder(r, xf - xb, ((xb + xf) / 2, 0, z), axis="x"))
        cuts.append(S.box((xf - xb, 2 * r, z - p.bay_floor_z + 5), ((xb + xf) / 2, 0, (z + p.bay_floor_z - 5) / 2)))
    xb, xf, z = seats["speaker"]
    for gy in np.arange(-6, 6.1, 3.0):
        for gz in np.arange(-6, 6.1, 3.0):
            if gy * gy + gz * gz <= 49:
                cuts.append(S.cylinder(0.75, 6, (xf + p.wall / 2, gy, z + gz), axis="x"))
    xb, xf, z = seats["mic"]
    cuts.append(S.cylinder(1.0, 6, (xb - p.wall / 2, 0, z), axis="x"))
    for name in ("speaker", "mic"):                                                         # провод из-за упора
        xb, xf, z = seats[name]
        back = xb - 0.6 if name == "speaker" else xf + 0.6
        cuts.append(S.box((1.4, 4.0, 10.0), (back, 0, z)))
    # прорези под стяжки на деке: зарядка у задней стенки, MPU-6500 по центру, усилитель и макетка спереди
    w = v1.cover_usb_window
    cy = (w[1] + w[2]) / 2
    for sx in (-30.0, -14.0, 0.0, 10.0, 24.0):
        for sy in (cy + p.charger[1] / 2 + 1.5, cy - p.charger[1] / 2 - 1.5):
            cuts.append(S.box((3.2, 1.6, 6), (sx, sy, p.deck_top - 1)))
    frame = S.difference(shell, *cuts, keep_out(margin=p.keep_out_margin))
    return frame


def lid_field(p: Params = DEFAULT) -> S.Field:
    v1 = load()
    fx, rx = v1.frame_mesh.bounds[1][0], v1.frame_mesh.bounds[0][0]
    z = p.bay_floor_z - p.lid_t / 2
    plate = S.box((fx - rx - 1.0, 2 * p.bay_outer[1], p.lid_t), ((fx + rx) / 2, 0, z), r=0.8)
    ears = [S.cylinder(3.0, p.lid_t, (x, y, z)) for x, y in p.lid_screws]
    holes = [S.cylinder(p.clear / 2, 4, (x, y, z)) for x, y in p.lid_screws]
    return S.difference(S.union(plate, *ears), *holes)


FACES = {"frame_v2": 400_000, "bay_lid_v2": 60_000}     # иначе STL на сотню мегабайт: слайсеру и git тяжело


def slim(m, faces: int):
    """Проредить сетку до faces треугольников так, чтобы она осталась замкнутой. Если прореживание рвёт сетку,
    пробуется помягче (×1,5, ×2,25); не вышло — возвращается исходная сетка (тяжелее, но целая)."""
    import trimesh
    if len(m.faces) <= faces:
        return m
    for target in (faces, int(faces * 1.5), int(faces * 2.25)):
        if target >= len(m.faces):
            break
        s = m.simplify_quadric_decimation(face_count=target)
        s.merge_vertices()
        s.update_faces(s.nondegenerate_faces())
        s.remove_unreferenced_vertices()
        trimesh.repair.fill_holes(s)
        if s.is_watertight and abs(s.volume - m.volume) < 0.005 * abs(m.volume):
            return s
    print(f"сетка не прореживается без дыр — оставляю полную ({len(m.faces)} треугольников)")
    return m


def build(out_dir: Path = OUT, step: float = 0.15, p: Params = DEFAULT) -> dict:
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    problems = fits(frame_field(p), lid_field(p), p)
    if problems:
        raise ValueError("рама v2 не собирается:\n- " + "\n- ".join(problems))
    v1 = load()
    lo, hi = v1.frame_mesh.bounds
    bottom = p.bay_floor_z - p.lid_t - 2
    frame = S.mesh(frame_field(p), [lo[0] - 3, lo[1] - 3, bottom], hi + [3, 3, 3], step)
    lid = S.mesh(lid_field(p), [lo[0] - 3, lo[1] - 3, bottom], [hi[0] + 3, hi[1] + 3, p.bay_floor_z + 2], step)
    frame, lid = slim(frame, FACES["frame_v2"]), slim(lid, FACES["bay_lid_v2"])
    for name, m in (("frame_v2", frame), ("bay_lid_v2", lid)):
        if not m.is_watertight:
            raise ValueError(f"{name}: сетка не замкнута")
        m.export(out_dir / f"{name}.stl")
    return {"frame": out_dir / "frame_v2.stl", "lid": out_dir / "bay_lid_v2.stl", "meshes": (frame, lid)}


if __name__ == "__main__":
    r = build()
    f, l = r["meshes"]
    print(f"рама v2: {f.volume / 1000:.1f} см³, крышка отсека: {l.volume / 1000:.1f} см³ → {r['frame'].parent}")
