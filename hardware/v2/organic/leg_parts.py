"""Sesame v3: органические бедро и лапа (ноги 50/71). Строятся для задней правой ноги (R2 — бедро, R4 — колено) в
координатах двойника варианта legs_best; остальные ноги — зеркала, как у автора.
  python -m organic.leg_parts  → organic/out/femur_v3_<нога>.stl, foot_v3_<нога>.stl"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np
import trimesh

from twin import params as P

OUT = Path(__file__).parent / "out"
HIP, KNEE = "R2", "R4"


@dataclass
class Iface:
    hip_anchor: np.ndarray
    hip_axis: np.ndarray
    knee_anchor: np.ndarray
    knee_axis: np.ndarray
    tip: np.ndarray                 # кончик лапы в позе сборки (stand)
    femur_old: trimesh.Trimesh      # авторские детали, растянутые как в legs_best
    foot_old: trimesh.Trimesh
    hip_horn: trimesh.Trimesh
    knee_horn: trimesh.Trimesh
    femur_screws: list             # винты качалок, которые держат бедро (2 у бедра, 1 у колена)
    foot_screws: list              # центральный винт качалки колена и 2 винта фланцев сервы
    servo: trimesh.Trimesh          # серва колена (корпус с валом)
    hip_servo: trimesh.Trimesh      # серва бедра (в корпусе)


@lru_cache(maxsize=1)
def interfaces() -> Iface:
    from twin import geometry as G
    from organic.legs import _tip_vec
    g = P.geometry()
    rot, origin = np.array(g["frame"]["cad_to_twin"]), np.array(g["frame"]["origin_mm"])
    links = {"femur": g["links"][f"femur_{HIP}"], "foot": g["links"][f"foot_{KNEE}"]}
    by = {"femur": {}, "foot": {}}
    hip_servos = []
    for p in G.read_parts(P.STEP):
        if p.name in g["links"]["torso"]["parts"] and "SG90" in p.name and not p.name.endswith("::horn"):
            hip_servos.append(G._to_twin(p.mesh, rot, origin))
        for k, info in links.items():
            if p.name in info["parts"]:
                m = G._to_twin(p.mesh, rot, origin)
                if "stretch" in info and ("femur" in p.name or "foot-joint" in p.name):
                    m.vertices = G.apply_stretch(m.vertices, info["stretch"])
                elif "stretch" in info:          # метизы не тянутся: едут целиком с ближайшим концом звена
                    c = m.bounds.mean(0)
                    m.apply_translation(G.apply_stretch(c[None], info["stretch"])[0] - c)
                by[k][p.name] = m
    pick = lambda k, s: [m for n, m in sorted(by[k].items()) if s in n]
    jh, jk = g["joints"][HIP], g["joints"][KNEE]
    knee = np.array(jk["anchor_mm"])
    hip_horn = [m for n, m in by["femur"].items() if n.endswith("::horn") and m.bounds[0][2] > 30][0]
    knee_horn = [m for n, m in by["femur"].items() if n.endswith("::horn") and m.bounds[0][2] <= 30][0]
    return Iface(
        hip_anchor=np.array(jh["anchor_mm"]), hip_axis=np.array(jh["axis"], float),
        knee_anchor=knee, knee_axis=np.array(jk["axis"], float),
        tip=knee + _tip_vec(P.OUT, g, KNEE),
        femur_old=pick("femur", "femur")[0], foot_old=pick("foot", "foot-joint")[0],
        hip_horn=hip_horn, knee_horn=knee_horn,
        femur_screws=pick("femur", "Screw"), foot_screws=pick("foot", "Screw"),
        servo=[m for n, m in by["foot"].items() if "SG90" in n][0],
        hip_servo=min(hip_servos, key=lambda m: np.linalg.norm(m.bounds.mean(0)[:2] - np.array(jh["anchor_mm"])[:2])))


STEP = 0.5                      # сетка зон хода и поиска пути, мм


def _rotate(pts: np.ndarray, anchor, axis, ang: float) -> np.ndarray:
    a, k = np.asarray(anchor, float), np.asarray(axis, float)
    p = pts - a
    c, s = np.cos(ang), np.sin(ang)
    return p * c + np.cross(k, p) * s + np.outer(p @ k, k) * (1 - c) + a


def _points(meshes, n: int = 30000) -> np.ndarray:
    m = trimesh.util.concatenate(list(meshes))
    pts, _ = trimesh.sample.sample_surface_even(m, n, seed=3)
    return np.vstack([pts, m.vertices[:: max(1, len(m.vertices) // n)]])


def _swept_field(pts: np.ndarray, anchor, axis, angles, lo, hi, step: float = STEP):
    """Поле расстояния до следа точек, повёрнутых вокруг оси на углы angles: минус — нигде, 0 — на следе."""
    from scipy.ndimage import distance_transform_edt
    from body.sdf import from_grid
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    shape = np.ceil((hi - lo) / step).astype(int) + 1
    occ = np.zeros(shape, bool)
    for ang in angles:
        idx = np.round((_rotate(pts, anchor, axis, ang) - lo) / step).astype(int)
        ok = ((idx >= 0) & (idx < shape)).all(axis=1)
        occ[tuple(idx[ok].T)] = True
    return from_grid(distance_transform_edt(~occ) * step, lo, step)


def _fw_range(joint: str, pad: int = 6) -> tuple[int, int]:
    """Углы прошивки, которые сустав получает во всех позах (по записям), с запасом pad."""
    from body.sweep import TRACES, _states
    a = [s[P.CHANNEL[joint]] for s in _states(TRACES)]
    return max(0, min(a) - pad), min(180, max(a) + pad)


MID_GAP = 1.0                   # половина зазора между передним и задним бедром одной стороны


def mirror_angles() -> list[float]:
    """Повороты заднего бедра от позы сборки (рад, в системе R2), при которых переднее бедро в какой-то позе стоит
    зеркально (например, обе ноги вбок): тогда бёдра — зеркала через x = 0 и не встретятся, если кости не заходят за
    середину. Левая сторона — зеркало правой через y = 0: её поворот в системе R2 — с обратным знаком."""
    from body.sweep import TRACES, _states
    rel = lambda j, fw: P.fw_to_rad(j, fw) - P.fw_to_rad(j, P.CAD_POSE_FW[j])
    out = set()
    for front, rear, sign in (("R1", "R2", 1), ("L1", "L2", -1)):
        for s in _states(TRACES):
            r = rel(rear, s[P.CHANNEL[rear]])
            if abs(rel(front, s[P.CHANNEL[front]]) + r) < np.radians(4):
                out.add(round(sign * r, 4))
    return sorted(out)


def midplane_clear(pts: np.ndarray) -> np.ndarray:
    """Расстояние до плоскости x = 0 (в сторону своей ноги) при поворотах из mirror_angles, минус MID_GAP."""
    I = interfaces()
    side = np.sign(I.hip_anchor[0])
    worst = np.full(len(pts), np.inf)
    for ang in mirror_angles():
        worst = np.minimum(worst, side * _rotate(pts, I.hip_anchor, I.hip_axis, ang)[:, 0])
    return worst - MID_GAP


def femur_region():
    I = interfaces()
    return I.femur_old.bounds[0] - 8, I.femur_old.bounds[1] + 8


@lru_cache(maxsize=1)
def foot_sweep():
    """Где бывает лапа с сервой колена (в системе бедра) при всех углах колена 0–180°."""
    I = interfaces()
    pts = _points([I.foot_old, I.servo, *I.foot_screws])
    rel = lambda fw: P.fw_to_rad(KNEE, fw) - P.fw_to_rad(KNEE, P.CAD_POSE_FW[KNEE])
    return _swept_field(pts, I.knee_anchor, I.knee_axis, [rel(fw) for fw in range(0, 181, 2)], *femur_region())


@lru_cache(maxsize=1)
def torso_sweep():
    """Где бывает корпус (каркас, панцирь, серва бедра) в системе бедра при углах бедра из всех поз."""
    from body.interfaces import load
    I = interfaces()
    # корпус по авторским ногам (out/base), а не прошлая сборка: иначе бедро зависело бы от предыдущего прогона
    body = [trimesh.load(OUT / "base" / f"{n}.stl") for n in ("frame_v3", "shell_v3")]
    hip_servo = [s.case for j, s in load().servos.items() if j == HIP]
    pts = np.vstack([_points(body, 200000), _points(hip_servo, 20000)])
    lo, hi = femur_region()
    pts = pts[(np.linalg.norm(pts[:, :2] - I.hip_anchor[:2], axis=1) < np.linalg.norm(hi[:2] - lo[:2]) + 10)]
    f0, f1 = _fw_range(HIP)
    rel = lambda fw: -(P.fw_to_rad(HIP, fw) - P.fw_to_rad(HIP, P.CAD_POSE_FW[HIP]))
    return _swept_field(pts, I.hip_anchor, I.hip_axis, [rel(fw) for fw in range(f0, f1 + 1, 2)], lo, hi)


HORN_GAP, SCREW_GAP, SERVO_GAP = 0.2, 0.15, 0.3
PAD_T, PAD_R = 2.4, 6.2         # пластик над качалкой и вокруг неё
KNEE_PAD_T = 3.6                # у колена толще: сюда приходит момент от длинной голени
BONE_R = 3.4                    # кость ⌀6,8 (тоньше — бедро слабее авторского при ударе вбок)
BONE_CLEAR = 1.0                # зазор кости до зон хода лапы и корпуса


def mesh_field(m: trimesh.Trimesh, pitch: float = 0.1, pad: float = 3.0, close: float = 0.0):
    """Знаковое расстояние до замкнутой сетки по вокселам: минус — внутри. close > 0 — заделать впадины мельче close
    (гравировку) и сгладить ступеньки вокселов."""
    from scipy.ndimage import distance_transform_edt, gaussian_filter
    from body.sdf import from_grid
    lo = m.bounds[0] - pad
    shape = np.ceil((m.bounds[1] + pad - lo) / pitch).astype(int) + 1
    occ = np.zeros(shape, bool)
    idx = np.round((m.voxelized(pitch).fill().points - lo) / pitch).astype(int)
    occ[tuple(idx.T)] = True
    sd = lambda o: distance_transform_edt(~o) * pitch - distance_transform_edt(o) * pitch
    d = sd(occ)
    if close > 0:
        d = sd(sd(d < close) < -close)                      # раздуть, потом сжать: впадины заросли
        d = gaussian_filter(d, 1.5)
    far = pad
    f = from_grid(d, lo, pitch)
    hi = lo + (shape - 1) * pitch

    def g(p):                    # вне сетки вокселов — просто далеко
        inside = ((p >= lo) & (p <= hi)).all(axis=1)
        out = np.full(len(p), far)
        out[inside] = f(p[inside])
        return out
    return g


def plate(p0, p1, normal, t0: float, t1: float, r: float, rr: float = 1.2):
    """Скруглённая пластина: в плане — капсула вокруг отрезка p0–p1 радиуса r, по нормали — от t0 до t1 (от p0);
    кромки скруглены радиусом rr."""
    p0, p1, n = (np.asarray(v, float) for v in (p0, p1, normal))
    n = n / np.linalg.norm(n)
    d = p1 - p0
    d = d - (d @ n) * n
    L2 = max(d @ d, 1e-9)

    def f(p):
        rel = p - p0
        t = rel @ n
        q = rel - np.outer(t, n)
        s = np.clip(q @ d / L2, 0, 1)
        d2 = np.linalg.norm(q - np.outer(s, d), axis=1) - r + rr
        dz = np.abs(t - (t0 + t1) / 2) - (t1 - t0) / 2 + rr
        return np.minimum(np.maximum(d2, dz), 0) + np.hypot(np.maximum(d2, 0), np.maximum(dz, 0)) - rr
    return f


def tube(points: np.ndarray, radius) -> "Field":
    """Кость вдоль ломаной: расстояние до плотно расставленных точек минус радиус (радиус — число или по точкам)."""
    from scipy.spatial import cKDTree
    pts = [points[0]]
    for a, b in zip(points[:-1], points[1:]):
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / 0.25)))
        pts += [a + (b - a) * t for t in np.linspace(0, 1, n + 1)[1:]]
    pts = np.array(pts)
    r = np.interp(np.linspace(0, 1, len(pts)), np.linspace(0, 1, len(points)), np.broadcast_to(radius, len(points)))
    tree = cKDTree(pts)

    def f(p):
        d, i = tree.query(p, k=4)
        return np.min(d - r[i], axis=1)
    return f


def _frame():
    """Оси ноги: a — ось колена (от лапы к бедру), b — в плане поперёк, z — вверх; начало — ось колена."""
    I = interfaces()
    a = I.knee_axis
    b = np.cross([0, 0, 1.0], a)
    return I.knee_anchor, a, b, np.array([0, 0, 1.0])


def _horn_end(horn, anchor, axis) -> np.ndarray:
    """Центр конца плеча качалки: самая дальняя от оси точка, на 3 мм ближе к оси (полуширина плеча)."""
    rel = horn.vertices - anchor
    rad = rel - np.outer(rel @ axis, axis)
    i = np.argmax(np.linalg.norm(rad, axis=1))
    d = rad[i] / np.linalg.norm(rad[i])
    return anchor + d * (np.linalg.norm(rad[i]) - 3.0)


@lru_cache(maxsize=1)
def femur_pads():
    """Узлы бедра: пластина над качалкой бедра (гнездо открыто вниз) и пластина у качалки колена (открыта к серве)."""
    from body import sdf as S
    I = interfaces()
    k, a, b, z = _frame()
    hub_h = I.hip_anchor
    fix_h = [s for s in I.femur_screws if s.bounds.mean(0)[2] > I.hip_anchor[2]]
    fix_h = max(fix_h, key=lambda s: np.linalg.norm(s.bounds.mean(0)[:2] - hub_h[:2])).bounds.mean(0)
    zb, zt = I.hip_horn.bounds[0][2], I.hip_horn.bounds[1][2]
    # пластина — от оси до конца качалки (за конец качалки — ещё стенка), над качалкой PAD_T
    end_h = _horn_end(I.hip_horn, hub_h, I.hip_axis)
    hip = plate(hub_h, end_h, [0, 0, 1], zb - hub_h[2], zt + PAD_T - hub_h[2], PAD_R)
    ah = (I.knee_horn.vertices - k) @ a
    knee = plate(k, _horn_end(I.knee_horn, k, a), a, ah.min(), ah.max() + KNEE_PAD_T, PAD_R)
    return hip, knee


@lru_cache(maxsize=1)
def femur_cuts():
    """Пустоты бедра: качалки (+0,2), винты (+0,15) с доступом отвёртки, центральный винт колена."""
    from body import sdf as S
    I = interfaces()
    k, a, b, z = _frame()
    # качалка входит в гнездо со стороны сервы: её след на 6 мм в ту сторону тоже пустой
    def channel(horn, toward):
        f = mesh_field(horn)
        steps = np.arange(0.0, 6.01, 0.4)
        return lambda p: np.min([f(p - toward * t) for t in steps], axis=0) - HORN_GAP
    cuts = [channel(I.hip_horn, -I.hip_axis), channel(I.knee_horn, -a)]
    # центральный винт качалки колена едет с лапой, но вкручивается через бедро: место под головку и отвёртку
    knee_screw = min(I.foot_screws, key=lambda s: np.linalg.norm(s.bounds.mean(0) - k))
    for s in I.femur_screws + [knee_screw]:
        cuts.append(lambda p, f=mesh_field(s, 0.1): f(p) - SCREW_GAP)
    # шлицевое отверстие в ступице качалки — под вал сервы: пластик туда не заходит
    for anchor, axis, horn in ((I.hip_anchor, I.hip_axis, I.hip_horn), (k, a, I.knee_horn)):
        t = (horn.vertices - anchor) @ axis
        cuts.append(plate(anchor, anchor, axis, t.min() - 3.0, t.max(), 3.0, 0.0))
    c = knee_screw.bounds.mean(0)
    cuts.append(plate(c - a * 2.5, c - a * 2.5, a, 0.0, 15.0, 2.6, 0.0))
    # отвёртка ко всем винтам качалок — снаружи, вдоль оси винта
    for s in I.femur_screws:
        sc, out, top = screw_head(s)
        cuts.append(plate(sc, sc, out, top, top + 15.0, 2.4, 0.0))
    # 2: верх корпуса сервы (бобышка вала до r ≈ 8,4) — под пластинами зазор 0,3, пластина не трёт серву
    for anchor, axis, horn in ((I.hip_anchor, I.hip_axis, I.hip_horn), (k, a, I.knee_horn)):
        t = (horn.vertices - anchor) @ axis
        cuts.append(plate(anchor, anchor, axis, t.min() - 3.0, t.min() + 0.3, 9.0, 0.0))
    return cuts


def screw_head(s: trimesh.Trimesh):
    """Винт качалки в бедре: центр, направление головки (наружу) и где кончается головка (от центра)."""
    I = interfaces()
    sc = s.bounds.mean(0)
    out = np.array([0, 0, 1.0]) if sc[2] > I.hip_anchor[2] else I.knee_axis
    return sc, out, float(((s.vertices - sc) @ out).max())


def _grid(lo, hi, step=STEP):
    ax = [np.arange(lo[i], hi[i] + step / 2, step) for i in range(3)]
    shape = tuple(len(x) for x in ax)
    return np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 3), shape


def _smooth(path: np.ndarray, passes: int = 30) -> np.ndarray:
    p = path.copy()
    for _ in range(passes):
        p[1:-1] = 0.25 * p[:-2] + 0.5 * p[1:-1] + 0.25 * p[2:]
    return p


def _route(cost: np.ndarray, starts, ends) -> np.ndarray:
    from skimage.graph import MCP_Geometric
    mcp = MCP_Geometric(cost)
    acc, _ = mcp.find_costs(starts, ends)
    end = min(ends, key=lambda e: acc[e])
    return np.array(mcp.traceback(end))


@lru_cache(maxsize=1)
def femur_bones() -> list[np.ndarray]:
    """Две кости от пластины бедра к пластине колена — кратчайшие пути в свободном месте (вне хода лапы и корпуса),
    вторая отталкивается от первой: получается развилка с окном между ветвями."""
    from scipy.spatial import cKDTree
    I = interfaces()
    lo, hi = femur_region()
    pts, shape = _grid(lo, hi)
    hip, knee = femur_pads()
    clear = np.minimum(np.minimum(foot_sweep()(pts), torso_sweep()(pts)), midplane_clear(pts))
    in_hip, in_knee = hip(pts) < -0.5, knee(pts) < -0.5
    top = I.hip_horn.bounds[1][2] + PAD_T - BONE_R          # кости не выше пластины бедра
    ok = ((clear > BONE_R + BONE_CLEAR) | in_hip | in_knee) & (pts[:, 2] <= top)
    base = np.where(ok, 1.0 + 6.0 * np.exp(-np.maximum(clear - BONE_R - BONE_CLEAR, 0) / 1.5), np.inf)
    idx = lambda m: [tuple(i) for i in np.argwhere(m.reshape(shape))]
    # концы ветвей на пластине бедра: у оси бедра и у винта фиксации качалки
    far = np.linalg.norm(pts[:, :2] - I.hip_anchor[:2], axis=1)
    hub_end = in_hip & (far < 5.0)
    tail_end = in_hip & (far > far[in_hip].max() - 5.0)
    paths = []
    cost = base.copy()
    for start in (tail_end, hub_end):
        r = _route(cost.reshape(shape), idx(start), idx(in_knee))
        path = lo + r * STEP
        paths.append(_smooth(path))
        d = cKDTree(path).query(pts)[0]
        cost = np.where(np.isfinite(cost), cost + 25.0 * np.exp(-d / 3.0), cost)
    return paths


@lru_cache(maxsize=1)
def femur_field():
    from body import sdf as S
    hip, knee = femur_pads()
    bones = [tube(p, BONE_R) for p in femur_bones()]
    solid = S.smooth_union(S.union(hip, knee), S.union(*bones), 3.0)
    I = interfaces()
    roof = I.hip_horn.bounds[1][2] + PAD_T                   # ничего выше пластины бедра: ею бедро лежит на столе
    from organic.lattice import drop_islands
    return drop_islands(S.difference(S.intersection(solid, lambda p: p[:, 2] - roof), *femur_cuts()),
                        *femur_region(), 0.25)


HEEL_R = 4.0                    # «пятка» ⌀8 на кончике
SHIN_R = (3.6, 2.6)             # кости голени: у обоймы → у пятки
CRADLE_BELOW = 27.0             # обойма сервы — авторская, до 27 мм ниже оси колена


def _to_world(a_, b_, z_):
    k, a, b, z = _frame()
    return k + a * a_ + b * b_ + z * z_


def foot_tip() -> np.ndarray:
    """Настоящий кончик лапы (самая дальняя от оси колена точка растянутой лапы), мир."""
    I = interfaces()
    k, a, b, z = _frame()
    rel = I.foot_old.vertices - k
    rad = np.linalg.norm(rel - np.outer(rel @ a, a), axis=1)
    return I.foot_old.vertices[np.argmax(rad)]


def _bezier(p0, p1, p2, n: int = 24) -> np.ndarray:
    t = np.linspace(0, 1, n)[:, None]
    return (1 - t) ** 2 * p0 + 2 * (1 - t) * t * p1 + t ** 2 * p2


def shin_bones() -> list[np.ndarray]:
    """Две изогнутые кости от низа обоймы к пятке и косая перемычка между ними."""
    k, a, b, z = _frame()
    tip = foot_tip()
    t = tip - k
    ta, tb, tz = t @ a, t @ b, t @ z
    hz = tz + HEEL_R                                         # центр пятки — на радиус выше кончика
    am = -16.0
    left = _bezier(_to_world(am, -6.0, -CRADLE_BELOW + 4), _to_world(am, -8.5, (-CRADLE_BELOW + hz) / 2),
                   _to_world(ta, tb, hz))
    right = _bezier(_to_world(am, 6.5, -CRADLE_BELOW + 4), _to_world(am, 10.5, (-CRADLE_BELOW + hz) / 2 + 4),
                    _to_world(ta, tb, hz))
    brace = np.array([left[8], _to_world(am, 2.0, -CRADLE_BELOW - 14), right[13]])
    return [left, right, _smooth(np.vstack([brace[0], (brace[0] + brace[1]) / 2, brace[1], (brace[1] + brace[2]) / 2, brace[2]]), 2)]


@lru_cache(maxsize=1)
def foot_field():
    from body import sdf as S
    I = interfaces()
    k, a, b, z = _frame()
    old = mesh_field(I.foot_old, 0.2, close=0.8)
    # надпись автора «R4» на боковой грани обоймы (в зеркальных лапах читалась бы задом наперёд) — под накладкой
    L = np.stack([(I.foot_old.vertices - k) @ v for v in (a, b, z)], 1)
    side = L[L[:, 1] < L[:, 1].min() + 0.6]
    a0, a1, z0, z1 = side[:, 0].min(), side[:, 0].max(), side[:, 2].min(), side[:, 2].max()
    r = (a1 - a0) / 2
    face = L[:, 1].min() + 0.3                            # буквы выпуклые: грань срезана на 0,3 и заделана
    p0 = k + a * (a0 + r) + b * face
    cover = plate(p0 + z * (z1 - r), p0 + z * (z0 + r), b, 0.0, 1.2, r, 0.4)
    flat = lambda p: (p - k) @ b - face                    # пустота: всё, что снаружи срезанной грани
    cradle = S.intersection(S.difference(S.union(old, cover), flat), lambda p: (k[2] - CRADLE_BELOW) - p[:, 2])
    left, right, brace = shin_bones()
    r = np.linspace(SHIN_R[0], SHIN_R[1], len(left))
    bones = S.union(tube(left, r), tube(right, r), tube(brace, 2.4))
    t = foot_tip() - k
    heel_c = k + (t - (t @ a) * a) * (1 - HEEL_R / np.linalg.norm(t - (t @ a) * a)) + (t @ a) * a
    heel = lambda p: np.linalg.norm(p - heel_c, axis=1) - HEEL_R
    solid = S.smooth_union(cradle, S.smooth_union(bones, heel, 3.0), 4.0)
    servo = mesh_field(I.servo, 0.2)
    flange = [s for s in I.foot_screws if np.linalg.norm(s.bounds.mean(0) - k) > 5.0]
    cuts = [lambda p: servo(p) - SERVO_GAP]
    cuts += [lambda p, f=mesh_field(s, 0.1): f(p) + SCREW_GAP for s in flange]     # пилот: саморез режет резьбу
    return S.difference(solid, *cuts)


def foot_region():
    I = interfaces()
    lo, hi = I.foot_old.bounds
    return lo - 10, hi + 10


TIP_UP = 3.6                    # Н: полвеса робота (245 г) × 3 g на кончик лапы
TIP_SIDE = 10.0                 # Н: удар вбок (вдоль оси колена)
FEA_H = 0.5


def _couple(c, M, a, d: float = 4.5, r: float = 2.5) -> list:
    """Момент M как пара сил в плоскости поперёк a вокруг точки c."""
    M = np.asarray(M, float)
    if np.linalg.norm(M) < 1e-9:
        return []
    e = np.cross(M, a)
    e = e / np.linalg.norm(e) if np.linalg.norm(e) > 1e-9 else np.cross(a, [0, 0, 1.0]) / np.linalg.norm(np.cross(a, [0, 0, 1.0]))
    f = np.cross(M, e) / (2 * d)
    return [("ball", tuple(c + e * d), r, tuple(f)), ("ball", tuple(c - e * d), r, tuple(-f))]


def strength(old_femur: bool = False) -> dict:
    """Лапа: заделка по винтам фланцев сервы, сила на пятку. Бедро: заделка по качалке бедра, в колене — та же сила
    и её момент от кончика лапы. Два случая: вверх 3,6 Н и вбок 10 Н."""
    from body import strength as S
    from body.fea import solve
    I = interfaces()
    k, a, b, z = _frame()
    tip = foot_tip()
    heel = tip + z * HEEL_R
    flange = [s.bounds.mean(0) for s in I.foot_screws if np.linalg.norm(s.bounds.mean(0) - k) > 5.0]
    foot, fo = S.voxels_from_field(foot_field(), *foot_region(), FEA_H)
    femur, fe = S.voxels_from_field(mesh_field(I.femur_old, 0.2) if old_femur else femur_field(), *femur_region(), FEA_H)
    femur, _ = S.largest_component(femur)
    hub = I.hip_anchor + I.hip_axis * ((I.hip_horn.vertices - I.hip_anchor) @ I.hip_axis).max()
    fix = [s.bounds.mean(0) for s in I.femur_screws if s.bounds.mean(0)[2] > I.hip_anchor[2]]
    knee_mid = k + a * (((I.knee_horn.vertices - k) @ a).max() + 0.6)
    out = {}
    for case, F in (("вверх", z * TIP_UP), ("вбок", a * TIP_SIDE)):
        if not old_femur:
            out[f"лапа, {case}"] = solve(foot, fo, FEA_H, [("ball", tuple(c), 2.6) for c in flange],
                                        [("ball", tuple(heel), HEEL_R, tuple(F))])
        M = np.cross(tip - knee_mid, F)
        out[f"бедро, {case}"] = solve(femur, fe, FEA_H, [("ball", tuple(hub), 5.0)] + [("ball", tuple(c), 2.5) for c in fix],
                                     [("ball", tuple(knee_mid), 3.0, tuple(F))] + _couple(knee_mid, M, a))
    return out


# ноги из задней правой (R2/R4) — зеркалами, как у автора: передние — через x = 0, левые — через y = 0
LEGS = {"R2": ("R4", (1, 1)), "R1": ("R3", (-1, 1)), "L2": ("L4", (1, -1)), "L1": ("L3", (-1, -1))}


def _xf(sx: int, sy: int) -> np.ndarray:
    return np.diag([sx, sy, 1.0, 1.0])


def _moved(m: trimesh.Trimesh, sx: int, sy: int) -> trimesh.Trimesh:
    m = m.copy()
    m.apply_transform(_xf(sx, sy))          # зеркало: trimesh сам разворачивает грани
    return m


@lru_cache(maxsize=1)
def print_meshes(step: float = 0.25) -> dict[str, trimesh.Trimesh]:
    """Печатные бедро и лапа задней правой ноги."""
    from body import sdf as S
    from organic.lattice import keep_main
    return {"femur": keep_main(S.mesh(femur_field(), *femur_region(), step)),
            "foot": keep_main(S.mesh(foot_field(), *foot_region(), step))}


def build(out_dir: Path = OUT) -> dict[str, Path]:
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    res = {}
    for hip, (knee, (sx, sy)) in LEGS.items():
        for part, leg in (("femur", hip), ("foot", knee)):
            m = _moved(print_meshes()[part], sx, sy)
            if not m.is_watertight:
                raise ValueError(f"{part}_v3_{leg}: сетка не замкнута")
            res[f"{part}_v3_{leg}"] = out_dir / f"{part}_v3_{leg}.stl"
            m.export(res[f"{part}_v3_{leg}"])
    return res


def build_twin(base: str = "legs_best", name: str = "legs_v3") -> dict:
    """Вариант двойника на новых ногах: звенья бедёр и лап — новые детали + качалки, винты, серва колена;
    оси коленей и сервы колен — по деталям. Корпус — как в base."""
    import json
    import shutil
    from twin import geometry as G
    I = interfaces()
    src, dst = P.HERE / f"out_{base}", P.HERE / f"out_{name}"
    g = json.loads((src / "geometry.json").read_text())
    (dst / "meshes").mkdir(parents=True, exist_ok=True)
    for f in [g["links"]["torso"]["visual"], *g["links"]["torso"]["hulls"], *g["links"]["torso"].get("extra_parts", {}).values()]:
        shutil.copy(src / f, dst / f)
    pm = print_meshes(0.3)
    sc0 = np.array(g["servos"][KNEE]["case_center_mm"])
    tr0 = np.array(g["servos"][KNEE]["case_transform"])
    for hip, (knee, (sx, sy)) in LEGS.items():
        mv = lambda m: _moved(m, sx, sy)
        G.replace_link(g, dst, f"femur_{hip}", [("femur_v3", mv(pm["femur"]), True),
                                                ("hip_horn", mv(I.hip_horn), False), ("knee_horn", mv(I.knee_horn), False)]
                       + [(f"screw{i}", mv(s), False) for i, s in enumerate(I.femur_screws)])
        G.replace_link(g, dst, f"foot_{knee}", [("foot_v3", mv(pm["foot"]), True), ("servo", mv(I.servo), False)]
                       + [(f"screw{i}", mv(s), False) for i, s in enumerate(I.foot_screws)])
        T = _xf(sx, sy)
        axis = T[:3, :3] @ I.knee_axis
        if not np.allclose(axis, g["joints"][knee]["axis"], atol=1e-3):
            raise ValueError(f"ось {knee}: {axis} не совпала с {g['joints'][knee]['axis']}")
        g["joints"][knee]["anchor_mm"] = (T[:3, :3] @ I.knee_anchor).round(4).tolist()
        g["servos"][knee]["case_center_mm"] = (T[:3, :3] @ sc0).round(4).tolist()
        g["servos"][knee]["case_transform"] = (T @ tr0).round(6).tolist()
    (dst / "geometry.json").write_text(json.dumps(g, indent=1, ensure_ascii=False))
    return g


if __name__ == "__main__":
    P.use_variant("legs_best")
    for n, p in build().items():
        print(f"{n}: {trimesh.load(p).volume / 1000:.1f} см³")
    build_twin()
    print("двойник: twin/out_legs_v3")
