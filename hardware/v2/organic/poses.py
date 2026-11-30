"""Позы прошивки под длинные ноги v3: правки угла в функциях movement-sequences.h, проверка в двойнике сразу на двух
роботах — v1 (собранный сейчас) и v3 с ногами 50/71. Берётся самая маленькая правка, при которой оба стоят.
  python -m organic.poses"""
from __future__ import annotations

import json
import re
import shutil
import tempfile
from pathlib import Path

from twin import params as P

FIRMWARE = P.HERE.parents[2] / "firmware"
HEADER = FIRMWARE / "movement-sequences.h"
LONG = "legs_c50_t71"
VARIANTS = ("v1", LONG)

# от самой маленькой правки к большой; (сустав, было, стало), правится каждое вхождение в функции
CANDIDATES = {
    ("dance", "runDancePose"): [
        [],
        [("R4", 115, 135), ("R3", 115, 135), ("L3", 65, 45), ("L4", 65, 45)],                     # раскачка меньше
        [("R1", 90, 135), ("R2", 90, 45), ("L1", 90, 45), ("L2", 90, 135)],                        # бёдра буквой X
        [("R1", 90, 135), ("R2", 90, 45), ("L1", 90, 45), ("L2", 90, 135),
         ("R4", 115, 135), ("R3", 115, 135), ("L3", 65, 45), ("L4", 65, 45)],
    ],
    ("point", "runPointPose"): [
        [],
        [("R4", 80, 40)], [("R4", 80, 20)], [("R4", 80, 0)],                                        # задняя правая — на пол
        [("R4", 80, 0), ("R2", 100, 70)],
    ],
    ("freaky", "runFreakyPose"): [
        [],
        [("R4", 90, 60)], [("R4", 90, 30)], [("R4", 90, 0)],                                        # правая задняя — на опору
        [("R4", 90, 0), ("R2", 0, 30), ("L2", 180, 150)],
    ],
}


def edit_pose(text: str, fn: str, changes) -> str:
    m = re.search(rf"inline void {fn}\(\)\s*\{{", text)
    if not m:
        raise ValueError(f"в прошивке нет функции {fn}")
    depth, i = 0, m.end() - 1
    while True:
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        i += 1
        if depth == 0:
            break
    body = text[m.start():i]
    for joint, old, new in changes:
        pat = rf"setServoAngle\({joint},\s*{old}\)"
        if not re.search(pat, body):
            raise ValueError(f"в {fn} нет setServoAngle({joint}, {old})")
        body = re.sub(pat, f"setServoAngle({joint}, {new})", body)
    return text[:m.start()] + body + text[i:]


def _fell(text: str, pose: str, variant: str) -> bool:
    from twin.firmware_trace.trace import build_traces
    from twin.simulate import run
    with tempfile.TemporaryDirectory() as tmp:
        fw = Path(tmp) / "fw"
        fw.mkdir()
        (fw / "movement-sequences.h").write_text(text, newline="")
        res = build_traces(fw, Path(tmp) / "traces")
        if pose in res.failed:
            raise ValueError(f"поза {pose} не собирается: {res.failed[pose]}")
        trace = json.loads((Path(tmp) / "traces" / f"{pose}.json").read_text())
    P.use_variant(variant)
    try:
        return run(trace).status != "ok"
    finally:
        P.use_variant("v1")


def tune(text: str) -> tuple[str, list[str]]:
    log = []
    for (pose, fn), options in CANDIDATES.items():
        v1_before = _fell(text, pose, "v1")          # v1 не должен стать хуже; если уже падал (freaky на седле) — не требуем
        for changes in options:
            cand = edit_pose(text, fn, changes) if changes else text
            fell = {v: _fell(cand, pose, v) for v in VARIANTS}
            log.append(f"{pose} {changes or 'как есть'}: " + ", ".join(f"{v} {'падает' if f else 'стоит'}" for v, f in fell.items()))
            print(log[-1])
            if not fell[LONG] and (not fell["v1"] or v1_before):
                text = cand
                break
        else:
            log.append(f"{pose}: ни одна правка не помогла — оставлена как есть")
    return text, log


def main() -> None:
    from organic.legs import stretch_geometry
    stretch_geometry(P.HERE / "out_v2", 50.0, 71.0, P.HERE / f"out_{LONG}")
    src = HEADER.read_bytes().decode()
    new, log = tune(src)
    if new != src:
        HEADER.write_bytes(new.encode())
    (P.HERE.parent / "organic" / "out" / "poses.md").write_text("# Позы под ноги 50/71\n\n" + "\n".join(f"- {l}" for l in log) + "\n")
    print("готово: firmware/movement-sequences.h", "изменён" if new != src else "без изменений")


if __name__ == "__main__":
    main()
