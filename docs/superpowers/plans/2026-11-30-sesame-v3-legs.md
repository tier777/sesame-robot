# Sesame v3, этап A: длины ног — план

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans. Steps use checkbox (`- [ ]`) syntax.

**Goal:** Подобрать в двойнике самые длинные бедро и голень, которые MG90S держат с запасом, и записать их в параметры v3.

**Architecture:** Новый модуль `hardware/v2/organic/legs.py` растягивает звенья бедра и лапы в геометрии двойника (корпус — v2.1 с батареей внутри, как будет у v3), пишет вариант в `twin/out_legs_c<бедро>_t<голень>/`, гоняет ключевые позы и считает метрики; выбор — по правилам спецификации.

**Tech Stack:** тот же venv `hardware/v2/.venv`, MuJoCo, numpy, pytest.

**Spec:** `docs/superpowers/specs/2026-11-30-sesame-v3-organic-design.md` (этап A)

## Global Constraints

- Сейчас бедро 37,7 мм (ось бедра → ось колена, в плане), голень 47,3 мм (ось колена → кончик лапы).
- Перебор: бедро 38 / 44 / 50 × голень 47 / 55 / 63 / 71 мм.
- Позы для перебора: stand, walk, walk_backward, turn_left, turn_right, pushup, bow, rest; для выбранного — все 19.
- Колени — каналы 4 (R4), 5 (R3), 6 (L3), 7 (L4). Упор сервы — 0,2 Н·м.
- Выбор: никаких падений; средний момент колена в stand ≤ 40 %, в walk/turn ≤ 45 %; время в упоре в stand и ходьбе — 0;
  столкновений, кроме пола, нет; запас устойчивости «обычно» в stand не хуже v1 (50 мм). Из подходящих — самая длинная голень,
  при равной — самое длинное бедро.

## Review Focus

- Растянутая лапа: серва колена и её посадка не растягиваются, тянется только часть за сервой — иначе масса и момент врут.
- Ось колена сдвигается вместе с бедром, а не остаётся на месте (иначе лапа «отрывается» от бедра).
- Перебор не затирает рабочие `twin/out` и `twin/out_v2`.

---

### Task 1: Растяжение ног в геометрии двойника

**Files:** Create `hardware/v2/organic/__init__.py`, `hardware/v2/organic/legs.py`; Test `hardware/v2/organic/tests/test_legs.py` (+ `conftest.py` с путём к `hardware/v2`).

**Interfaces — Produces:** `legs.stretch_geometry(base: Path, coxa_mm: float, tibia_mm: float, out_dir: Path) -> dict` — копия `geometry.json` из `base` с растянутыми сетками `femur_*` и `foot_*` (видимые и оболочки), сдвинутыми осями колен и пересчитанным объёмом печатных деталей; `legs.coxa(g, hip) -> float`, `legs.tibia(g, foot) -> float` — текущие длины по геометрии.

- [ ] Тесты: `coxa(stretched, "R1") ≈ 50 ± 0.3`; `tibia(stretched, "R3") ≈ 63 ± 1`; серва колена в лапе не сдвинулась относительно оси колена (центр корпуса сервы ± 0,2 мм); объём печатных деталей бедра вырос пропорционально длине ± 15 %; `twin/out` не изменился.
- [ ] FAIL → реализация (растяжение вдоль направления звена: вершины за точкой начала растяжения сдвигаются линейно до полного Δ на конце) → PASS → commit «Stretch the twin's legs to try longer femurs and tibias».

### Task 2: Перебор и выбор

**Files:** Modify `hardware/v2/organic/legs.py` (`study`, `choose`, `main`), `hardware/v2/twin/params.py` (`use_variant` — батарея внутри для всех вариантов, кроме v1); Test — то же; Output `hardware/v2/organic/out/legs.md`, `legs.json`.

**Interfaces — Produces:** `legs.metrics(logs: dict[str, Log]) -> dict` (`fell`, `knee_mean_stand_pct`, `knee_mean_walk_pct`, `stall_s`, `collisions`, `margin_stand_mm`, `height_mm`, `walk_mm_per_cycle`); `legs.choose(rows: list[dict]) -> dict` по правилам выше; `python -m organic.legs` — перебор, таблица, выбор, затем все 19 поз и видео для выбранного в `twin/out_legs_best/`.

- [ ] Тесты `choose`: из синтетических строк выбирает самую длинную подходящую; строку с падением, перегрузом колена или столкновением отбрасывает; если не подходит ни одна — берёт текущие длины и говорит почему.
- [ ] FAIL → реализация → PASS.
- [ ] Прогон: `hardware/v2/.venv/bin/python -m organic.legs` → `organic/out/legs.md` с таблицей 12 вариантов и строкой «выбрано: бедро N мм, голень M мм».
- [ ] Commit «Pick v3 leg lengths in the twin».
