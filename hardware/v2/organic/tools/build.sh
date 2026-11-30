#!/usr/bin/env bash
# Sesame v3 целиком: бёдра и лапы v3 → проверки → каркас и крышка отсека → панцирь → двойник на v3 →
# ворота «нет новых упоров против v1» → плиты 3MF и картинки.
#   bash hardware/v2/organic/tools/build.sh
set -euo pipefail
cd "$(dirname "$0")/../.."
step() {
  echo "== $1"
  shift
  if ! "$@"; then echo "сломался шаг: $*" >&2; exit 1; fi
}
[ -d twin/out/meshes ] || step "двойник на v1 (детали из STEP)" bash tools/twin.sh
[ -d twin/out_v2/meshes ] || step "двойник на v2 (основа для ног v3)" bash tools/twin.sh v2
step "ноги 50/71 в двойнике (авторские, растянутые)" .venv/bin/python -c "from twin import params as P; from organic.legs import stretch_geometry; from organic import params_v3 as V; stretch_geometry(P.HERE / 'out_v2', V.COXA_MM, V.TIBIA_MM, P.HERE / 'out_legs_best')"
step "записи поз прошивки (по ним — зона хода ног)" .venv/bin/python -c "from twin.firmware_trace.trace import build_traces; from twin import params as P; r = build_traces(P.HERE.parents[2] / 'firmware', P.HERE / 'traces'); print(len(r.traces), 'поз', ('не записались: ' + ', '.join(r.failed)) if r.failed else '')"
# кости бёдер v3 обходят корпус, построенный по растянутым авторским ногам (organic/out/base)
step "каркас по авторским ногам" .venv/bin/python -m organic.frame_v3 legs_best
step "панцирь по авторским ногам" .venv/bin/python -m organic.shell_v3 legs_best
step "бёдра и лапы v3, двойник на них" .venv/bin/python -m organic.leg_parts
step "проверки v3" .venv/bin/pytest organic/tests -q -W ignore::DeprecationWarning
step "каркас и крышка отсека" .venv/bin/python -m organic.frame_v3
step "панцирь" .venv/bin/python -m organic.shell_v3
step "двойник на v3" bash tools/twin.sh v3
step "новых упоров против v1 нет" .venv/bin/python -m body.gate v3
step "плиты и картинки" .venv/bin/python -m organic.render
