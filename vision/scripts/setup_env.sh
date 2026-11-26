#!/usr/bin/env bash
# 建立 vision/.venv（Python 3.11）並安裝鎖版本依賴；與主工程的 .venv / Docker 無關。
set -euo pipefail
cd "$(dirname "$0")/.."
PY="${PYTHON:-python3.11}"
if command -v uv >/dev/null 2>&1; then
  uv venv --python "$PY" .venv
  uv pip install --python .venv/bin/python -r requirements.txt
else
  "$PY" -m venv .venv
  .venv/bin/pip install -r requirements.txt
fi
.venv/bin/python -m pcb_vision.env
