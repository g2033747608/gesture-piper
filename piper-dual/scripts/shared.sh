#!/usr/bin/env bash
set -euo pipefail
cd -P -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
python_bin="${PIPER_PYTHON:-}"
if [[ -z "$python_bin" ]]; then
  for candidate in "$PWD/.venv/bin/python" "$PWD/../.venv/bin/python" /home/agilex/piper/.venv/bin/python python3; do
    if command -v "$candidate" >/dev/null; then python_bin="$candidate"; break; fi
  done
fi
exec "$python_bin" -B -u -m dual.shared "$@"
