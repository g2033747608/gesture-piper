#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
python_bin="${PIPER_PYTHON:-}"
if [[ -z "$python_bin" ]]; then
  for candidate in "$PWD/.venv/bin/python" /home/agilex/piper/.venv/bin/python python3; do
    if command -v "$candidate" >/dev/null; then python_bin="$candidate"; break; fi
  done
fi
if [[ $# -eq 0 ]]; then
  task="${PIPER_START_TASK:-dual}"
  if [[ "$task" != single && "$task" != dual ]]; then
    echo "PIPER_START_TASK must be single or dual" >&2
    exit 1
  fi
  url=http://127.0.0.1:8014
  if curl --noproxy '*' -fsS --max-time 2 "$url/shared/info" 2>/dev/null |
     "$python_bin" -c 'import json, sys
info = json.load(sys.stdin)
sys.exit(0 if isinstance(info.get("generation"), int) and "selected" in info and "switching" in info else 1)' 2>/dev/null; then
    if [[ "$task" == single ]]; then
      exec "$python_bin" -B -u -m dual.single_entry --url "$url"
    fi
    exec "$python_bin" -B -u -m dual.auto_home --url "$url"
  fi
  if [[ "$task" == single ]]; then
    exec "$python_bin" -B -u -m dual.shared --first single --auto-single --single-root "${PIPER_SINGLE_ROOT:-$HOME/piper}"
  fi
  exec "$python_bin" -B -u -m dual.shared --first dual --auto-dual --single-root "${PIPER_SINGLE_ROOT:-$HOME/piper}"
fi
exec "$python_bin" -B -u -m dual "$@"
