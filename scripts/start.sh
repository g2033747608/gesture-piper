#!/usr/bin/env bash
# shared-station
set -euo pipefail
root="$(cd -P -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ $# -gt 0 ]]; then
  if [[ -f "$root/scripts/start.sh.before-dual" ]]; then
    exec bash "$root/scripts/start.sh.before-dual" "$@"
  fi
  cd -- "$root"
  python_bin="${PIPER_PYTHON:-$root/.venv/bin/python}"
  if [[ ! -x "$python_bin" ]]; then python_bin=python3; fi
  exec "$python_bin" -B -u -m collection "$@"
fi
export PIPER_SINGLE_ROOT="$root"
export PIPER_START_TASK=single
dual_root="$root/piper-dual"
if [[ ! -f "$dual_root/scripts/start.sh" ]]; then dual_root="$HOME/piper-dual"; fi
exec bash "$dual_root/scripts/start.sh"
