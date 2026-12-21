#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
python_bin="${PIPER_PYTHON:-/home/agilex/piper/.venv/bin/python}"
exec "$python_bin" -B -u -m dual.shared "$@"
