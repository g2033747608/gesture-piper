#!/usr/bin/env bash
# shared-station
set -euo pipefail
if [[ $# -gt 0 ]]; then exec bash "$(dirname "$0")/start.sh.before-dual" "$@"; fi
export PIPER_SINGLE_ROOT=/home/agilex/piper
export PIPER_START_TASK=single
exec bash /home/agilex/piper-dual/scripts/start.sh
