#!/usr/bin/env bash
# One entry for provenance checks and isolated basic pick/place simulation.
set -euo pipefail
KOTEK_TASK_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec python3 "$KOTEK_TASK_ROOT/src/kotek_trajectory_tools/scripts/basic_pick_place.py" "$@"
