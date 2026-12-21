#!/usr/bin/env bash
# Zero the flange force/torque sensor(s) via EtherCAT SDO.
#
# Reproduces FXPlatform -> EtherCAT SDO -> Write SDO:
#   master 0 = left arm (Arm0), master 1 = right arm (Arm1)
#   slave 8, index 0x2021, subindex 0x2E, type int32, value 0x100
#
# Usage:
#   ./zero_force_sensor.sh              # zero both arms (master 0, then 1)
#   ./zero_force_sensor.sh 0            # left arm only  (master 0)
#   ./zero_force_sensor.sh 1            # right arm only (master 1)
#   ./zero_force_sensor.sh left         # same as 0
#   ./zero_force_sensor.sh right        # same as 1
#   ./zero_force_sensor.sh both         # same as no argument
#   ./zero_force_sensor.sh --ip 6.6.7.190
#
# Extra arguments are passed straight through to zero_force_sensor.py.
# Set PYTHON=/path/to/python to force a specific interpreter.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY_SCRIPT="$SCRIPT_DIR/zero_force_sensor.py"

if [ ! -f "$PY_SCRIPT" ]; then
    echo "[ERROR] Python script not found: $PY_SCRIPT" >&2
    exit 126
fi

PY_BIN=""
if [ -n "${PYTHON:-}" ]; then
    if "$PYTHON" -c "import sys; raise SystemExit(0 if sys.version_info[0] >= 3 else 1)" >/dev/null 2>&1; then
        PY_BIN="$PYTHON"
    else
        echo "[ERROR] PYTHON='$PYTHON' is not a working Python 3 interpreter." >&2
        exit 127
    fi
else
    for cand in python3 python py; do
        if command -v "$cand" >/dev/null 2>&1; then
            if [ "$cand" = "py" ]; then
                if py -3 -c "import sys" >/dev/null 2>&1; then
                    PY_BIN="py -3"
                    break
                fi
            elif "$cand" -c "import sys; raise SystemExit(0 if sys.version_info[0] >= 3 else 1)" >/dev/null 2>&1; then
                PY_BIN="$cand"
                break
            fi
        fi
    done
fi

if [ -z "$PY_BIN" ]; then
    echo "[ERROR] Python 3 not found. Install Python 3 or set PYTHON=/path/to/python." >&2
    exit 127
fi

export PYTHONUTF8=1
export PYTHONIOENCODING=utf-8

# shellcheck disable=SC2086
exec $PY_BIN "$PY_SCRIPT" "$@"
