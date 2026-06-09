#!/bin/bash
set -euo pipefail

MODULE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VENV_DIR="${MODULE_DIR}/.venv"

if [ ! -d "${VENV_DIR}" ]; then
    echo "[run.sh] Virtualenv not found — running setup.sh first..."
    bash "${MODULE_DIR}/setup.sh"
fi

source "${VENV_DIR}/bin/activate"
exec python3 "${MODULE_DIR}/src/main.py" "$@"
