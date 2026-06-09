#!/bin/bash
set -euo pipefail

MODULE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VENV_DIR="${MODULE_DIR}/.venv"

echo "══════════════════════════════════════════"
echo " ADS1115 Module — Setup"
echo " Module dir : ${MODULE_DIR}"
echo " Virtualenv : ${VENV_DIR}"
echo "══════════════════════════════════════════"

if ! command -v python3 &>/dev/null; then
    echo "ERROR: python3 not found. Install with: sudo apt install python3 python3-venv"
    exit 1
fi

echo "Python: $(python3 --version)"

if [ ! -d "${VENV_DIR}" ]; then
    echo "Creating virtualenv..."
    python3 -m venv "${VENV_DIR}"
else
    echo "Virtualenv already exists, updating dependencies..."
fi

source "${VENV_DIR}/bin/activate"
pip install --upgrade pip --quiet
pip install -r "${MODULE_DIR}/requirements.txt"

echo ""
echo "✓  Setup complete!"
