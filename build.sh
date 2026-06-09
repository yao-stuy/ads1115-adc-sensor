#!/bin/bash
set -euo pipefail

MODULE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ARCHIVE="${MODULE_DIR}/module.tar.gz"

bash "${MODULE_DIR}/setup.sh"

tar -czf "${ARCHIVE}" \
    --exclude=".git" \
    --exclude="__pycache__" \
    --exclude="*.pyc" \
    -C "${MODULE_DIR}" \
    src requirements.txt meta.json run.sh setup.sh .venv

echo "✓  Package created: ${ARCHIVE}"
