#!/bin/bash
# Setup conda environment for adaptive lookahead project

set -e

ENV_NAME="${1:-adaptive_lookahead}"

# Get script directory and project root
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

echo "Creating conda environment: ${ENV_NAME}"
echo "Project root: ${PROJECT_ROOT}"

# Create environment
conda create -n "${ENV_NAME}" python=3.10 -y

# Activate and install
eval "$(conda shell.bash hook)"
conda activate "${ENV_NAME}"

# Install requirements
pip install -r "${PROJECT_ROOT}/requirements.txt"

echo ""
echo "========================================"
echo "[DONE] Conda environment '${ENV_NAME}' created!"
echo "========================================"
echo ""
echo "To activate: conda activate ${ENV_NAME}"
echo "To run:      cd ${PROJECT_ROOT} && bash scripts/run_compare.sh"



