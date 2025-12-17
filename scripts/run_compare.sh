#!/bin/bash
# Run complete comparison: Baseline vs Adaptive Pure Pursuit
set -euo pipefail

# Get script directory and project root
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

cd "${PROJECT_ROOT}"

# Configuration
MAP_YAML="config/maps/Budapest_map.yaml"
VEH_YAML="config/vehicle/f1tenth_vehicle.yaml"
TRACK_PREFIX="Budapest"

# Prefixes
BASE_PREFIX="baseline"
ADAPT_PREFIX="adaptive"
CMP_PREFIX="compare"

# Data paths
RACELINE_DIR="data/racelines"
OUTPUT_DIR="output"
DIAG_DIR="${OUTPUT_DIR}/diagnostics"

RACELINE_CSV="${RACELINE_DIR}/${TRACK_PREFIX}_raceline_vehicleaware.csv"
ADAPT_CSV="${RACELINE_DIR}/${TRACK_PREFIX}_raceline_vehicleaware_ld.csv"

BASE_DIAG="${DIAG_DIR}/${BASE_PREFIX}_diagnostics.csv"
ADAPT_DIAG="${DIAG_DIR}/${ADAPT_PREFIX}_diagnostics.csv"

echo "=============================================="
echo "Baseline vs Adaptive Pure Pursuit Comparison"
echo "=============================================="
echo "Project Root: ${PROJECT_ROOT}"
echo ""

echo "[1/5] Generate centerline & raceline"
python -m src.generate_center_raceline \
  --map_yaml "${MAP_YAML}" \
  --vehicle_yaml "${VEH_YAML}" \
  --out_prefix "${TRACK_PREFIX}"

test -f "${RACELINE_CSV}" || (echo "[ERROR] Missing ${RACELINE_CSV}" && exit 1)

echo ""
echo "[2/5] Offline adaptive lookahead labeling"
python -m src.adaptive_lookahead \
  --in_csv "${RACELINE_CSV}" \
  --map_yaml "${MAP_YAML}" \
  --out_csv "${ADAPT_CSV}" \
  --objective CONVEX \
  --beta 0.6

test -f "${ADAPT_CSV}" || (echo "[ERROR] Missing ${ADAPT_CSV}" && exit 1)

echo ""
echo "[3/5] Baseline PP simulation (speed-based lookahead)"
python -m src.simulate_pure_pursuit \
  --ref_csv "${RACELINE_CSV}" \
  --map_yaml "${MAP_YAML}" \
  --ld_mode speed \
  --save_prefix "${BASE_PREFIX}" \
  --use_steer_slowdown

test -f "${BASE_DIAG}" || (echo "[ERROR] Missing ${BASE_DIAG}" && exit 1)

echo ""
echo "[4/5] Adaptive PP simulation (column-based lookahead)"
python -m src.simulate_pure_pursuit \
  --ref_csv "${ADAPT_CSV}" \
  --map_yaml "${MAP_YAML}" \
  --ld_mode column --ld_column ld_m \
  --save_prefix "${ADAPT_PREFIX}" \
  --use_steer_slowdown

test -f "${ADAPT_DIAG}" || (echo "[ERROR] Missing ${ADAPT_DIAG}" && exit 1)

echo ""
echo "[5/5] Compare metrics (Baseline vs Adaptive)"
python -m src.compare_metrics \
  --baseline "${BASE_DIAG}" \
  --adaptive "${ADAPT_DIAG}" \
  --out_prefix "${CMP_PREFIX}"

echo ""
echo "=============================================="
echo "[DONE] Comparison pipeline completed!"
echo "=============================================="
echo ""
echo "Output files:"
echo "  - Diagnostics: ${DIAG_DIR}/"
echo "  - Plots:       ${OUTPUT_DIR}/plots/"
echo "  - Overlays:    ${OUTPUT_DIR}/overlays/"
echo "  - Metrics:     ${OUTPUT_DIR}/${CMP_PREFIX}_metrics.csv"
echo "               ${OUTPUT_DIR}/${CMP_PREFIX}_metrics.json"



