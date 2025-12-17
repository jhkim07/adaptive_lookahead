#!/bin/bash
# Run the complete adaptive lookahead pipeline
set -e

# Get script directory and project root
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

cd "${PROJECT_ROOT}"

# Configuration
MAP_YAML="config/maps/Budapest_map.yaml"
VEH_YAML="config/vehicle/f1tenth_vehicle.yaml"
TRACK_PREFIX="Budapest"

# Output paths
RACELINE_DIR="data/racelines"
OUTPUT_DIR="output"

echo "========================================"
echo "Adaptive Lookahead Pure Pursuit Pipeline"
echo "========================================"
echo "Project Root: ${PROJECT_ROOT}"
echo ""

echo "[1/3] Generate centerline & raceline (vehicle-aware)"
python -m src.generate_center_raceline \
  --map_yaml "${MAP_YAML}" \
  --vehicle_yaml "${VEH_YAML}" \
  --out_prefix "${TRACK_PREFIX}"

echo ""
echo "[2/3] Offline adaptive lookahead labeling (map-based collision)"
python -m src.adaptive_lookahead \
  --in_csv "${RACELINE_DIR}/${TRACK_PREFIX}_raceline_vehicleaware.csv" \
  --map_yaml "${MAP_YAML}" \
  --out_csv "${RACELINE_DIR}/${TRACK_PREFIX}_raceline_vehicleaware_ld.csv" \
  --objective CONVEX \
  --beta 0.6

echo ""
echo "[3/3] Pure Pursuit simulation (adaptive lookahead)"
python -m src.simulate_pure_pursuit \
  --ref_csv "${RACELINE_DIR}/${TRACK_PREFIX}_raceline_vehicleaware_ld.csv" \
  --map_yaml "${MAP_YAML}" \
  --ld_mode column \
  --ld_column ld_m \
  --save_prefix pp_adaptive \
  --use_steer_slowdown

echo ""
echo "========================================"
echo "[DONE] Pipeline completed successfully!"
echo "========================================"



