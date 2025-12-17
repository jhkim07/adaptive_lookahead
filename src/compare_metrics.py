#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Compare Baseline vs Adaptive Pure Pursuit metrics

Inputs:
  - baseline_diagnostics.csv
  - adaptive_diagnostics.csv

Outputs:
  - <out_prefix>_metrics.csv
  - <out_prefix>_metrics.json
  - <out_prefix>_speed.png
  - <out_prefix>_cte.png
  - <out_prefix>_steer.png

Usage:
  python compare_metrics.py \
    --baseline output/diagnostics/baseline_diagnostics.csv \
    --adaptive output/diagnostics/adaptive_diagnostics.csv \
    --out_prefix compare
"""

import os
import sys
import argparse
import json
import numpy as np
import pandas as pd

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# Add parent directory to path for imports
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from src.utils.paths import get_output_path


def require_cols(df: pd.DataFrame, cols):
    missing = [c for c in cols if c not in df.columns]
    if missing:
        raise RuntimeError(f"Missing columns {missing}. Have {list(df.columns)}")


def compute_metrics(df: pd.DataFrame, delta_max_deg: float = 30.0):
    """
    Metrics aligned with typical racing evaluation:
      - sim_time
      - mean/max speed
      - mean/max/RMS CTE
      - steer usage (mean/max/std) and saturation ratio
      - mean |v_actual - v_target| (tracking "effort")
    """
    require_cols(df, ["t", "v_actual", "v_target", "v_ref", "cte", "delta_rad"])

    t = df["t"].to_numpy(dtype=float)
    v_actual = df["v_actual"].to_numpy(dtype=float)
    v_target = df["v_target"].to_numpy(dtype=float)
    v_ref = df["v_ref"].to_numpy(dtype=float)
    cte = np.abs(df["cte"].to_numpy(dtype=float))
    steer = np.abs(df["delta_rad"].to_numpy(dtype=float))

    dt = float(np.median(np.diff(t))) if len(t) >= 2 else 0.0
    sim_time = float(t[-1] - t[0]) if len(t) >= 2 else float(len(t) * dt)

    delta_max = np.deg2rad(delta_max_deg)

    out = {
        "steps": int(len(df)),
        "dt_est": float(dt),
        "sim_time": float(sim_time),

        "mean_speed": float(np.mean(v_actual)),
        "max_speed": float(np.max(v_actual)),

        "mean_cte": float(np.mean(cte)),
        "max_cte": float(np.max(cte)),
        "rms_cte": float(np.sqrt(np.mean(cte**2))),

        "mean_steer_rad": float(np.mean(steer)),
        "max_steer_rad": float(np.max(steer)),
        "steer_std_rad": float(np.std(steer)),
        "steer_sat_ratio": float(np.mean(steer >= 0.95 * delta_max)),

        "mean_speed_track_err_to_target": float(np.mean(np.abs(v_actual - v_target))),
        "mean_speed_track_err_to_ref": float(np.mean(np.abs(v_actual - v_ref))),
    }
    return out


def save_compare_plot(df_b, df_a, col, ylabel, title, out_png):
    n = min(len(df_b), len(df_a))
    plt.figure(figsize=(10, 4))
    plt.plot(df_b[col].to_numpy(dtype=float)[:n], label="Baseline")
    plt.plot(df_a[col].to_numpy(dtype=float)[:n], label="Adaptive")
    plt.title(title)
    plt.xlabel("Step")
    plt.ylabel(ylabel)
    plt.legend()
    plt.tight_layout()
    plt.savefig(out_png, dpi=200)
    plt.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--baseline", required=True, help="Baseline diagnostics CSV")
    ap.add_argument("--adaptive", required=True, help="Adaptive diagnostics CSV")
    ap.add_argument("--out_prefix", default="compare", help="Output file prefix")
    ap.add_argument("--output_dir", default=None, help="Output directory (defaults to output/)")
    ap.add_argument("--delta_max_deg", type=float, default=30.0)
    args = ap.parse_args()

    # Determine output directory
    if args.output_dir:
        output_base = args.output_dir
    else:
        output_base = str(get_output_path())
    
    os.makedirs(output_base, exist_ok=True)
    plots_dir = os.path.join(output_base, "plots")
    os.makedirs(plots_dir, exist_ok=True)

    df_b = pd.read_csv(args.baseline)
    df_a = pd.read_csv(args.adaptive)

    # validate minimum schema
    require_cols(df_b, ["t", "v_actual", "v_target", "v_ref", "cte", "delta_rad"])
    require_cols(df_a, ["t", "v_actual", "v_target", "v_ref", "cte", "delta_rad"])

    mb = compute_metrics(df_b, delta_max_deg=args.delta_max_deg)
    ma = compute_metrics(df_a, delta_max_deg=args.delta_max_deg)

    table = pd.DataFrame([mb, ma], index=["Baseline", "Adaptive"])
    out_csv = os.path.join(output_base, f"{args.out_prefix}_metrics.csv")
    table.to_csv(out_csv, index=True)

    out_json = os.path.join(output_base, f"{args.out_prefix}_metrics.json")
    with open(out_json, "w") as f:
        json.dump({"Baseline": mb, "Adaptive": ma}, f, indent=2)

    # comparison plots
    save_compare_plot(df_b, df_a, "v_actual", "Speed [m/s]", "Speed: Baseline vs Adaptive",
                      os.path.join(plots_dir, f"{args.out_prefix}_speed.png"))
    save_compare_plot(df_b, df_a, "cte", "CTE [m]", "CTE: Baseline vs Adaptive",
                      os.path.join(plots_dir, f"{args.out_prefix}_cte.png"))
    save_compare_plot(df_b, df_a, "delta_rad", "Steering [rad]", "Steering: Baseline vs Adaptive",
                      os.path.join(plots_dir, f"{args.out_prefix}_steer.png"))

    print("[OK] Comparison saved:")
    print("  ", out_csv)
    print("  ", out_json)
    print(table)


if __name__ == "__main__":
    main()



