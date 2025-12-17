#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Pure Pursuit tracking simulator with ACTUAL SPEED STATE
(map + raceline + PP tracking overlay)

Key speeds:
  v_ref    : reference speed read from CSV (input; default fallback if missing)
  v_target : constrained target speed (lat accel + optional steering slowdown)
  v_actual : simulated speed state with accel/brake limits

Diagnostics CSV columns (guaranteed):
  t, x, y, yaw, ref_idx, Ld, v_ref, v_target, v_actual, cte, delta_rad, delta_deg

Outputs:
  - <save_prefix>_map_raceline_pp.png
  - <save_prefix>_map_raceline_pp_FLIPY.png
  - <save_prefix>_diagnostics.csv
  - <save_prefix>_cte.png
  - <save_prefix>_steer.png
  - <save_prefix>_speed.png

Usage:
  # Baseline (speed-based lookahead)
  python simulate_pure_pursuit.py \
    --ref_csv data/racelines/Budapest_raceline_vehicleaware.csv \
    --map_yaml config/maps/Budapest_map.yaml \
    --ld_mode speed \
    --save_prefix baseline \
    --use_steer_slowdown

  # Adaptive (column lookahead)
  python simulate_pure_pursuit.py \
    --ref_csv data/racelines/Budapest_raceline_vehicleaware_ld.csv \
    --map_yaml config/maps/Budapest_map.yaml \
    --ld_mode column --ld_column ld_m \
    --save_prefix adaptive \
    --use_steer_slowdown
"""

import os
import sys
import argparse
import math
import numpy as np
import pandas as pd

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# Add parent directory to path for imports
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from src.utils.map_loader import load_map_yaml_and_image, world_to_pixel
from src.utils.math_utils import wrap_angle
from src.utils.paths import get_output_path


# ----------------------------
# Path utilities
# ----------------------------
def nearest_point_idx_window(pos: np.ndarray, traj: np.ndarray, i0: int, win: int) -> int:
    N = len(traj)
    idxs = (np.arange(i0, i0 + win) % N)
    d = np.linalg.norm(traj[idxs] - pos, axis=1)
    return int(idxs[int(np.argmin(d))])


def lookahead_point_from_idx(traj: np.ndarray, i0: int, Ld: float) -> tuple:
    N = len(traj)
    dist_acc = 0.0
    i = i0
    guard = 0
    while dist_acc < Ld and guard < N + 5:
        j = (i + 1) % N
        dist_acc += float(np.linalg.norm(traj[j] - traj[i]))
        i = j
        guard += 1
    return traj[i], i


def cte_to_nearest_waypoint(pos: np.ndarray, traj: np.ndarray, i_near: int) -> float:
    return float(np.linalg.norm(traj[i_near] - pos))


# ----------------------------
# Pure Pursuit controller (Ackermann)
# ----------------------------
def pure_pursuit_delta(x: float, y: float, theta: float,
                       lookahead_pt: np.ndarray,
                       wheelbase: float, Ld: float,
                       delta_max: float) -> tuple:
    dx = float(lookahead_pt[0] - x)
    dy = float(lookahead_pt[1] - y)
    alpha = wrap_angle(math.atan2(dy, dx) - theta)
    delta = math.atan2(2.0 * wheelbase * math.sin(alpha), max(1e-6, Ld))
    delta = float(np.clip(delta, -delta_max, delta_max))
    return delta, alpha


# ----------------------------
# Kinematic bicycle model (pose update)
# ----------------------------
def step_bicycle_pose(x, y, theta, v, delta, wheelbase, dt):
    x = x + v * math.cos(theta) * dt
    y = y + v * math.sin(theta) * dt
    theta = theta + (v / wheelbase) * math.tan(delta) * dt
    theta = wrap_angle(theta)
    return x, y, theta


# ----------------------------
# Speed state update (accel/brake limits)
# ----------------------------
def step_speed(v_actual: float, v_target: float, a_acc: float, a_brake: float, dt: float) -> float:
    if v_target > v_actual:
        v_actual = min(v_target, v_actual + a_acc * dt)
    else:
        v_actual = max(v_target, v_actual - a_brake * dt)
    return float(v_actual)


# ----------------------------
# Speed constraints
# ----------------------------
def lateral_speed_limit(wheelbase: float, delta: float, a_lat_max: float, v_cap: float = 1e9) -> float:
    """
    Approximate curvature from steering:
      kappa ~= tan(delta)/L
    Lateral acceleration:
      a_lat = v^2 * kappa  -> v <= sqrt(a_lat_max / kappa)
    """
    kappa = abs(math.tan(delta)) / max(1e-6, wheelbase)
    if kappa < 1e-9:
        return float(v_cap)
    return float(min(v_cap, math.sqrt(max(0.0, a_lat_max / kappa))))


# ----------------------------
# Plot helpers
# ----------------------------
def save_series_plot(y, title, xlabel, ylabel, out_png):
    fig = plt.figure(figsize=(10, 4))
    plt.plot(y)
    plt.title(title)
    plt.xlabel(xlabel)
    plt.ylabel(ylabel)
    plt.tight_layout()
    plt.savefig(out_png, dpi=200)
    plt.close(fig)


def save_compare_plot(y1, y2, label1, label2, title, ylabel, out_png):
    n = min(len(y1), len(y2))
    fig = plt.figure(figsize=(10, 4))
    plt.plot(y1[:n], label=label1)
    plt.plot(y2[:n], label=label2)
    plt.title(title)
    plt.xlabel("Step")
    plt.ylabel(ylabel)
    plt.legend()
    plt.tight_layout()
    plt.savefig(out_png, dpi=200)
    plt.close(fig)


# ----------------------------
# Main
# ----------------------------
def main():
    ap = argparse.ArgumentParser()

    ap.add_argument("--ref_csv", required=True, help="reference CSV with x_m,y_m and optional v_mps, ld_m")
    ap.add_argument("--map_yaml", required=True, help="ROS map yaml (e.g., config/maps/Budapest_map.yaml)")
    ap.add_argument("--map_threshold", type=int, default=250, help="Obstacle threshold on grayscale (0~255)")
    ap.add_argument("--map_alpha", type=float, default=0.9, help="Map opacity")

    # Lookahead mode
    ap.add_argument("--ld_mode", choices=["speed", "fixed", "column"], default="speed",
                    help="speed: Ld=max(ld_min,ld_min+ld_kv*v_ref), fixed: ld_fixed, column: CSV ld_column")
    ap.add_argument("--ld_column", default="ld_m", help="CSV column name for per-waypoint lookahead when ld_mode=column")
    ap.add_argument("--ld_fixed", type=float, default=1.0, help="fixed lookahead when ld_mode=fixed")
    ap.add_argument("--ld_min", type=float, default=0.5)
    ap.add_argument("--ld_kv", type=float, default=0.25)

    # Vehicle / controller
    ap.add_argument("--wheelbase", type=float, default=0.245)
    ap.add_argument("--delta_max_deg", type=float, default=30.0)

    # Simulation time
    ap.add_argument("--dt", type=float, default=0.01)
    ap.add_argument("--t_end", type=float, default=80.0)
    ap.add_argument("--win", type=int, default=300)

    # Speed state + constraints
    ap.add_argument("--a_acc", type=float, default=2.0, help="max acceleration [m/s^2]")
    ap.add_argument("--a_brake", type=float, default=4.0, help="max braking decel [m/s^2] (positive)")
    ap.add_argument("--a_lat_max", type=float, default=7.5, help="max lateral acceleration [m/s^2]")
    ap.add_argument("--v_init", type=float, default=0.0, help="initial actual speed [m/s]")

    # Optional steering slowdown
    ap.add_argument("--use_steer_slowdown", action="store_true")
    ap.add_argument("--slowdown_gain", type=float, default=0.5)
    ap.add_argument("--v_floor", type=float, default=1.0)

    # Output
    ap.add_argument("--save_prefix", default="pp")
    ap.add_argument("--output_dir", default=None, help="Output directory (defaults to output/)")
    ap.add_argument("--print_every", type=int, default=500)

    args = ap.parse_args()

    # Determine output directory
    if args.output_dir:
        output_base = args.output_dir
    else:
        output_base = str(get_output_path())
    
    os.makedirs(output_base, exist_ok=True)
    os.makedirs(os.path.join(output_base, "plots"), exist_ok=True)
    os.makedirs(os.path.join(output_base, "diagnostics"), exist_ok=True)
    os.makedirs(os.path.join(output_base, "overlays"), exist_ok=True)

    # ----- load reference
    ref = pd.read_csv(args.ref_csv)

    if not {"x_m", "y_m"}.issubset(ref.columns):
        raise RuntimeError(f"[ERROR] {args.ref_csv} must contain x_m,y_m columns.")

    ref_xy = ref[["x_m", "y_m"]].values.astype(float)
    N = len(ref_xy)

    if N < 3:
        raise RuntimeError("[ERROR] Reference trajectory too short.")

    # reference speed
    if "v_mps" in ref.columns:
        ref_v = ref["v_mps"].values.astype(float)
    else:
        ref_v = np.ones(N, dtype=float) * 3.0

    # column lookahead (optional)
    if args.ld_mode == "column":
        if args.ld_column not in ref.columns:
            raise RuntimeError(f"[ERROR] ld_mode=column but column '{args.ld_column}' not found in {args.ref_csv}. "
                               f"Columns={list(ref.columns)}")
        ref_ld = ref[args.ld_column].values.astype(float)
    else:
        ref_ld = None

    delta_max = args.delta_max_deg * math.pi / 180.0

    print("[INFO] Loaded reference:", args.ref_csv, "N =", N)
    print("[INFO] ld_mode =", args.ld_mode)
    print("[INFO] map_yaml =", args.map_yaml)
    print("[INFO] output_dir =", output_base)

    # ----- init pose from first segment
    x0, y0 = ref_xy[0]
    theta0 = math.atan2(ref_xy[1][1] - ref_xy[0][1], ref_xy[1][0] - ref_xy[0][0])

    x, y, yaw = float(x0), float(y0), float(theta0)
    v_actual = float(args.v_init)

    # start index near first point
    i = int(np.argmin(np.linalg.norm(ref_xy - np.array([x, y]), axis=1)))

    # ----- logs (guaranteed diagnostics schema)
    t_log = []
    x_log, y_log, yaw_log = [], [], []
    idx_log, ld_log = [], []
    vref_log, vtarget_log, vactual_log = [], [], []
    cte_log, delta_log = [], []
    alpha_log = []

    # ----- simulate
    t = 0.0
    step = 0

    while t < args.t_end:
        pos = np.array([x, y], dtype=float)

        i = nearest_point_idx_window(pos, ref_xy, i0=i, win=args.win)

        # choose v_ref at nearest index
        v_ref = float(ref_v[i])

        # choose lookahead Ld
        if args.ld_mode == "speed":
            Ld = max(args.ld_min, args.ld_min + args.ld_kv * v_ref)
        elif args.ld_mode == "fixed":
            Ld = float(args.ld_fixed)
        else:
            Ld = float(ref_ld[i])
            if not np.isfinite(Ld) or Ld <= 1e-6:
                Ld = max(args.ld_min, args.ld_min + args.ld_kv * v_ref)

        # PP steering
        p_look, _ = lookahead_point_from_idx(ref_xy, i, Ld)
        delta, alpha = pure_pursuit_delta(x, y, yaw, p_look, args.wheelbase, Ld, delta_max)

        # v_target: start from v_ref
        v_target = v_ref

        # optional steering slowdown to v_target
        if args.use_steer_slowdown:
            steer_ratio = abs(delta) / max(1e-6, delta_max)
            v_target = v_target * (1.0 - args.slowdown_gain * steer_ratio)
            v_target = max(args.v_floor, v_target)

        # lateral acceleration constraint (cap v_target)
        v_lat_cap = lateral_speed_limit(args.wheelbase, delta, args.a_lat_max, v_cap=1e9)
        v_target = min(v_target, v_lat_cap)
        v_target = max(0.0, v_target)

        # actual speed state update (acc/brake limits)
        v_actual = step_speed(v_actual, v_target, args.a_acc, args.a_brake, args.dt)

        # pose update with v_actual
        x, y, yaw = step_bicycle_pose(x, y, yaw, v_actual, delta, args.wheelbase, args.dt)

        # CTE (nearest waypoint distance)
        cte = cte_to_nearest_waypoint(np.array([x, y]), ref_xy, i)

        # log
        t_log.append(t)
        x_log.append(x); y_log.append(y); yaw_log.append(yaw)
        idx_log.append(i); ld_log.append(Ld)
        vref_log.append(v_ref); vtarget_log.append(v_target); vactual_log.append(v_actual)
        cte_log.append(cte)
        delta_log.append(delta)
        alpha_log.append(alpha)

        if args.print_every > 0 and (step % args.print_every == 0):
            print(f"[step {step:06d}] t={t:6.2f} i={i:4d} "
                  f"v_ref={v_ref:5.2f} v_tgt={v_target:5.2f} v_act={v_actual:5.2f} "
                  f"Ld={Ld:4.2f} delta={delta*180/math.pi:6.2f}deg cte={cte:5.3f}")

        t += args.dt
        step += 1

    # ----- save diagnostics (guaranteed schema)
    diag = pd.DataFrame({
        "t": np.array(t_log, dtype=float),
        "x": np.array(x_log, dtype=float),
        "y": np.array(y_log, dtype=float),
        "yaw": np.array(yaw_log, dtype=float),
        "ref_idx": np.array(idx_log, dtype=int),
        "Ld": np.array(ld_log, dtype=float),
        "v_ref": np.array(vref_log, dtype=float),
        "v_target": np.array(vtarget_log, dtype=float),
        "v_actual": np.array(vactual_log, dtype=float),
        "cte": np.array(cte_log, dtype=float),
        "delta_rad": np.array(delta_log, dtype=float),
        "delta_deg": np.rad2deg(np.array(delta_log, dtype=float)),
        "alpha_rad": np.array(alpha_log, dtype=float),
    })
    diag_path = os.path.join(output_base, "diagnostics", f"{args.save_prefix}_diagnostics.csv")
    diag.to_csv(diag_path, index=False)

    # ----- plots (cte/steer/speed)
    save_series_plot(diag["cte"].values, "Cross-Track Error (CTE)", "Step", "CTE [m]",
                     os.path.join(output_base, "plots", f"{args.save_prefix}_cte.png"))
    save_series_plot(diag["delta_deg"].values, "Steering command", "Step", "Steering [deg]",
                     os.path.join(output_base, "plots", f"{args.save_prefix}_steer.png"))
    save_series_plot(diag["v_actual"].values, "Speed (actual)", "Step", "v_actual [m/s]",
                     os.path.join(output_base, "plots", f"{args.save_prefix}_speed.png"))

    # ----- overlay plots (map + raceline + pp)
    img, (res, ox, oy, oyaw), (H, W) = load_map_yaml_and_image(args.map_yaml)
    obs = (img < args.map_threshold).astype(np.uint8) * 255

    traj_sim = np.column_stack([diag["x"].values, diag["y"].values])

    def draw_overlay(flip_y: bool, suffix: str):
        fig = plt.figure(figsize=(8, 8))
        plt.imshow(obs, cmap="gray", origin="upper", alpha=args.map_alpha)

        ref_pix = world_to_pixel(ref_xy, res, ox, oy, oyaw, H, flip_y=flip_y)
        traj_pix = world_to_pixel(traj_sim, res, ox, oy, oyaw, H, flip_y=flip_y)

        plt.plot(ref_pix[:, 0], ref_pix[:, 1], "c--", linewidth=2.0, label="Raceline (ref)")
        plt.plot(traj_pix[:, 0], traj_pix[:, 1], "r", linewidth=2.0, label="PP tracking")

        plt.xlim([0, W - 1])
        plt.ylim([H - 1, 0])
        plt.legend()
        plt.title(f"Map + Raceline + PP tracking ({args.ld_mode}{suffix})")
        plt.tight_layout()
        out_png = os.path.join(output_base, "overlays", f"{args.save_prefix}_map_raceline_pp{suffix}.png")
        plt.savefig(out_png, dpi=220)
        plt.close(fig)
        return out_png

    out1 = draw_overlay(flip_y=False, suffix="")
    out2 = draw_overlay(flip_y=True, suffix="_FLIPY")

    print("[OK] Simulation finished")
    print(f"  output: {out1}")
    print(f"  output: {out2}")
    print(f"  diagnostics: {diag_path}")


if __name__ == "__main__":
    main()



