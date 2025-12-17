#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Generate centerline and time-optimal raceline from ROS occupancy map.

This script:
1. Extracts the track ribbon from the map
2. Computes the centerline via skeletonization
3. Optimizes a time-optimal raceline considering vehicle constraints

Usage:
  python generate_center_raceline.py \
    --map_yaml config/maps/Budapest_map.yaml \
    --vehicle_yaml config/vehicle/f1tenth_vehicle.yaml \
    --out_prefix Budapest
"""

from __future__ import annotations

import os
import sys
import math
import argparse
from dataclasses import dataclass
from typing import Tuple, List

import numpy as np
import pandas as pd
from PIL import Image
import yaml

from scipy import ndimage as ndi
from scipy.optimize import minimize
from skimage.morphology import binary_dilation, disk, skeletonize
from skimage.measure import label, regionprops

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# Add parent directory to path for imports
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from src.utils.vehicle_params import (
    load_vehicle_yaml, VehicleParams, SafetyParams, DynamicsParams, ProfileParams, SolverParams
)
from src.utils.paths import get_data_path, get_output_path


@dataclass
class MapMeta:
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float


def load_map_yaml(map_yaml: str) -> Tuple[str, MapMeta]:
    with open(map_yaml, "r") as f:
        y = yaml.safe_load(f)

    image_rel = y["image"]
    base_dir = os.path.dirname(os.path.abspath(map_yaml))
    image_path = image_rel if os.path.isabs(image_rel) else os.path.join(base_dir, image_rel)

    meta = MapMeta(
        resolution=float(y["resolution"]),
        origin_x=float(y["origin"][0]),
        origin_y=float(y["origin"][1]),
        origin_yaw=float(y["origin"][2]),
    )
    return image_path, meta


def load_grayscale(image_path: str) -> np.ndarray:
    return np.array(Image.open(image_path).convert("L"))


def pix_to_world(pix_xy: np.ndarray, meta: MapMeta, H: int) -> np.ndarray:
    col = pix_xy[:, 0]
    row = pix_xy[:, 1]
    xw = meta.origin_x + col * meta.resolution
    yw = meta.origin_y + (H - 1 - row) * meta.resolution
    return np.column_stack([xw, yw])


def extract_track_ribbon(img: np.ndarray, obs_threshold: int = 200, dilate_radius: int = 2) -> Tuple[np.ndarray, np.ndarray]:
    obs = img < obs_threshold
    obs_d = binary_dilation(obs, disk(dilate_radius))
    free = ~obs_d

    seed = np.zeros_like(free, dtype=bool)
    seed[0, :] |= free[0, :]
    seed[-1, :] |= free[-1, :]
    seed[:, 0] |= free[:, 0]
    seed[:, -1] |= free[:, -1]

    outside = ndi.binary_propagation(seed, mask=free)
    free_inside = free & (~outside)

    lbl = label(free_inside, connectivity=1)
    props = regionprops(lbl)
    if not props:
        raise RuntimeError("No inside free components found. Try increasing --dilate_radius or adjusting --obs_threshold.")

    dist_to_obs = ndi.distance_transform_edt(~obs_d)
    candidates = []
    for p in props:
        mask = (lbl == p.label)
        candidates.append((float(dist_to_obs[mask].mean()), p.area, p.label))
    candidates.sort(key=lambda x: x[0])

    track_label = candidates[0][2]
    track = (lbl == track_label)
    return track, obs_d


def resample_closed_polyline(points: np.ndarray, M: int) -> np.ndarray:
    pts = np.vstack([points, points[0]])
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    total = s[-1]
    if total < 1e-9:
        return np.repeat(points[:1], M, axis=0)

    t = np.linspace(0, total, M + 1)[:-1]
    out = np.zeros((M, 2), dtype=float)
    j = 0
    for i, ti in enumerate(t):
        while j < len(s) - 2 and s[j + 1] < ti:
            j += 1
        if abs(s[j + 1] - s[j]) < 1e-12:
            out[i] = pts[j]
        else:
            a = (ti - s[j]) / (s[j + 1] - s[j])
            out[i] = (1 - a) * pts[j] + a * pts[j + 1]
    return out


def ordered_cycle_from_degree2_skeleton(skel: np.ndarray) -> np.ndarray:
    H, W = skel.shape
    coords = np.argwhere(skel)
    skset = set(map(tuple, coords))
    if not skset:
        raise RuntimeError("Skeleton is empty (track extraction may have failed).")

    def neighbors8(r, c) -> List[Tuple[int, int]]:
        out = []
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                rr, cc = r + dr, c + dc
                if 0 <= rr < H and 0 <= cc < W and (rr, cc) in skset:
                    out.append((rr, cc))
        return out

    start = next(iter(skset))
    n0 = neighbors8(*start)
    if len(n0) < 1:
        raise RuntimeError("Skeleton start has no neighbors.")

    prev = start
    curr = n0[0]
    path = [start, curr]

    for _ in range(len(skset) + 10):
        if curr == start:
            break
        nn = neighbors8(*curr)
        if len(nn) < 2:
            raise RuntimeError("Non-degree-2 skeleton detected. Increase dilation or clean the map.")
        nxt = nn[0] if nn[0] != prev else nn[1]
        prev, curr = curr, nxt
        path.append(curr)

    if path[-1] != path[0]:
        raise RuntimeError("Failed to close skeleton loop.")

    cycle = path[:-1]
    return np.array([(c, r) for r, c in cycle], dtype=float)


def extract_centerline(track_mask: np.ndarray, n_points: int) -> np.ndarray:
    skel = skeletonize(track_mask)
    center_raw = ordered_cycle_from_degree2_skeleton(skel)
    return resample_closed_polyline(center_raw, n_points)


def compute_tangent_normal(P: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    P_prev = np.roll(P, 1, axis=0)
    P_next = np.roll(P, -1, axis=0)
    T = P_next - P_prev
    T /= (np.linalg.norm(T, axis=1, keepdims=True) + 1e-12)
    N = np.column_stack([-T[:, 1], T[:, 0]])
    return T, N


def curvature_discrete(P: np.ndarray) -> np.ndarray:
    P_prev = np.roll(P, 1, axis=0)
    P_next = np.roll(P, -1, axis=0)
    a = P - P_prev
    b = P_next - P
    la = np.linalg.norm(a, axis=1) + 1e-12
    lb = np.linalg.norm(b, axis=1) + 1e-12
    cross = a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]
    dot = a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1]
    theta = np.arctan2(cross / (la * lb), dot / (la * lb))
    ds = 0.5 * (la + lb)
    return theta / (ds + 1e-12)


def arc_lengths(P: np.ndarray) -> np.ndarray:
    return np.linalg.norm(np.roll(P, -1, axis=0) - P, axis=1)


def raycast_to_obstacle(obstacle_mask: np.ndarray, p: np.ndarray, dir_vec: np.ndarray,
                        step: float = 1.0, max_steps: int = 4000) -> float:
    x, y = float(p[0]), float(p[1])
    dx, dy = float(dir_vec[0]), float(dir_vec[1])
    H, W = obstacle_mask.shape
    dist = 0.0
    for _ in range(max_steps):
        x += dx * step
        y += dy * step
        dist += step
        c = int(round(x))
        r = int(round(y))
        if r < 0 or r >= H or c < 0 or c >= W:
            break
        if obstacle_mask[r, c]:
            break
    return dist


def compute_widths(center_pix: np.ndarray, normal_pix: np.ndarray, obstacle_mask: np.ndarray,
                   shrink_px: float) -> Tuple[np.ndarray, np.ndarray]:
    n = len(center_pix)
    wL = np.zeros(n)
    wR = np.zeros(n)
    for i in range(n):
        nv = normal_pix[i] / (np.linalg.norm(normal_pix[i]) + 1e-12)
        dL = raycast_to_obstacle(obstacle_mask, center_pix[i], +nv)
        dR = raycast_to_obstacle(obstacle_mask, center_pix[i], -nv)
        wL[i] = max(0.0, dL - shrink_px)
        wR[i] = max(0.0, dR - shrink_px)
    return wL, wR


def time_optimal_speed_profile(kappa: np.ndarray,
                               ds: np.ndarray,
                               a_lat_max: float,
                               a_acc_max: float,
                               a_brake_max: float,
                               v_global_max: float,
                               kappa_max_steer: float,
                               use_friction_ellipse: bool,
                               eps_kappa: float) -> np.ndarray:
    abs_k = np.abs(kappa) + eps_kappa
    infeasible = abs_k > (kappa_max_steer + 1e-12)

    v_curve = np.sqrt(a_lat_max / abs_k)
    v = np.minimum(v_curve, v_global_max).astype(float)
    v[infeasible] = 0.0

    # forward pass
    for i in range(len(v)):
        j = (i + 1) % len(v)
        if use_friction_ellipse:
            a_lat = min(a_lat_max, abs(kappa[i]) * v[i] * v[i])
            a_lon_avail = math.sqrt(max(0.0, a_lat_max * a_lat_max - a_lat * a_lat))
            a_acc_eff = min(a_acc_max, a_lon_avail)
        else:
            a_acc_eff = a_acc_max

        vj_max = math.sqrt(max(0.0, v[i] * v[i] + 2.0 * a_acc_eff * ds[i]))
        v[j] = min(v[j], vj_max)

    # backward pass
    for i in reversed(range(len(v))):
        j = (i + 1) % len(v)
        if use_friction_ellipse:
            a_lat = min(a_lat_max, abs(kappa[i]) * v[j] * v[j])
            a_lon_avail = math.sqrt(max(0.0, a_lat_max * a_lat_max - a_lat * a_lat))
            a_brake_eff = min(a_brake_max, a_lon_avail)
        else:
            a_brake_eff = a_brake_max

        vi_max = math.sqrt(max(0.0, v[j] * v[j] + 2.0 * a_brake_eff * ds[i]))
        v[i] = min(v[i], vi_max)

    return v


def optimize_raceline_timeoptimal(center_pix: np.ndarray,
                                  obstacle_mask: np.ndarray,
                                  meta: MapMeta,
                                  vp: VehicleParams,
                                  sp: SafetyParams,
                                  dp: DynamicsParams,
                                  pp: ProfileParams,
                                  sol: SolverParams) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    T, Nvec = compute_tangent_normal(center_pix)

    shrink_m = 0.5 * vp.width_m + sp.boundary_margin_m
    shrink_px = shrink_m / meta.resolution

    wL, wR = compute_widths(center_pix, Nvec, obstacle_mask, shrink_px=shrink_px)
    bounds = [(float(-wR[i]), float(wL[i])) for i in range(len(center_pix))]

    a_lat_max = dp.mu * dp.g
    kappa_max_steer = math.tan(vp.delta_max_rad) / vp.wheelbase_m  # 1/m

    # progress counter
    it = {"k": 0}

    def objective(d: np.ndarray) -> float:
        P = center_pix + d[:, None] * Nvec
        kappa_pix = curvature_discrete(P)
        ds_pix = arc_lengths(P)

        kappa_m = kappa_pix / meta.resolution
        ds_m = ds_pix * meta.resolution

        v = time_optimal_speed_profile(
            kappa=kappa_m,
            ds=ds_m,
            a_lat_max=a_lat_max,
            a_acc_max=dp.a_acc_max,
            a_brake_max=dp.a_brake_max,
            v_global_max=dp.v_global_max,
            kappa_max_steer=kappa_max_steer,
            use_friction_ellipse=pp.use_friction_ellipse,
            eps_kappa=pp.eps_kappa,
        )

        lap_time = float(np.sum(ds_m / np.maximum(v, pp.v_min)))

        dd = np.roll(d, -1) - 2.0 * d + np.roll(d, 1)
        smooth = float(np.sum(dd * dd))

        return lap_time + sol.lam_smooth * smooth

    def callback(_xk):
        it["k"] += 1
        if sol.print_every > 0 and (it["k"] % sol.print_every == 0):
            # evaluate current objective cheaply for logging
            val = objective(_xk)
            print(f"[opt] iter={it['k']:03d} obj={val:.3f}")

    d0 = np.zeros(len(center_pix), dtype=float)

    print(f"[info] Optimization start: n_points={len(center_pix)}, maxiter={sol.maxiter}")
    res = minimize(
        objective,
        d0,
        method="SLSQP",
        bounds=bounds,
        callback=callback,
        options={"maxiter": sol.maxiter, "ftol": sol.ftol, "disp": True},
    )
    print(f"[info] Optimization done: success={res.success}, status={res.status}, message={res.message}")

    d_star = res.x
    race_pix = center_pix + d_star[:, None] * Nvec

    kappa_m = curvature_discrete(race_pix) / meta.resolution
    ds_m = arc_lengths(race_pix) * meta.resolution
    v = time_optimal_speed_profile(
        kappa=kappa_m,
        ds=ds_m,
        a_lat_max=a_lat_max,
        a_acc_max=dp.a_acc_max,
        a_brake_max=dp.a_brake_max,
        v_global_max=dp.v_global_max,
        kappa_max_steer=kappa_max_steer,
        use_friction_ellipse=pp.use_friction_ellipse,
        eps_kappa=pp.eps_kappa,
    )
    return race_pix, v, kappa_m


def save_overlay_png(img: np.ndarray, center_pix: np.ndarray, race_pix: np.ndarray, out_png: str, downsample: int = 2):
    ds = max(1, int(downsample))
    img_ds = img[::ds, ::ds]
    c_ds = center_pix / ds
    r_ds = race_pix / ds

    plt.figure(figsize=(8, 8))
    plt.imshow(img_ds, cmap="gray")
    plt.plot(c_ds[:, 0], c_ds[:, 1], linewidth=1, label="centerline")
    plt.plot(r_ds[:, 0], r_ds[:, 1], linewidth=1, label="raceline (vehicle-aware)")
    plt.axis("off")
    plt.tight_layout()
    plt.savefig(out_png, dpi=220)
    plt.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map_yaml", required=True, help="Path to map YAML file")
    ap.add_argument("--vehicle_yaml", required=True, help="Path to vehicle YAML file")
    ap.add_argument("--out_prefix", default="track", help="Output file prefix")
    ap.add_argument("--output_dir", default=None, help="Output directory (defaults to data/racelines)")
    ap.add_argument("--obs_threshold", type=int, default=200)
    ap.add_argument("--dilate_radius", type=int, default=2)
    ap.add_argument("--quick", action="store_true", help="Fast sanity-check mode")
    args = ap.parse_args()

    # Determine output directory
    if args.output_dir:
        output_dir = args.output_dir
    else:
        output_dir = str(get_data_path("racelines"))
    
    os.makedirs(output_dir, exist_ok=True)
    overlay_dir = str(get_output_path("overlays"))
    os.makedirs(overlay_dir, exist_ok=True)

    print("[info] Loading yamls...")
    image_path, meta = load_map_yaml(args.map_yaml)
    vp, sp, dp, pp, sol = load_vehicle_yaml(args.vehicle_yaml)

    if args.quick:
        # quick mode: force lighter settings so user sees output immediately
        sol.n_points = min(sol.n_points, 300)
        sol.maxiter = min(sol.maxiter, 10)
        sol.ftol = max(sol.ftol, 1e-3)
        sol.print_every = 1
        print("[info] QUICK mode enabled (reduced n_points/maxiter).")

    print(f"[info] Map image: {image_path}")
    img = load_grayscale(image_path)
    H, W = img.shape
    print(f"[info] Image loaded: shape={img.shape}")

    print("[info] Extracting track ribbon...")
    track_mask, obs_mask = extract_track_ribbon(img, obs_threshold=args.obs_threshold, dilate_radius=args.dilate_radius)
    print(f"[info] Track extracted: pixels={int(track_mask.sum())}")

    print("[info] Extracting centerline...")
    center_pix = extract_centerline(track_mask, n_points=sol.n_points)
    print(f"[info] Centerline points: {len(center_pix)}")

    print("[info] Optimizing raceline...")
    race_pix, v_profile, kappa_m = optimize_raceline_timeoptimal(
        center_pix=center_pix,
        obstacle_mask=obs_mask,
        meta=meta,
        vp=vp,
        sp=sp,
        dp=dp,
        pp=pp,
        sol=sol,
    )

    center_world = pix_to_world(center_pix, meta, H)
    race_world = pix_to_world(race_pix, meta, H)

    T_r, _ = compute_tangent_normal(race_pix)
    theta = np.arctan2(T_r[:, 1], T_r[:, 0])

    center_csv = os.path.join(output_dir, f"{args.out_prefix}_centerline.csv")
    race_csv = os.path.join(output_dir, f"{args.out_prefix}_raceline_vehicleaware.csv")
    overlay_png = os.path.join(overlay_dir, f"{args.out_prefix}_overlay.png")

    print("[info] Saving outputs...")
    pd.DataFrame(center_world, columns=["x_m", "y_m"]).to_csv(center_csv, index=False)
    pd.DataFrame(
        {"x_m": race_world[:, 0], "y_m": race_world[:, 1], "theta_rad": theta, "kappa_1pm": kappa_m, "v_mps": v_profile}
    ).to_csv(race_csv, index=False)
    save_overlay_png(img, center_pix, race_pix, overlay_png, downsample=2)

    print(f"[OK] centerline: {center_csv}")
    print(f"[OK] raceline:   {race_csv}")
    print(f"[OK] overlay:    {overlay_png}")


if __name__ == "__main__":
    main()



