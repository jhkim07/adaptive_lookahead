#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Offline Adaptive Lookahead Label Assignment
(Map-based collision check using ROS occupancy map)

Implements Algorithm 1 from:
  Adaptive Lookahead Pure Pursuit (F1TENTH-style racing)

Input:
  - Raceline CSV:
      x_m, y_m, heading, v_mps
  - ROS map:
      *.yaml + *.png

Output:
  - Same CSV with:
      ld_m   (per-waypoint lookahead label)
"""

from dataclasses import dataclass
from typing import List, Optional, Literal
import math
import os
import sys

import numpy as np
import pandas as pd

# Add parent directory to path for imports
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from src.utils.map_loader import OccupancyMap
from src.utils.math_utils import wrap_to_pi
from src.utils.paths import get_data_path, get_output_path


# ============================================================
# Data structures
# ============================================================
@dataclass
class Waypoint:
    x: float
    y: float
    heading: float
    v_ref: float


@dataclass
class State:
    x: float
    y: float
    yaw: float
    v: float


ObjectiveType = Literal["VEL", "DEV", "CONVEX"]


# ============================================================
# Geometry helpers
# ============================================================
def nearest_index(W: List[Waypoint], x: float, y: float) -> int:
    d2 = [(w.x - x) ** 2 + (w.y - y) ** 2 for w in W]
    return int(np.argmin(d2))


def waypoint_ahead(W: List[Waypoint], i0: int, ld: float) -> int:
    acc = 0.0
    i = i0
    n = len(W)
    while acc < ld:
        j = (i + 1) % n
        acc += math.hypot(W[j].x - W[i].x, W[j].y - W[i].y)
        i = j
        if acc > 1e3:
            break
    return i


def cross_track_error(W: List[Waypoint], x: float, y: float) -> float:
    i = nearest_index(W, x, y)
    return math.hypot(W[i].x - x, W[i].y - y)


# ============================================================
# Kinematic Bicycle Simulator
# ============================================================
class KinematicBicycleSim:
    def __init__(self, L: float, dt: float, a_acc: float, a_brake: float):
        self.L = L
        self.dt = dt
        self.a_acc = a_acc
        self.a_brake = a_brake
        self.state: Optional[State] = None

    def spawn(self, s: State):
        self.state = State(s.x, s.y, s.yaw, s.v)

    def step(self, delta: float, v_target: float):
        s = self.state
        assert s is not None

        # longitudinal dynamics
        if v_target > s.v:
            s.v = min(v_target, s.v + self.a_acc * self.dt)
        else:
            s.v = max(v_target, s.v - self.a_brake * self.dt)

        # bicycle model
        yaw_rate = (s.v / self.L) * math.tan(delta)
        s.yaw = wrap_to_pi(s.yaw + yaw_rate * self.dt)
        s.x += s.v * math.cos(s.yaw) * self.dt
        s.y += s.v * math.sin(s.yaw) * self.dt


# ============================================================
# Pure Pursuit (Ackermann)
# ============================================================
def pure_pursuit(state: State, W: List[Waypoint], ld: float, L: float) -> float:
    i_near = nearest_index(W, state.x, state.y)
    i_goal = waypoint_ahead(W, i_near, ld)
    gx, gy = W[i_goal].x, W[i_goal].y

    alpha = wrap_to_pi(math.atan2(gy - state.y, gx - state.x) - state.yaw)
    return math.atan2(2.0 * L * math.sin(alpha), ld)


# ============================================================
# Objective
# ============================================================
def score(v_exit: float, delta: float, objective: ObjectiveType, beta: float) -> float:
    if objective == "VEL":
        return v_exit
    if objective == "DEV":
        return -delta
    # CONVEX
    return beta * v_exit - (1.0 - beta) * delta


# ============================================================
# Algorithm 1: Offline Lookahead Label Assignment
# ============================================================
def adaptive_lookahead_label_assignment(
    W: List[Waypoint],
    occ_map: OccupancyMap,
    L_candidates: List[float],
    objective: ObjectiveType,
    beta: float,
    wheelbase: float,
    steps_cap: int = 400,
    goal_tol: float = 0.3,
) -> List[float]:

    sim = KinematicBicycleSim(
        L=wheelbase,
        dt=0.02,
        a_acc=2.0,
        a_brake=4.0,
    )

    pi: List[float] = []
    T = State(W[0].x, W[0].y, W[0].heading, 0.0)

    for i in range(len(W)):
        best_ld = L_candidates[0]
        best_score = -1e9
        best_exit_state = None

        for ld in L_candidates:
            sim.spawn(T)
            delta_acc = 0.0

            i_near = nearest_index(W, T.x, T.y)
            i_goal = waypoint_ahead(W, i_near, ld)
            gx, gy = W[i_goal].x, W[i_goal].y

            crashed = False

            for _ in range(steps_cap):
                s = sim.state
                assert s is not None

                if occ_map.is_collision(s.x, s.y):
                    crashed = True
                    break

                if math.hypot(s.x - gx, s.y - gy) < goal_tol:
                    break

                delta = pure_pursuit(s, W, ld, wheelbase)
                sim.step(delta, W[i].v_ref)
                delta_acc += cross_track_error(W, s.x, s.y) * sim.dt

            if crashed:
                v_exit = 0.0
                delta = float("inf")
            else:
                v_exit = sim.state.v
                delta = delta_acc

            s_val = score(v_exit, delta, objective, beta)
            if s_val > best_score:
                best_score = s_val
                best_ld = ld
                best_exit_state = sim.state

        pi.append(best_ld)

        if best_exit_state is not None:
            T = State(best_exit_state.x, best_exit_state.y,
                      best_exit_state.yaw, best_exit_state.v)
        else:
            T = State(W[(i + 1) % len(W)].x,
                      W[(i + 1) % len(W)].y,
                      W[(i + 1) % len(W)].heading,
                      0.0)

    return pi


# ============================================================
# Entry point
# ============================================================
if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser()
    ap.add_argument("--in_csv", required=True, help="Input raceline CSV")
    ap.add_argument("--map_yaml", required=True, help="Map YAML file")
    ap.add_argument("--out_csv", required=True, help="Output CSV with ld_m column")
    ap.add_argument("--wheelbase", type=float, default=0.245)
    ap.add_argument("--objective", choices=["VEL", "DEV", "CONVEX"], default="CONVEX")
    ap.add_argument("--beta", type=float, default=0.6)
    ap.add_argument("--ld_candidates", nargs="+", type=float,
                    default=[0.6, 0.9, 1.2, 1.6, 2.0])
    args = ap.parse_args()

    print("[INFO] Loading raceline:", args.in_csv)
    df = pd.read_csv(args.in_csv)

    # --------------------------------------------------
    # Ensure heading exists (compute if missing)
    # --------------------------------------------------
    if "heading" not in df.columns:
        print("[INFO] heading column not found. Computing heading from x/y.")
        dx = np.roll(df["x_m"].values, -1) - df["x_m"].values
        dy = np.roll(df["y_m"].values, -1) - df["y_m"].values
        heading = np.arctan2(dy, dx)
        df["heading"] = heading

    W = [
        Waypoint(
            x=row.x_m,
            y=row.y_m,
            heading=row.heading,
            v_ref=row.v_mps,
        )
        for row in df.itertuples()
    ]

    occ_map = OccupancyMap(args.map_yaml)

    pi = adaptive_lookahead_label_assignment(
        W=W,
        occ_map=occ_map,
        L_candidates=args.ld_candidates,
        objective=args.objective,
        beta=args.beta,
        wheelbase=args.wheelbase,
    )

    df["ld_m"] = pi
    
    # Ensure output directory exists
    out_path = os.path.abspath(args.out_csv)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    
    df.to_csv(out_path, index=False)
    print("[OK] Adaptive lookahead labels saved to:", out_path)



