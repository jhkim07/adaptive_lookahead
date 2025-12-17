#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Vehicle parameter loading utilities.
"""

import math
from dataclasses import dataclass
from typing import Tuple

import yaml


@dataclass
class VehicleParams:
    width_m: float
    wheelbase_m: float
    delta_max_rad: float


@dataclass
class SafetyParams:
    boundary_margin_m: float


@dataclass
class DynamicsParams:
    mu: float
    g: float
    a_acc_max: float
    a_brake_max: float
    v_global_max: float


@dataclass
class ProfileParams:
    use_friction_ellipse: bool
    v_min: float
    eps_kappa: float


@dataclass
class SolverParams:
    n_points: int
    maxiter: int
    ftol: float
    lam_smooth: float
    print_every: int


def load_vehicle_yaml(vehicle_yaml: str) -> Tuple[VehicleParams, SafetyParams, DynamicsParams, ProfileParams, SolverParams]:
    """Load vehicle parameters from YAML file.
    
    Returns:
        Tuple of (VehicleParams, SafetyParams, DynamicsParams, ProfileParams, SolverParams)
    """
    with open(vehicle_yaml, "r") as f:
        y = yaml.safe_load(f)

    veh = y["vehicle"]
    safety = y.get("safety", {})
    dyn = y["dynamics"]
    prof = y.get("profile", {})
    sol = y.get("solver", {})

    vp = VehicleParams(
        width_m=float(veh["width_m"]),
        wheelbase_m=float(veh["wheelbase_m"]),
        delta_max_rad=float(veh["delta_max_deg"]) * math.pi / 180.0,
    )
    sp = SafetyParams(boundary_margin_m=float(safety.get("boundary_margin_m", 0.05)))
    dp = DynamicsParams(
        mu=float(dyn["mu"]),
        g=float(dyn.get("g", 9.81)),
        a_acc_max=float(dyn["a_acc_max"]),
        a_brake_max=float(dyn["a_brake_max"]),
        v_global_max=float(dyn["v_global_max"]),
    )
    pp = ProfileParams(
        use_friction_ellipse=bool(prof.get("use_friction_ellipse", True)),
        v_min=float(prof.get("v_min", 0.3)),
        eps_kappa=float(prof.get("eps_kappa", 1.0e-6)),
    )
    sp_solver = SolverParams(
        n_points=int(sol.get("n_points", 600)),
        maxiter=int(sol.get("maxiter", 60)),
        ftol=float(sol.get("ftol", 1.0e-4)),
        lam_smooth=float(sol.get("lam_smooth", 1.0e-2)),
        print_every=int(sol.get("print_every", 5)),
    )
    return vp, sp, dp, pp, sp_solver



