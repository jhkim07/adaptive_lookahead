#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Map loading utilities for ROS-style occupancy maps.
"""

import os
import math
from typing import Tuple

import numpy as np
import yaml
from PIL import Image


class OccupancyMap:
    """Occupancy map for collision checking."""
    
    def __init__(self, map_yaml: str, occ_thresh: int = 250):
        with open(map_yaml, "r") as f:
            y = yaml.safe_load(f)

        # resolve image path relative to yaml
        img_rel = y["image"]
        base_dir = os.path.dirname(os.path.abspath(map_yaml))
        img_path = img_rel if os.path.isabs(img_rel) else os.path.join(base_dir, img_rel)

        if not os.path.exists(img_path):
            raise FileNotFoundError(f"[ERROR] Map image not found: {img_path}")

        self.res = float(y["resolution"])
        self.ox = float(y["origin"][0])
        self.oy = float(y["origin"][1])
        self.oyaw = float(y["origin"][2])

        img = np.array(Image.open(img_path).convert("L"))
        self.H, self.W = img.shape
        self.occ = img
        self.thresh = occ_thresh

        print(f"[INFO] Map loaded: {img_path}, shape={img.shape}")

    def world_to_pixel(self, x: float, y: float) -> Tuple[int, int]:
        dx = x - self.ox
        dy = y - self.oy

        c = math.cos(-self.oyaw)
        s = math.sin(-self.oyaw)
        xr = c * dx - s * dy
        yr = s * dx + c * dy

        col = int(xr / self.res)
        row = int((self.H - 1) - (yr / self.res))
        return row, col

    def is_collision(self, x: float, y: float) -> bool:
        row, col = self.world_to_pixel(x, y)
        if row < 0 or row >= self.H or col < 0 or col >= self.W:
            return True
        return self.occ[row, col] < self.thresh


def load_map_yaml_and_image(map_yaml_path: str) -> Tuple[np.ndarray, Tuple[float, float, float, float], Tuple[int, int]]:
    """Load ROS map yaml and corresponding image.
    
    Returns:
        img: Grayscale image array
        (resolution, origin_x, origin_y, origin_yaw): Map metadata
        (H, W): Image dimensions
    """
    with open(map_yaml_path, "r") as f:
        y = yaml.safe_load(f)
    if y is None:
        raise RuntimeError(f"[ERROR] map yaml '{map_yaml_path}' is empty/invalid.")

    image_rel = y["image"]
    base_dir = os.path.dirname(os.path.abspath(map_yaml_path))
    image_path = image_rel if os.path.isabs(image_rel) else os.path.join(base_dir, image_rel)

    resolution = float(y["resolution"])
    origin_x = float(y["origin"][0])
    origin_y = float(y["origin"][1])
    origin_yaw = float(y["origin"][2])

    img = np.array(Image.open(image_path).convert("L"))
    H, W = img.shape
    return img, (resolution, origin_x, origin_y, origin_yaw), (H, W)


def world_to_pixel(xy_world: np.ndarray,
                   resolution: float, origin_x: float, origin_y: float, origin_yaw: float,
                   H: int, flip_y: bool = False) -> np.ndarray:
    """Convert world coordinates to pixel coordinates.
    
    Args:
        xy_world: Nx2 array of (x, y) world coordinates
        resolution: Map resolution (m/pixel)
        origin_x, origin_y, origin_yaw: Map origin
        H: Image height
        flip_y: Whether to flip y-axis
    
    Returns:
        Nx2 array of (col, row) pixel coordinates
    """
    # shift
    dx = xy_world[:, 0] - origin_x
    dy = xy_world[:, 1] - origin_y

    # rotate by -yaw
    c = math.cos(-origin_yaw)
    s = math.sin(-origin_yaw)
    xr = c * dx - s * dy
    yr = s * dx + c * dy

    col = xr / resolution
    row_from_bottom = yr / resolution  # y-up in world

    # world y-up -> image row-down
    row = (H - 1) - row_from_bottom

    # extra flip if needed
    if flip_y:
        row = (H - 1) - row

    return np.column_stack([col, row])



