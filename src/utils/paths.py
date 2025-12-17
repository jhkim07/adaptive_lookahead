#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Path utilities for the project.
Provides consistent access to project directories regardless of working directory.
"""

import os
from pathlib import Path
from typing import Optional


def get_project_root() -> Path:
    """Get the project root directory."""
    # This file is at src/utils/paths.py, so project root is 2 levels up
    return Path(__file__).parent.parent.parent.resolve()


def get_config_path(filename: Optional[str] = None) -> Path:
    """Get path to config directory or specific config file."""
    config_dir = get_project_root() / "config"
    if filename:
        return config_dir / filename
    return config_dir


def get_data_path(subdir: Optional[str] = None, filename: Optional[str] = None) -> Path:
    """Get path to data directory or specific data file.
    
    Args:
        subdir: Optional subdirectory (e.g., 'maps', 'racelines')
        filename: Optional filename
    """
    data_dir = get_project_root() / "data"
    if subdir:
        data_dir = data_dir / subdir
    if filename:
        return data_dir / filename
    return data_dir


def get_output_path(subdir: Optional[str] = None, filename: Optional[str] = None) -> Path:
    """Get path to output directory or specific output file.
    
    Args:
        subdir: Optional subdirectory (e.g., 'plots', 'diagnostics', 'overlays')
        filename: Optional filename
    """
    output_dir = get_project_root() / "output"
    if subdir:
        output_dir = output_dir / subdir
    # Create directory if it doesn't exist
    output_dir.mkdir(parents=True, exist_ok=True)
    if filename:
        return output_dir / filename
    return output_dir


def resolve_path(path: str, base_dir: Optional[Path] = None) -> Path:
    """Resolve a path that might be relative or absolute.
    
    Args:
        path: Path string (absolute or relative)
        base_dir: Base directory for relative paths (defaults to project root)
    """
    p = Path(path)
    if p.is_absolute():
        return p
    if base_dir is None:
        base_dir = get_project_root()
    return (base_dir / p).resolve()



