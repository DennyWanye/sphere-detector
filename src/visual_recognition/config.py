from __future__ import annotations

from dataclasses import dataclass


@dataclass(slots=True)
class DetectionConfig:
    points_per_candidate: int = 256
    min_isolated_coverage_ratio: float = 0.05
    small_patch_warning_ratio: float = 0.08
    fillet_like_coverage_ratio: float = 0.28
    min_keep_confidence: float = 0.45
    min_normal_alignment: float = 0.94
    max_radial_error_ratio: float = 0.015
    max_free_edge_ratio: float = 0.8
    max_fillet_radius: float = 1.0
    fillet_no_bspline_coverage_ratio: float = 0.12
    tiny_fillet_radius: float = 0.15
    sphere_adj_min_coverage: float = 0.08
    fillet_large_radius_threshold: float = 0.25
    fillet_large_radius_coverage: float = 0.13


DEFAULT_CONFIG = DetectionConfig()
