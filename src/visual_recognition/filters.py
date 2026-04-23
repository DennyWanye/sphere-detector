from __future__ import annotations

import math

from .config import DEFAULT_CONFIG
from .models import SphereCandidate


def same_sphere_geometry(left: SphereCandidate, right: SphereCandidate) -> bool:
    radius_scale = max(left.surface.radius, right.surface.radius, 1.0)
    center_tolerance = radius_scale * 1e-4
    radius_tolerance = radius_scale * 1e-5
    dx = left.surface.center[0] - right.surface.center[0]
    dy = left.surface.center[1] - right.surface.center[1]
    dz = left.surface.center[2] - right.surface.center[2]
    center_distance = math.sqrt(dx * dx + dy * dy + dz * dz)
    radius_delta = abs(left.surface.radius - right.surface.radius)
    return center_distance <= center_tolerance and radius_delta <= radius_tolerance


def are_face_sets_adjacent(left: SphereCandidate, right: SphereCandidate) -> bool:
    right_face_ids = {face.face_id for face in right.faces}
    left_face_ids = {face.face_id for face in left.faces}
    for face in left.faces:
        if right_face_ids.intersection(face.adjacent_face_ids):
            return True
    for face in right.faces:
        if left_face_ids.intersection(face.adjacent_face_ids):
            return True
    return False


def should_merge_candidates(left: SphereCandidate, right: SphereCandidate) -> bool:
    return same_sphere_geometry(left, right) and are_face_sets_adjacent(left, right)


def estimate_confidence(candidate: SphereCandidate) -> float:
    face_score = min(len(candidate.faces) / 2.0, 1.0)
    coverage_score = min(max(candidate.coverage_ratio, 0.05), 1.0)
    sample_score = min(len(candidate.sampled_points) / 200.0, 1.0)
    adjacency_bonus = 0.1 if "Sphere" in candidate.adjacent_surface_types else 0.0
    normal_score = min(max(candidate.normal_alignment, 0.0), 1.0)
    radial_score = 1.0 - min(candidate.radial_error / max(candidate.surface.radius, 1e-6), 1.0)
    continuity_score = 1.0 - min(max(candidate.free_edge_ratio, 0.0), 1.0)
    score = (
        0.10
        + 0.12 * face_score
        + 0.16 * coverage_score
        + 0.12 * sample_score
        + 0.20 * normal_score
        + 0.15 * radial_score
        + 0.10 * continuity_score
        + adjacency_bonus
    )
    return round(min(score, 1.0), 4)


def build_notes(candidate: SphereCandidate) -> list[str]:
    notes: list[str] = []
    if len(candidate.faces) > 1:
        notes.append("Multiple spherical faces were merged into one sphere instance.")
    if "Cylinder" in candidate.adjacent_surface_types:
        notes.append("Adjacent cylindrical faces detected; kept because the underlying face type is spherical.")
    if candidate.coverage_ratio < DEFAULT_CONFIG.small_patch_warning_ratio:
        notes.append("Very small spherical patch; review as potential R-angle-like structure.")
    if candidate.free_edge_ratio > DEFAULT_CONFIG.max_free_edge_ratio:
        notes.append("High free-edge ratio indicates an isolated or open spherical patch.")
    if candidate.normal_alignment < DEFAULT_CONFIG.min_normal_alignment:
        notes.append("Normal-to-center alignment is weak; review as non-smooth or unstable spherical region.")
    return notes


def should_keep_candidate(candidate: SphereCandidate) -> tuple[bool, str | None]:
    cfg = DEFAULT_CONFIG
    is_adjacent_to_sphere = "Sphere" in candidate.adjacent_surface_types
    adj_set = set(candidate.adjacent_surface_types)
    non_sphere_surfaces = {"Plane", "Cylinder", "Cone", "Torus", "BSpline", "SurfaceOfRevolution", "SurfaceOfExtrusion"}

    if candidate.coverage_ratio < cfg.min_isolated_coverage_ratio and not is_adjacent_to_sphere:
        return False, "Dropped due to extremely small isolated spherical coverage."

    is_curvature_detected = candidate.detection_method == "occ_curvature"

    if candidate.surface.radius < cfg.tiny_fillet_radius and "BSpline" in adj_set and not is_curvature_detected:
        return False, "Dropped as micro-radius BSpline fillet."

    if is_adjacent_to_sphere:
        non_sphere_adj = adj_set - {"Sphere"}
        if candidate.coverage_ratio < cfg.sphere_adj_min_coverage:
            return False, "Dropped as low-coverage Sphere-adjacent patch (likely non-smooth interference)."
        if non_sphere_adj.issubset({"Torus", "BSpline"}) and candidate.surface.radius < 1.5:
            return False, "Dropped as Torus/BSpline-bounded spherical patch (non-smooth sphere interference)."

    if candidate.surface.radius < cfg.max_fillet_radius and not is_adjacent_to_sphere:
        has_bspline = "BSpline" in adj_set and not is_curvature_detected
        if has_bspline:
            threshold = cfg.fillet_like_coverage_ratio
        elif candidate.surface.radius > cfg.fillet_large_radius_threshold:
            threshold = cfg.fillet_large_radius_coverage
        else:
            threshold = cfg.fillet_no_bspline_coverage_ratio
        if candidate.coverage_ratio < threshold:
            return False, "Dropped as likely fillet/R-angle transition (small radius, low coverage)."

    if (
        candidate.coverage_ratio < cfg.fillet_like_coverage_ratio
        and not is_adjacent_to_sphere
        and adj_set.issubset(non_sphere_surfaces)
        and "BSpline" in adj_set
        and not is_curvature_detected
    ):
        return False, "Dropped as likely BSpline blend surface."

    if candidate.confidence < cfg.min_keep_confidence:
        return False, "Dropped due to low confidence."
    if candidate.normal_alignment < cfg.min_normal_alignment:
        return False, "Dropped due to weak normal-to-center alignment."
    if candidate.radial_error / max(candidate.surface.radius, 1e-6) > cfg.max_radial_error_ratio:
        return False, "Dropped due to excessive radial fitting error."
    return True, None
