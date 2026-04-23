from __future__ import annotations

import math
from pathlib import Path

from .geometry import clamp, orthonormal_basis, point_from_angles, spherical_angles
from .models import DetectionResult, SphereCandidate
from . import occ_detector
from .step_parser import StepModel, parse_advanced_faces, parse_spherical_surfaces, parse_vertex_points


def detect_spheres(step_file: Path, points_per_candidate: int = 256) -> DetectionResult:
    if occ_detector.is_available():
        return occ_detector.detect_spheres(step_file, points_per_candidate=points_per_candidate)

    model = StepModel.from_file(step_file)
    surfaces = parse_spherical_surfaces(model)
    faces = parse_advanced_faces(model)

    candidates: list[SphereCandidate] = []
    parser_warnings: list[str] = []
    skipped_faces = 0

    for surface_id, surface in surfaces.items():
        surface_face_ids = [face_id for face_id, face in faces.items() if face.surface_id == surface_id]
        candidate = SphereCandidate(surface=surface, face_ids=surface_face_ids)

        for face_id in surface_face_ids:
            try:
                candidate.vertex_points.extend(parse_vertex_points(model, faces[face_id]))
            except Exception as exc:  # pragma: no cover - best effort parser path
                skipped_faces += 1
                parser_warnings.append(f"face #{face_id} vertex extraction failed: {exc}")

        candidate.vertex_points = _deduplicate_points(candidate.vertex_points)
        candidate.coverage_ratio = estimate_coverage_ratio(
            surface.radius,
            candidate.vertex_points,
            surface.center,
            surface.axis,
            surface.ref_direction,
        )
        candidate.confidence = estimate_confidence(candidate)
        candidate.notes = build_notes(candidate)
        candidate.sampled_points = sample_candidate(candidate, max(points_per_candidate, 64))
        candidates.append(candidate)

    candidates = merge_candidates(candidates)
    for candidate in candidates:
        candidate.coverage_ratio = estimate_coverage_ratio(
            candidate.surface.radius,
            candidate.vertex_points,
            candidate.surface.center,
            candidate.surface.axis,
            candidate.surface.ref_direction,
        )
        candidate.confidence = estimate_confidence(candidate)
        candidate.notes = build_notes(candidate)
        candidate.sampled_points = sample_candidate(candidate, max(points_per_candidate, 64))

    candidates.sort(key=lambda item: (item.surface.center[0], item.surface.center[1], item.surface.center[2]))
    return DetectionResult(
        input_file=step_file,
        candidates=candidates,
        skipped_faces=skipped_faces,
        parser_warnings=parser_warnings,
    )


def estimate_coverage_ratio(
    radius: float,
    vertex_points: list[tuple[float, float, float]],
    center: tuple[float, float, float],
    axis: tuple[float, float, float],
    ref_direction: tuple[float, float, float],
) -> float:
    if radius <= 0 or len(vertex_points) < 3:
        return 0.05 if vertex_points else 0.0
    # V1 uses boundary vertices to infer the angular spread of the spherical patch.
    basis = orthonormal_basis(axis, ref_direction)
    thetas: list[float] = []
    phis: list[float] = []
    for point in vertex_points:
        theta, phi = spherical_angles(point, center, basis)
        thetas.append(theta)
        phis.append(phi)
    theta_span = angular_span(thetas)
    phi_span = max(0.0, max(phis) - min(phis))
    estimated = clamp((theta_span / (2.0 * math.pi)) * (phi_span / math.pi) * 2.0, 0.02, 1.0)
    return estimated


def angular_span(angles: list[float]) -> float:
    if not angles:
        return 0.0
    normalized = sorted((angle + 2.0 * math.pi) % (2.0 * math.pi) for angle in angles)
    gaps = [
        normalized[(index + 1) % len(normalized)] - normalized[index]
        if index < len(normalized) - 1
        else normalized[0] + 2.0 * math.pi - normalized[index]
        for index in range(len(normalized))
    ]
    largest_gap = max(gaps) if gaps else 0.0
    return clamp(2.0 * math.pi - largest_gap, 0.0, 2.0 * math.pi)


def estimate_confidence(candidate: SphereCandidate) -> float:
    radius_score = 1.0 if candidate.surface.radius > 0 else 0.0
    vertex_score = clamp(len(candidate.vertex_points) / 12.0, 0.25, 1.0) if candidate.vertex_points else 0.15
    coverage_score = clamp(candidate.coverage_ratio, 0.15, 1.0)
    return round(0.45 * radius_score + 0.30 * vertex_score + 0.25 * coverage_score, 4)


def build_notes(candidate: SphereCandidate) -> list[str]:
    notes: list[str] = []
    if not candidate.vertex_points:
        notes.append("No boundary vertices were resolved from ADVANCED_FACE loops; sampled full sphere fallback.")
    elif candidate.coverage_ratio < 0.15:
        notes.append("Boundary vertex span is narrow; region may be a small partial sphere or under-trimmed estimate.")
    if len(candidate.face_ids) > 1:
        notes.append("Multiple ADVANCED_FACE entries were merged into one spherical instance.")
    return notes


def merge_candidates(candidates: list[SphereCandidate]) -> list[SphereCandidate]:
    merged: list[SphereCandidate] = []
    for candidate in candidates:
        matched = None
        for existing in merged:
            if same_sphere(existing, candidate):
                matched = existing
                break
        if matched is None:
            merged.append(candidate)
            continue
        matched.face_ids.extend(candidate.face_ids)
        matched.vertex_points.extend(candidate.vertex_points)
        matched.vertex_points = _deduplicate_points(matched.vertex_points)
        matched.notes.append(
            f"Merged with SPHERICAL_SURFACE #{candidate.surface.entity_id} based on center/radius equivalence."
        )
    return merged


def same_sphere(left: SphereCandidate, right: SphereCandidate) -> bool:
    center_tolerance = max(left.surface.radius, right.surface.radius) * 1e-4
    radius_tolerance = max(left.surface.radius, right.surface.radius) * 1e-5
    dx = left.surface.center[0] - right.surface.center[0]
    dy = left.surface.center[1] - right.surface.center[1]
    dz = left.surface.center[2] - right.surface.center[2]
    center_distance = math.sqrt(dx * dx + dy * dy + dz * dz)
    radius_delta = abs(left.surface.radius - right.surface.radius)
    return center_distance <= center_tolerance and radius_delta <= radius_tolerance


def sample_candidate(candidate: SphereCandidate, target_count: int) -> list[tuple[float, float, float]]:
    surface = candidate.surface
    basis = orthonormal_basis(surface.axis, surface.ref_direction)
    points = candidate.vertex_points
    if len(points) < 3:
        return sample_full_sphere(surface.center, surface.radius, basis, target_count)

    angles = [spherical_angles(point, surface.center, basis) for point in points]
    theta_values = [theta for theta, _ in angles]
    phi_values = [phi for _, phi in angles]
    theta_start, theta_end = angular_interval(theta_values)
    phi_min = min(phi_values)
    phi_max = max(phi_values)
    if phi_max - phi_min < 0.12:
        phi_min = max(-math.pi / 2.0, phi_min - 0.08)
        phi_max = min(math.pi / 2.0, phi_max + 0.08)

    return sample_patch(
        center=surface.center,
        radius=surface.radius,
        basis=basis,
        theta_start=theta_start,
        theta_end=theta_end,
        phi_min=phi_min,
        phi_max=phi_max,
        target_count=target_count,
    )


def angular_interval(angles: list[float]) -> tuple[float, float]:
    if not angles:
        return (-math.pi, math.pi)
    normalized = sorted((angle + 2.0 * math.pi) % (2.0 * math.pi) for angle in angles)
    gaps: list[tuple[float, int]] = []
    for index in range(len(normalized)):
        next_index = (index + 1) % len(normalized)
        next_value = normalized[next_index] if next_index else normalized[0] + 2.0 * math.pi
        gaps.append((next_value - normalized[index], index))
    _, max_gap_index = max(gaps)
    start = normalized[(max_gap_index + 1) % len(normalized)]
    end = normalized[max_gap_index]
    if end < start:
        end += 2.0 * math.pi
    return start, end


def sample_patch(
    center: tuple[float, float, float],
    radius: float,
    basis: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]],
    theta_start: float,
    theta_end: float,
    phi_min: float,
    phi_max: float,
    target_count: int,
) -> list[tuple[float, float, float]]:
    theta_span = max(theta_end - theta_start, 0.2)
    phi_span = max(phi_max - phi_min, 0.2)
    aspect = theta_span / phi_span
    rows = max(6, int(math.sqrt(target_count / max(aspect, 0.25))))
    cols = max(6, int(target_count / rows))
    sampled: list[tuple[float, float, float]] = []
    for row in range(rows):
        phi = phi_min + (phi_span * row / max(rows - 1, 1))
        for col in range(cols):
            theta = theta_start + (theta_span * col / max(cols - 1, 1))
            sampled.append(point_from_angles(center, radius, basis, theta, phi))
    return sampled


def sample_full_sphere(
    center: tuple[float, float, float],
    radius: float,
    basis: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]],
    target_count: int,
) -> list[tuple[float, float, float]]:
    rows = max(8, int(math.sqrt(target_count / 2.0)))
    cols = max(12, rows * 2)
    points: list[tuple[float, float, float]] = []
    for row in range(rows):
        phi = -math.pi / 2.0 + math.pi * row / max(rows - 1, 1)
        for col in range(cols):
            theta = 2.0 * math.pi * col / max(cols, 1)
            points.append(point_from_angles(center, radius, basis, theta, phi))
    return points


def _deduplicate_points(points: list[tuple[float, float, float]]) -> list[tuple[float, float, float]]:
    seen: set[tuple[float, float, float]] = set()
    deduplicated: list[tuple[float, float, float]] = []
    for point in points:
        key = (round(point[0], 6), round(point[1], 6), round(point[2], 6))
        if key in seen:
            continue
        seen.add(key)
        deduplicated.append(point)
    return deduplicated
