from __future__ import annotations

import math
from pathlib import Path

from .config import DEFAULT_CONFIG
from .filters import build_notes, estimate_confidence, should_keep_candidate, should_merge_candidates
from .models import DetectionResult, SphereCandidate, SphereFace, SphereSurface

try:
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepGProp import BRepGProp
    from OCP.BRepLProp import BRepLProp_SLProps
    from OCP.BRepTools import BRepTools
    from OCP.BRepTopAdaptor import BRepTopAdaptor_FClass2d
    from OCP.GProp import GProp_GProps
    from OCP.GeomAbs import GeomAbs_BSplineSurface, GeomAbs_Cylinder, GeomAbs_Sphere, GeomAbs_SurfaceOfRevolution
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPControl import STEPControl_Reader
    from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_IN, TopAbs_ON
    from OCP.TopExp import TopExp, TopExp_Explorer
    from OCP.TopTools import TopTools_IndexedDataMapOfShapeListOfShape, TopTools_IndexedMapOfShape
    from OCP.TopoDS import TopoDS
    from OCP.gp import gp_Pnt2d
except ImportError:  # pragma: no cover
    STEPControl_Reader = None


SURFACE_NAMES = {
    0: "Plane",
    1: "Cylinder",
    2: "Cone",
    3: "Sphere",
    4: "Torus",
    5: "Bezier",
    6: "BSpline",
    7: "SurfaceOfRevolution",
    8: "SurfaceOfExtrusion",
    9: "Offset",
    10: "Other",
}


def is_available() -> bool:
    return STEPControl_Reader is not None


def detect_spheres(step_file: Path, points_per_candidate: int = 256) -> DetectionResult:
    if not is_available():  # pragma: no cover
        raise RuntimeError("OCP is not available")

    reader = STEPControl_Reader()
    status = reader.ReadFile(str(step_file))
    if status != IFSelect_RetDone:
        raise RuntimeError(f"Failed to read STEP file: {step_file}")
    reader.TransferRoots()
    shape = reader.OneShape()

    face_map = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, TopAbs_FACE, face_map)
    edge_face_map = TopTools_IndexedDataMapOfShapeListOfShape()
    TopExp.MapShapesAndAncestors_s(shape, TopAbs_EDGE, TopAbs_FACE, edge_face_map)

    candidates: list[SphereCandidate] = []
    for face_index in range(1, face_map.Extent() + 1):
        face = TopoDS.Face_s(face_map.FindKey(face_index))
        surface = BRepAdaptor_Surface(face)
        if surface.GetType() != GeomAbs_Sphere:
            continue

        sphere = surface.Sphere()
        position = sphere.Position()
        location = position.Location()
        direction = position.Direction()
        x_direction = position.XDirection()
        radius = sphere.Radius()

        area = _surface_area(face)
        coverage_ratio = area / (4.0 * math.pi * radius * radius) if radius > 0 else 0.0
        edge_count, free_edge_count = _edge_statistics(face, edge_face_map)
        sampled_points, normal_alignment, radial_error = _sample_face_geometry(
            face,
            surface,
            (location.X(), location.Y(), location.Z()),
            radius,
            max(64, points_per_candidate // 2),
        )
        adjacent_surface_types, adjacent_face_ids = _collect_adjacent_face_info(face, face_index, edge_face_map, face_map)

        candidate = SphereCandidate(
            surface=SphereSurface(
                entity_id=face_index,
                placement_id=face_index,
                radius=radius,
                center=(location.X(), location.Y(), location.Z()),
                axis=(direction.X(), direction.Y(), direction.Z()),
                ref_direction=(x_direction.X(), x_direction.Y(), x_direction.Z()),
            ),
            face_ids=[face_index],
            faces=[
                SphereFace(
                    face_id=face_index,
                    area=area,
                    coverage_ratio=coverage_ratio,
                    sampled_points=sampled_points,
                    adjacent_surface_types=adjacent_surface_types,
                    adjacent_face_ids=adjacent_face_ids,
                    edge_count=edge_count,
                    free_edge_count=free_edge_count,
                    normal_alignment=normal_alignment,
                    radial_error=radial_error,
                )
            ],
            sampled_points=sampled_points[:],
            coverage_ratio=coverage_ratio,
            adjacent_surface_types=adjacent_surface_types[:],
            detection_method="occ_brep",
            free_edge_ratio=(free_edge_count / edge_count) if edge_count else 0.0,
            normal_alignment=normal_alignment,
            radial_error=radial_error,
        )
        candidates.append(candidate)

    curvature_candidates = _detect_curvature_spheres(face_map, edge_face_map, points_per_candidate)
    candidates.extend(curvature_candidates)

    merged = _merge_candidates(candidates)
    filtered = _filter_candidates(merged)

    return DetectionResult(input_file=step_file, candidates=filtered, skipped_faces=0, parser_warnings=[])


def _surface_area(face) -> float:
    props = GProp_GProps()
    BRepGProp.SurfaceProperties_s(face, props)
    return props.Mass()


def _collect_adjacent_face_info(
    face,
    face_index: int,
    edge_face_map: TopTools_IndexedDataMapOfShapeListOfShape,
    face_map: TopTools_IndexedMapOfShape,
) -> tuple[list[str], list[int]]:
    adjacent_types: list[str] = []
    adjacent_face_ids: list[int] = []
    edge_exp = TopExp_Explorer(face, TopAbs_EDGE)
    while edge_exp.More():
        edge = edge_exp.Current()
        for other_shape in edge_face_map.FindFromKey(edge):
            other_face = TopoDS.Face_s(other_shape)
            if other_face.IsSame(face):
                continue
            surface_type = int(BRepAdaptor_Surface(other_face).GetType())
            adjacent_types.append(SURFACE_NAMES.get(surface_type, str(surface_type)))
            adjacent_face_ids.append(face_map.FindIndex(other_face))
        edge_exp.Next()
    return sorted(set(adjacent_types)), sorted(set(face_id for face_id in adjacent_face_ids if face_id != face_index))


def _sample_face_geometry(
    face,
    surface: BRepAdaptor_Surface,
    center: tuple[float, float, float],
    radius: float,
    target_count: int,
) -> tuple[list[tuple[float, float, float]], float, float]:
    u_min, u_max, v_min, v_max = BRepTools.UVBounds_s(face)
    u_span = max(u_max - u_min, 1e-6)
    v_span = max(v_max - v_min, 1e-6)
    aspect = u_span / v_span if v_span > 0 else 1.0
    rows = max(8, int(math.sqrt(target_count / max(aspect, 0.25))))
    cols = max(8, int(target_count / rows))
    classifier = BRepTopAdaptor_FClass2d(face, 1e-7)
    props = BRepLProp_SLProps(surface, 1, 1e-7)

    points: list[tuple[float, float, float]] = []
    normal_alignments: list[float] = []
    radial_errors: list[float] = []
    for row in range(rows):
        v = v_min + v_span * row / max(rows - 1, 1)
        for col in range(cols):
            u = u_min + u_span * col / max(cols - 1, 1)
            state = classifier.Perform(gp_Pnt2d(u, v))
            if state not in (TopAbs_IN, TopAbs_ON):
                continue
            props.SetParameters(u, v)
            point = props.Value()
            points.append((point.X(), point.Y(), point.Z()))
            if props.IsNormalDefined():
                normal = props.Normal()
                px, py, pz = point.X(), point.Y(), point.Z()
                rx = px - center[0]
                ry = py - center[1]
                rz = pz - center[2]
                radial_norm = math.sqrt(rx * rx + ry * ry + rz * rz)
                if radial_norm > 0:
                    nx, ny, nz = normal.X(), normal.Y(), normal.Z()
                    normal_norm = math.sqrt(nx * nx + ny * ny + nz * nz)
                    if normal_norm > 0:
                        alignment = abs((nx * rx + ny * ry + nz * rz) / (normal_norm * radial_norm))
                        normal_alignments.append(alignment)
                radial_errors.append(abs(radial_norm - radius))
    deduplicated = _deduplicate_points(points)
    normal_alignment = sum(normal_alignments) / len(normal_alignments) if normal_alignments else 0.0
    radial_error = sum(radial_errors) / len(radial_errors) if radial_errors else 0.0
    return deduplicated, normal_alignment, radial_error


def _edge_statistics(face, edge_face_map: TopTools_IndexedDataMapOfShapeListOfShape) -> tuple[int, int]:
    edge_count = 0
    free_edge_count = 0
    edge_exp = TopExp_Explorer(face, TopAbs_EDGE)
    while edge_exp.More():
        edge_count += 1
        shared_faces = 0
        edge = edge_exp.Current()
        for other_shape in edge_face_map.FindFromKey(edge):
            other_face = TopoDS.Face_s(other_shape)
            if other_face.IsSame(face):
                continue
            shared_faces += 1
        if shared_faces == 0:
            free_edge_count += 1
        edge_exp.Next()
    return edge_count, free_edge_count


def _detect_curvature_spheres(
    face_map: TopTools_IndexedMapOfShape,
    edge_face_map: TopTools_IndexedDataMapOfShapeListOfShape,
    points_per_candidate: int,
) -> list[SphereCandidate]:
    candidates: list[SphereCandidate] = []
    for face_index in range(1, face_map.Extent() + 1):
        face = TopoDS.Face_s(face_map.FindKey(face_index))
        surface = BRepAdaptor_Surface(face)
        surface_type = surface.GetType()
        if surface_type == GeomAbs_Sphere:
            continue
        if surface_type not in (GeomAbs_BSplineSurface, GeomAbs_SurfaceOfRevolution):
            continue
        result = _check_spherical_curvature(face, surface)
        if result is None:
            continue
        center, radius = result
        area = _surface_area(face)
        coverage_ratio = area / (4.0 * math.pi * radius * radius) if radius > 0 else 0.0
        sampled_points, normal_alignment, radial_error = _sample_face_geometry(
            face, surface, center, radius, max(64, points_per_candidate // 2),
        )
        edge_count, free_edge_count = _edge_statistics(face, edge_face_map)
        adjacent_surface_types, adjacent_face_ids = _collect_adjacent_face_info(
            face, face_index, edge_face_map, face_map,
        )
        candidate = SphereCandidate(
            surface=SphereSurface(
                entity_id=face_index,
                placement_id=face_index,
                radius=radius,
                center=center,
                axis=(0.0, 0.0, 1.0),
                ref_direction=(1.0, 0.0, 0.0),
            ),
            face_ids=[face_index],
            faces=[SphereFace(
                face_id=face_index,
                area=area,
                coverage_ratio=coverage_ratio,
                sampled_points=sampled_points,
                adjacent_surface_types=adjacent_surface_types,
                adjacent_face_ids=adjacent_face_ids,
                edge_count=edge_count,
                free_edge_count=free_edge_count,
                normal_alignment=normal_alignment,
                radial_error=radial_error,
            )],
            sampled_points=sampled_points[:],
            coverage_ratio=coverage_ratio,
            adjacent_surface_types=adjacent_surface_types[:],
            detection_method="occ_curvature",
            free_edge_ratio=(free_edge_count / edge_count) if edge_count else 0.0,
            normal_alignment=normal_alignment,
            radial_error=radial_error,
        )
        candidates.append(candidate)
    return candidates


def _check_spherical_curvature(face, surface: BRepAdaptor_Surface, num_samples: int = 25):
    u_min, u_max, v_min, v_max = BRepTools.UVBounds_s(face)
    u_span = max(u_max - u_min, 1e-6)
    v_span = max(v_max - v_min, 1e-6)
    props = BRepLProp_SLProps(surface, 2, 1e-7)
    classifier = BRepTopAdaptor_FClass2d(face, 1e-7)
    curvatures: list[float] = []
    points_3d: list[tuple[float, float, float]] = []
    rows = max(4, int(math.sqrt(num_samples)))
    cols = rows
    for row in range(rows):
        v = v_min + v_span * (row + 0.5) / rows
        for col in range(cols):
            u = u_min + u_span * (col + 0.5) / cols
            state = classifier.Perform(gp_Pnt2d(u, v))
            if state not in (TopAbs_IN, TopAbs_ON):
                continue
            props.SetParameters(u, v)
            if not props.IsCurvatureDefined():
                return None
            k1 = props.MaxCurvature()
            k2 = props.MinCurvature()
            if abs(k1) < 1e-10 or abs(k2) < 1e-10:
                return None
            if (k1 > 0) != (k2 > 0):
                return None
            ratio = min(abs(k1), abs(k2)) / max(abs(k1), abs(k2))
            if ratio < 0.85:
                return None
            curvatures.append(abs((k1 + k2) / 2.0))
            point = props.Value()
            points_3d.append((point.X(), point.Y(), point.Z()))
    if len(curvatures) < 4 or len(points_3d) < 4:
        return None
    mean_k = sum(curvatures) / len(curvatures)
    for k in curvatures:
        if abs(k - mean_k) / mean_k > 0.1:
            return None
    fit = _fit_sphere_lsq(points_3d)
    if fit is None:
        return None
    center, radius = fit
    for p in points_3d:
        dist = math.sqrt((p[0] - center[0]) ** 2 + (p[1] - center[1]) ** 2 + (p[2] - center[2]) ** 2)
        if abs(dist - radius) / radius > 0.05:
            return None
    return center, radius


def _fit_sphere_lsq(
    points: list[tuple[float, float, float]],
) -> tuple[tuple[float, float, float], float] | None:
    n = len(points)
    if n < 4:
        return None
    ata = [[0.0] * 4 for _ in range(4)]
    atb = [0.0] * 4
    for x, y, z in points:
        a_row = [2.0 * x, 2.0 * y, 2.0 * z, 1.0]
        bi = x * x + y * y + z * z
        for i in range(4):
            for j in range(4):
                ata[i][j] += a_row[i] * a_row[j]
            atb[i] += a_row[i] * bi
    mat = [ata[i][:] + [atb[i]] for i in range(4)]
    for col in range(4):
        max_val = abs(mat[col][col])
        max_row = col
        for row in range(col + 1, 4):
            if abs(mat[row][col]) > max_val:
                max_val = abs(mat[row][col])
                max_row = row
        if max_val < 1e-12:
            return None
        mat[col], mat[max_row] = mat[max_row], mat[col]
        for row in range(col + 1, 4):
            factor = mat[row][col] / mat[col][col]
            for j in range(col, 5):
                mat[row][j] -= factor * mat[col][j]
    x = [0.0] * 4
    for i in range(3, -1, -1):
        x[i] = mat[i][4]
        for j in range(i + 1, 4):
            x[i] -= mat[i][j] * x[j]
        x[i] /= mat[i][i]
    cx, cy, cz, d = x
    r_sq = d + cx * cx + cy * cy + cz * cz
    if r_sq <= 0:
        return None
    return (cx, cy, cz), math.sqrt(r_sq)


def _merge_candidates(candidates: list[SphereCandidate]) -> list[SphereCandidate]:
    merged: list[SphereCandidate] = []
    for candidate in candidates:
        existing = next((item for item in merged if should_merge_candidates(item, candidate)), None)
        if existing is None:
            merged.append(candidate)
            continue
        existing.face_ids.extend(candidate.face_ids)
        existing.faces.extend(candidate.faces)
        existing.sampled_points.extend(candidate.sampled_points)
        existing.sampled_points = _deduplicate_points(existing.sampled_points)
        existing.adjacent_surface_types = sorted(set(existing.adjacent_surface_types + candidate.adjacent_surface_types))
    for candidate in merged:
        total_area = sum(face.area for face in candidate.faces)
        full_area = 4.0 * math.pi * candidate.surface.radius * candidate.surface.radius
        candidate.coverage_ratio = total_area / full_area if full_area > 0 else 0.0
        total_edges = sum(face.edge_count for face in candidate.faces)
        total_free_edges = sum(face.free_edge_count for face in candidate.faces)
        candidate.free_edge_ratio = total_free_edges / total_edges if total_edges else 0.0
        candidate.normal_alignment = (
            sum(face.normal_alignment for face in candidate.faces) / len(candidate.faces) if candidate.faces else 0.0
        )
        candidate.radial_error = sum(face.radial_error for face in candidate.faces) / len(candidate.faces) if candidate.faces else 0.0
        candidate.confidence = estimate_confidence(candidate)
        candidate.notes = build_notes(candidate)
    return merged


def _filter_candidates(candidates: list[SphereCandidate]) -> list[SphereCandidate]:
    filtered: list[SphereCandidate] = []
    for candidate in candidates:
        keep, reason = should_keep_candidate(candidate)
        if not keep:
            if reason:
                candidate.notes.append(reason)
            continue
        filtered.append(candidate)
    return filtered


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
