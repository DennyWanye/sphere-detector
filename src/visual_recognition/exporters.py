from __future__ import annotations

import csv
import json
import math
from pathlib import Path

from .models import DetectionResult, SphereCandidate

try:
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepLProp import BRepLProp_SLProps
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeSphere
    from OCP.BRepTools import BRepTools
    from OCP.BRepTopAdaptor import BRepTopAdaptor_FClass2d
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE, TopAbs_IN, TopAbs_ON
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    from OCP.XCAFApp import XCAFApp_Application
    from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_DocumentTool
    from OCP.gp import gp_Pnt, gp_Pnt2d
except ImportError:  # pragma: no cover
    STEPControl_Reader = None


PALETTE = [
    (230, 57, 70),
    (29, 53, 87),
    (69, 123, 157),
    (42, 157, 143),
    (241, 250, 238),
    (244, 162, 97),
    (233, 196, 106),
    (138, 201, 38),
]


def export_result(result: DetectionResult, output_dir: Path) -> dict[str, Path]:
    output_dir.mkdir(parents=True, exist_ok=True)
    base_name = result.input_file.stem
    point_cloud_dir = output_dir / "point_clouds"
    point_cloud_dir.mkdir(parents=True, exist_ok=True)
    review_dir = output_dir / "review"
    review_dir.mkdir(parents=True, exist_ok=True)
    for candidate in result.candidates:
        xyz_path = point_cloud_dir / f"{candidate.sphere_id}.xyz"
        _write_xyz_points(candidate.sampled_points, xyz_path)
    merged_xyz_path = review_dir / f"{base_name}.detected_spheres_merged.xyz"
    _write_xyz_points([point for candidate in result.candidates for point in candidate.sampled_points], merged_xyz_path)
    scene_overlay_step_path = review_dir / f"{base_name}.scene_overlay.step"
    _write_scene_overlay_step(result.input_file, result.candidates, scene_overlay_step_path)

    return {
        "point_cloud_dir": point_cloud_dir,
        "review_dir": review_dir,
        "base_name": Path(base_name),
        "merged_xyz": merged_xyz_path,
        "scene_overlay_step": scene_overlay_step_path,
    }


def _write_summary(result: DetectionResult, path: Path) -> None:
    payload = {
        "input_file": str(result.input_file),
        "candidate_count": len(result.candidates),
        "skipped_faces": result.skipped_faces,
        "parser_warnings": result.parser_warnings,
        "candidates": [
            {
                "sphere_id": candidate.sphere_id,
                "detection_method": candidate.detection_method,
                "surface_entity_id": candidate.surface.entity_id,
                "face_ids": candidate.face_ids,
                "center": list(candidate.surface.center),
                "axis": list(candidate.surface.axis),
                "ref_direction": list(candidate.surface.ref_direction),
                "radius": candidate.surface.radius,
                "coverage_ratio": candidate.coverage_ratio,
                "confidence": candidate.confidence,
                "adjacent_surface_types": candidate.adjacent_surface_types,
                "free_edge_ratio": candidate.free_edge_ratio,
                "normal_alignment": candidate.normal_alignment,
                "radial_error": candidate.radial_error,
                "boundary_vertex_count": len(candidate.vertex_points),
                "sampled_point_count": len(candidate.sampled_points),
                "faces": [
                    {
                        "face_id": face.face_id,
                        "area": face.area,
                        "coverage_ratio": face.coverage_ratio,
                        "sampled_point_count": len(face.sampled_points),
                        "adjacent_surface_types": face.adjacent_surface_types,
                        "edge_count": face.edge_count,
                        "free_edge_count": face.free_edge_count,
                        "normal_alignment": face.normal_alignment,
                        "radial_error": face.radial_error,
                    }
                    for face in candidate.faces
                ],
                "notes": candidate.notes,
            }
            for candidate in result.candidates
        ],
    }
    path.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")


def _write_candidate_csv(candidate: SphereCandidate, path: Path) -> None:
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["x", "y", "z", "sphere_id", "confidence"])
        for x, y, z in candidate.sampled_points:
            writer.writerow([f"{x:.6f}", f"{y:.6f}", f"{z:.6f}", candidate.sphere_id, f"{candidate.confidence:.4f}"])


def _write_candidate_ply(candidate: SphereCandidate, path: Path, color: tuple[int, int, int]) -> None:
    _write_ply_points(
        points=candidate.sampled_points,
        path=path,
        color_lookup=lambda _index: color,
    )


def _write_xyz_points(points: list[tuple[float, float, float]], path: Path) -> None:
    with path.open("w", encoding="utf-8") as handle:
        for x, y, z in points:
            handle.write(f"{x:.6f} {y:.6f} {z:.6f}\n")


def _write_merged_ply(candidates: list[SphereCandidate], path: Path) -> None:
    merged_points: list[tuple[float, float, float]] = []
    colors: list[tuple[int, int, int]] = []
    for index, candidate in enumerate(candidates):
        color = PALETTE[index % len(PALETTE)]
        merged_points.extend(candidate.sampled_points)
        colors.extend([color] * len(candidate.sampled_points))
    _write_ply_points(
        points=merged_points,
        path=path,
        color_lookup=lambda point_index: colors[point_index],
    )


def _write_ply_points(
    points: list[tuple[float, float, float]],
    path: Path,
    color_lookup,
) -> None:
    with path.open("w", encoding="utf-8") as handle:
        handle.write("ply\n")
        handle.write("format ascii 1.0\n")
        handle.write(f"element vertex {len(points)}\n")
        handle.write("property float x\n")
        handle.write("property float y\n")
        handle.write("property float z\n")
        handle.write("property uchar red\n")
        handle.write("property uchar green\n")
        handle.write("property uchar blue\n")
        handle.write("end_header\n")
        for index, (x, y, z) in enumerate(points):
            red, green, blue = color_lookup(index)
            handle.write(f"{x:.6f} {y:.6f} {z:.6f} {red} {green} {blue}\n")


def _write_centers_csv(candidates: list[SphereCandidate], path: Path) -> None:
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["sphere_id", "center_x", "center_y", "center_z", "radius", "coverage_ratio", "confidence"])
        for candidate in candidates:
            cx, cy, cz = candidate.surface.center
            writer.writerow(
                [
                    candidate.sphere_id,
                    f"{cx:.6f}",
                    f"{cy:.6f}",
                    f"{cz:.6f}",
                    f"{candidate.surface.radius:.6f}",
                    f"{candidate.coverage_ratio:.6f}",
                    f"{candidate.confidence:.4f}",
                ]
            )


def _write_model_context_ply(input_file: Path, path: Path) -> None:
    points = _sample_model_points(input_file, target_count_per_face=24)
    _write_ply_points(points=points, path=path, color_lookup=lambda _index: (170, 170, 170))


def _write_scene_overlay_ply(input_file: Path, candidates: list[SphereCandidate], path: Path) -> None:
    model_points = _sample_model_points(input_file, target_count_per_face=18)
    merged_points: list[tuple[float, float, float]] = model_points[:]
    colors: list[tuple[int, int, int]] = [(170, 170, 170)] * len(model_points)
    for index, candidate in enumerate(candidates):
        color = PALETTE[index % len(PALETTE)]
        merged_points.extend(candidate.sampled_points)
        colors.extend([color] * len(candidate.sampled_points))
    _write_ply_points(points=merged_points, path=path, color_lookup=lambda point_index: colors[point_index])


def _write_scene_overlay_step(input_file: Path, candidates: list[SphereCandidate], path: Path) -> None:
    if STEPControl_Reader is None:
        return
    reader = STEPControl_Reader()
    status = reader.ReadFile(str(input_file))
    if status != IFSelect_RetDone:
        return
    reader.TransferRoots()
    shape = reader.OneShape()

    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("scene_overlay"))
    app.NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)
    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    color_tool = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    base_label = shape_tool.AddShape(shape, False)
    color_tool.SetColor(base_label, Quantity_Color(0.78, 0.78, 0.78, Quantity_TOC_RGB), XCAFDoc_ColorGen)

    point_count = sum(len(candidate.sampled_points) for candidate in candidates)
    marker_radius = _estimate_step_marker_radius(candidates)
    if point_count > 800:
        step = max(1, point_count // 800)
    else:
        step = 1

    for candidate in candidates:
        for point in candidate.sampled_points[::step]:
            marker = BRepPrimAPI_MakeSphere(gp_Pnt(*point), marker_radius).Shape()
            marker_label = shape_tool.AddShape(marker, False)
            color_tool.SetColor(marker_label, Quantity_Color(1.0, 0.0, 0.0, Quantity_TOC_RGB), XCAFDoc_ColorGen)

    writer = STEPCAFControl_Writer()
    writer.SetColorMode(True)
    writer.SetNameMode(True)
    transferred = writer.Transfer(doc, STEPControl_AsIs)
    if not transferred:
        return
    write_status = writer.Write(str(path))
    if write_status != IFSelect_RetDone:
        return


def _estimate_step_marker_radius(candidates: list[SphereCandidate]) -> float:
    radii = [candidate.surface.radius for candidate in candidates if candidate.surface.radius > 0]
    if radii:
        return max(min(radii) * 0.03, 0.05)
    all_points = [point for candidate in candidates for point in candidate.sampled_points]
    if not all_points:
        return 0.05
    xs = [point[0] for point in all_points]
    ys = [point[1] for point in all_points]
    zs = [point[2] for point in all_points]
    span = max(max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs), 1.0)
    return span * 0.02


def _sample_model_points(input_file: Path, target_count_per_face: int) -> list[tuple[float, float, float]]:
    if STEPControl_Reader is None:
        return []
    reader = STEPControl_Reader()
    status = reader.ReadFile(str(input_file))
    if status != IFSelect_RetDone:
        return []
    reader.TransferRoots()
    shape = reader.OneShape()
    face_exp = TopExp_Explorer(shape, TopAbs_FACE)
    sampled: list[tuple[float, float, float]] = []
    while face_exp.More():
        face = TopoDS.Face_s(face_exp.Current())
        surface = BRepAdaptor_Surface(face)
        sampled.extend(_sample_face_surface_points(face, surface, target_count_per_face))
        face_exp.Next()
    return _deduplicate_points(sampled)


def _sample_face_surface_points(face, surface, target_count: int) -> list[tuple[float, float, float]]:
    u_min, u_max, v_min, v_max = BRepTools.UVBounds_s(face)
    u_span = max(u_max - u_min, 1e-6)
    v_span = max(v_max - v_min, 1e-6)
    aspect = u_span / v_span if v_span > 0 else 1.0
    rows = max(4, int(math.sqrt(target_count / max(aspect, 0.25))))
    cols = max(4, int(target_count / rows))
    classifier = BRepTopAdaptor_FClass2d(face, 1e-7)
    props = BRepLProp_SLProps(surface, 1, 1e-7)
    points: list[tuple[float, float, float]] = []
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
    return points


def _write_review_markdown(
    result: DetectionResult,
    path: Path,
    merged_ply_path: Path,
    model_context_ply_path: Path,
    scene_overlay_ply_path: Path,
    scene_overlay_step_path: Path,
    centers_csv_path: Path,
    candidate_ply_paths: list[Path],
) -> None:
    summary_name = f"{result.input_file.stem}.spheres.json"
    overlay_name = scene_overlay_ply_path.name
    merged_name = merged_ply_path.name
    lines = [
        "# Manual Review Pack",
        "",
        f"- Input file: `{result.input_file}`",
        f"- Candidate count: `{len(result.candidates)}`",
        f"- Summary file: `{summary_name}`",
        f"- Model context point cloud: `{model_context_ply_path}`",
        f"- Merged colored point cloud: `{merged_ply_path}`",
        f"- Merged XYZ point cloud: `{merged_ply_path.with_suffix('.xyz')}`",
        f"- Overlay scene point cloud: `{scene_overlay_ply_path}`",
        f"- Overlay scene STEP: `{scene_overlay_step_path}`",
        f"- Sphere centers table: `{centers_csv_path}`",
        "",
        "## Review Steps",
        "",
        f"1. Open `{overlay_name}` first to inspect the gray model context together with colored detected sphere regions.",
        "   If your CAD tool reads STEP colors more reliably than PLY, open the overlay STEP file and inspect the red marker points there.",
        "2. If needed, open the original STEP file in a CAD viewer for exact CAD context.",
        f"3. Open `{merged_name}` to inspect only the detected spherical regions.",
        "4. Open each per-sphere PLY to inspect one sphere instance at a time.",
        "5. Check whether the point cloud stays on the intended spherical region and does not spill onto cylinder, R-angle, or non-smooth interference structures.",
        "",
        "## Candidates",
        "",
        "| Sphere | Radius | Coverage | Confidence | Free Edge Ratio | Normal Alignment | PLY |",
        "| --- | ---: | ---: | ---: | ---: | ---: | --- |",
    ]
    for candidate, ply_path in zip(result.candidates, candidate_ply_paths):
        lines.append(
            f"| `{candidate.sphere_id}` | {candidate.surface.radius:.4f} | {candidate.coverage_ratio:.4f} | "
            f"{candidate.confidence:.4f} | {candidate.free_edge_ratio:.4f} | {candidate.normal_alignment:.4f} | "
            f"`{ply_path}` |"
        )
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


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
