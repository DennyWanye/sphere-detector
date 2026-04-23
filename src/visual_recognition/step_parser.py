from __future__ import annotations

import re
from pathlib import Path

from .models import AdvancedFace, SphereSurface

ENTITY_RE = re.compile(r"#(?P<id>\d+)\s*=\s*(?P<body>.*?);", re.DOTALL)


class StepModel:
    def __init__(self, entities: dict[int, str]) -> None:
        self.entities = entities

    @classmethod
    def from_file(cls, path: Path) -> "StepModel":
        text = path.read_text(encoding="utf-8", errors="ignore")
        entities = {int(m.group("id")): _compact_body(m.group("body")) for m in ENTITY_RE.finditer(text)}
        return cls(entities)

    def get(self, entity_id: int) -> str:
        return self.entities[entity_id]

    def find_entities(self, keyword: str) -> dict[int, str]:
        return {entity_id: body for entity_id, body in self.entities.items() if keyword in body}


def _compact_body(body: str) -> str:
    return " ".join(body.replace("\n", " ").split())


def parse_reference_ids(text: str) -> list[int]:
    return [int(token[1:]) for token in re.findall(r"#\d+", text)]


def parse_float_triplet(body: str) -> tuple[float, float, float]:
    coords_match = re.search(
        r"\(\s*([-+0-9.Ee]+)\s*,\s*([-+0-9.Ee]+)\s*,\s*([-+0-9.Ee]+)\s*\)\s*\)?$",
        body,
    )
    if not coords_match:
        raise ValueError(f"Cannot parse triplet from {body}")
    return (
        float(coords_match.group(1)),
        float(coords_match.group(2)),
        float(coords_match.group(3)),
    )


def parse_cartesian_point(body: str) -> tuple[float, float, float]:
    return parse_float_triplet(body)


def parse_direction(body: str) -> tuple[float, float, float]:
    return parse_float_triplet(body)


def parse_axis2_placement(model: StepModel, entity_id: int) -> tuple[
    tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]
]:
    body = model.get(entity_id)
    refs = parse_reference_ids(body)
    if len(refs) < 3:
        raise ValueError(f"AXIS2_PLACEMENT_3D #{entity_id} missing references")
    center = parse_cartesian_point(model.get(refs[0]))
    axis = parse_direction(model.get(refs[1]))
    ref_direction = parse_direction(model.get(refs[2]))
    return center, axis, ref_direction


def parse_spherical_surfaces(model: StepModel) -> dict[int, SphereSurface]:
    surfaces: dict[int, SphereSurface] = {}
    for entity_id, body in model.find_entities("SPHERICAL_SURFACE").items():
        refs = parse_reference_ids(body)
        if not refs:
            continue
        placement_id = refs[0]
        radius_match = re.search(r"SPHERICAL_SURFACE\([^,]*,#\d+,([^)]+)\)", body)
        if not radius_match:
            continue
        radius = float(radius_match.group(1))
        center, axis, ref_direction = parse_axis2_placement(model, placement_id)
        surfaces[entity_id] = SphereSurface(
            entity_id=entity_id,
            placement_id=placement_id,
            radius=radius,
            center=center,
            axis=axis,
            ref_direction=ref_direction,
        )
    return surfaces


def parse_advanced_faces(model: StepModel) -> dict[int, AdvancedFace]:
    faces: dict[int, AdvancedFace] = {}
    pattern = re.compile(
        r"ADVANCED_FACE\([^,]*,\((?P<bounds>[^)]*)\),#(?P<surface>\d+),\.(?P<orientation>[TF])\.\)"
    )
    for entity_id, body in model.find_entities("ADVANCED_FACE").items():
        match = pattern.search(body)
        if not match:
            continue
        bound_ids = [int(token.strip()[1:]) for token in match.group("bounds").split(",") if token.strip()]
        faces[entity_id] = AdvancedFace(
            entity_id=entity_id,
            bound_ids=bound_ids,
            surface_id=int(match.group("surface")),
            orientation=match.group("orientation") == "T",
        )
    return faces


def parse_vertex_points(model: StepModel, face: AdvancedFace) -> list[tuple[float, float, float]]:
    vertices: list[tuple[float, float, float]] = []
    seen_point_ids: set[int] = set()
    for bound_id in face.bound_ids:
        bound_body = model.get(bound_id)
        refs = parse_reference_ids(bound_body)
        if not refs:
            continue
        loop_id = refs[0]
        loop_body = model.get(loop_id)
        edge_ids = parse_reference_ids(loop_body)
        for oriented_edge_id in edge_ids:
            oriented_edge_body = model.get(oriented_edge_id)
            oriented_refs = parse_reference_ids(oriented_edge_body)
            if not oriented_refs:
                continue
            edge_curve_id = oriented_refs[-1]
            edge_curve_body = model.get(edge_curve_id)
            edge_refs = parse_reference_ids(edge_curve_body)
            for vertex_id in edge_refs[:2]:
                vertex_body = model.get(vertex_id)
                vertex_refs = parse_reference_ids(vertex_body)
                if not vertex_refs:
                    continue
                point_id = vertex_refs[0]
                if point_id in seen_point_ids:
                    continue
                seen_point_ids.add(point_id)
                point = parse_cartesian_point(model.get(point_id))
                vertices.append(point)
    return vertices
