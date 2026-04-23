from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path


@dataclass(slots=True)
class SphereFace:
    face_id: int
    area: float
    coverage_ratio: float
    sampled_points: list[tuple[float, float, float]] = field(default_factory=list)
    adjacent_surface_types: list[str] = field(default_factory=list)
    adjacent_face_ids: list[int] = field(default_factory=list)
    edge_count: int = 0
    free_edge_count: int = 0
    normal_alignment: float = 0.0
    radial_error: float = 0.0


@dataclass(slots=True)
class SphereSurface:
    entity_id: int
    placement_id: int
    radius: float
    center: tuple[float, float, float]
    axis: tuple[float, float, float]
    ref_direction: tuple[float, float, float]


@dataclass(slots=True)
class AdvancedFace:
    entity_id: int
    bound_ids: list[int]
    surface_id: int
    orientation: bool


@dataclass(slots=True)
class SphereCandidate:
    surface: SphereSurface
    face_ids: list[int] = field(default_factory=list)
    faces: list[SphereFace] = field(default_factory=list)
    vertex_points: list[tuple[float, float, float]] = field(default_factory=list)
    sampled_points: list[tuple[float, float, float]] = field(default_factory=list)
    coverage_ratio: float = 0.0
    confidence: float = 0.0
    notes: list[str] = field(default_factory=list)
    adjacent_surface_types: list[str] = field(default_factory=list)
    detection_method: str = "step_text"
    free_edge_ratio: float = 0.0
    normal_alignment: float = 0.0
    radial_error: float = 0.0

    @property
    def sphere_id(self) -> str:
        return f"sphere_{self.surface.entity_id}"


@dataclass(slots=True)
class DetectionResult:
    input_file: Path
    candidates: list[SphereCandidate]
    skipped_faces: int = 0
    parser_warnings: list[str] = field(default_factory=list)
