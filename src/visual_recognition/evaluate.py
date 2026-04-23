from __future__ import annotations

from pathlib import Path

from .detector import detect_spheres
from .exporters import export_result


def evaluate_directory(input_dir: Path, output_dir: Path, points_per_candidate: int = 256) -> Path:
    output_dir.mkdir(parents=True, exist_ok=True)
    cases = sorted(path for path in input_dir.rglob("*") if path.is_file() and path.suffix.lower() in {".stp", ".step"})

    for case in cases:
        relative_parent = case.relative_to(input_dir).parent
        case_output = output_dir / relative_parent / case.stem
        result = detect_spheres(case, points_per_candidate=points_per_candidate)
        export_result(result, case_output)
    return output_dir
