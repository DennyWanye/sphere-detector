from __future__ import annotations

import argparse
from pathlib import Path

from .benchmark import run_benchmark, write_benchmark_report
from .evaluate import evaluate_directory
from .detector import detect_spheres
from .exporters import export_result


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Detect spherical surfaces from STEP files.")
    parser.add_argument("input", type=Path, help="Path to a STEP/STP file.")
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        default=Path("outputs") / "latest",
        help="Directory to write summary JSON and point clouds.",
    )
    parser.add_argument(
        "--points-per-candidate",
        type=int,
        default=256,
        help="Approximate number of sampled points per detected spherical candidate.",
    )
    parser.add_argument(
        "--batch",
        action="store_true",
        help="Treat input as a directory and evaluate all .stp/.step files under it.",
    )
    parser.add_argument(
        "--benchmark",
        type=Path,
        help="Run benchmark against a ground-truth JSON file instead of a single file detection.",
    )
    return parser


def main() -> None:
    args = build_parser().parse_args()
    if args.benchmark:
        report = run_benchmark(args.benchmark, points_per_candidate=args.points_per_candidate)
        output_file = args.output if args.output.suffix == ".json" else args.output / "benchmark_report.json"
        output_file.parent.mkdir(parents=True, exist_ok=True)
        write_benchmark_report(report, output_file)
        print(f"benchmark={args.benchmark}")
        print(f"report={output_file}")
        print(f"accuracy={report['metrics']['accuracy']}")
        print(f"false_positive_rate={report['metrics']['false_positive_rate']}")
        print(f"false_negative_rate={report['metrics']['false_negative_rate']}")
        print(f"task_book_coverage={report['task_book_coverage']['all_required_categories_covered']}")
        return

    if args.batch:
        results_dir = evaluate_directory(args.input, args.output, points_per_candidate=args.points_per_candidate)
        print(f"batch_input={args.input}")
        print(f"results={results_dir}")
        return

    result = detect_spheres(args.input, points_per_candidate=args.points_per_candidate)
    written = export_result(result, args.output)
    print(f"input={result.input_file}")
    print(f"candidates={len(result.candidates)}")
    print(f"merged_xyz={written['merged_xyz']}")
    print(f"scene_overlay_step={written['scene_overlay_step']}")
    print(f"point_cloud_dir={written['point_cloud_dir']}")
    if result.parser_warnings:
        print(f"warnings={len(result.parser_warnings)}")
        for warning in result.parser_warnings[:5]:
            print(f"  - {warning}")


if __name__ == "__main__":
    main()
