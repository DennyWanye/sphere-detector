from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

from .detector import detect_spheres


@dataclass(slots=True)
class BenchmarkCaseResult:
    file: str
    expected_sphere_count: int
    detected_sphere_count: int

    @property
    def false_positives(self) -> int:
        return max(0, self.detected_sphere_count - self.expected_sphere_count)

    @property
    def false_negatives(self) -> int:
        return max(0, self.expected_sphere_count - self.detected_sphere_count)

    @property
    def matched(self) -> int:
        return min(self.expected_sphere_count, self.detected_sphere_count)


def run_benchmark(ground_truth_file: Path, points_per_candidate: int = 256) -> dict:
    truth = json.loads(ground_truth_file.read_text(encoding="utf-8"))
    root = ground_truth_file.resolve().parents[1]
    case_results: list[BenchmarkCaseResult] = []
    categories: dict[str, dict[str, int]] = {}
    required_coverage = {
        "standard_sphere": False,
        "hemisphere": False,
        "partial_sphere": False,
        "multi_sphere": False,
        "cylinder_interference": False,
        "r_angle_interference": False,
        "non_smooth_sphere_interference": False,
    }

    for relative_path, spec in truth.items():
        case_path = root / relative_path
        result = detect_spheres(case_path, points_per_candidate=points_per_candidate)
        category = str(spec.get("category", "uncategorized"))
        if category in required_coverage:
            required_coverage[category] = True
        case_results.append(
            BenchmarkCaseResult(
                file=relative_path,
                expected_sphere_count=int(spec["expected_sphere_count"]),
                detected_sphere_count=len(result.candidates),
            )
        )
        bucket = categories.setdefault(category, {"cases": 0, "expected": 0, "detected": 0})
        bucket["cases"] += 1
        bucket["expected"] += int(spec["expected_sphere_count"])
        bucket["detected"] += len(result.candidates)

    total_expected = sum(case.expected_sphere_count for case in case_results)
    total_detected = sum(case.detected_sphere_count for case in case_results)
    total_fp = sum(case.false_positives for case in case_results)
    total_fn = sum(case.false_negatives for case in case_results)
    matched = sum(case.matched for case in case_results)

    precision = matched / total_detected if total_detected else 1.0
    recall = matched / total_expected if total_expected else 1.0
    false_positive_rate = total_fp / total_detected if total_detected else 0.0
    false_negative_rate = total_fn / total_expected if total_expected else 0.0
    accuracy = matched / total_expected if total_expected else 1.0

    return {
        "ground_truth_file": str(ground_truth_file),
        "case_count": len(case_results),
        "totals": {
            "expected_spheres": total_expected,
            "detected_spheres": total_detected,
            "matched": matched,
            "false_positives": total_fp,
            "false_negatives": total_fn,
        },
        "metrics": {
            "accuracy": round(accuracy, 4),
            "precision": round(precision, 4),
            "recall": round(recall, 4),
            "false_positive_rate": round(false_positive_rate, 4),
            "false_negative_rate": round(false_negative_rate, 4),
        },
        "task_book_coverage": {
            "required_categories": required_coverage,
            "all_required_categories_covered": all(required_coverage.values()),
        },
        "categories": categories,
        "cases": [
            {
                "file": case.file,
                "category": truth[case.file].get("category", "uncategorized"),
                "expected_sphere_count": case.expected_sphere_count,
                "detected_sphere_count": case.detected_sphere_count,
                "false_positives": case.false_positives,
                "false_negatives": case.false_negatives,
            }
            for case in case_results
        ],
    }


def write_benchmark_report(report: dict, output_path: Path) -> None:
    output_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    markdown_path = output_path.with_suffix(".md")
    lines = [
        "# Benchmark Report",
        "",
        f"- Ground truth: `{report['ground_truth_file']}`",
        f"- Case count: `{report['case_count']}`",
        f"- Accuracy: `{report['metrics']['accuracy']}`",
        f"- False positive rate: `{report['metrics']['false_positive_rate']}`",
        f"- False negative rate: `{report['metrics']['false_negative_rate']}`",
        f"- Task-book required categories fully covered: `{report['task_book_coverage']['all_required_categories_covered']}`",
        "",
        "## Task-Book Coverage",
        "",
        "| Category | Covered |",
        "| --- | --- |",
    ]
    for category, covered in report["task_book_coverage"]["required_categories"].items():
        lines.append(f"| `{category}` | `{covered}` |")
    lines.extend(
        [
            "",
            "## Categories",
            "",
            "| Category | Cases | Expected | Detected |",
            "| --- | ---: | ---: | ---: |",
        ]
    )
    for category, stats in sorted(report["categories"].items()):
        lines.append(f"| `{category}` | {stats['cases']} | {stats['expected']} | {stats['detected']} |")
    markdown_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
