from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

from visual_recognition.benchmark import run_benchmark
from visual_recognition.detector import detect_spheres
from visual_recognition.evaluate import evaluate_directory


ROOT = Path(__file__).resolve().parents[1]
TESTDATA = ROOT / "inputData" / "球面检测"
TESTDATA_POSITIVE = TESTDATA / "有球"
BENCHMARK = ROOT / "benchmark" / "ground_truth.json"
FIXTURE_SCRIPT = ROOT / "benchmark" / "generate_fixtures.py"


class SmokeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        import runpy

        runpy.run_path(str(FIXTURE_SCRIPT), run_name="__main__")

    def test_single_file_detection_finds_spheres(self) -> None:
        result = detect_spheres(TESTDATA_POSITIVE / "WS-563-3404-全3D-20250915_part_001.stp", points_per_candidate=128)
        self.assertGreaterEqual(len(result.candidates), 1)
        self.assertTrue(all(candidate.sampled_points for candidate in result.candidates))

    def test_batch_evaluation_writes_report(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            results_dir = evaluate_directory(TESTDATA_POSITIVE, Path(tmp), points_per_candidate=96)
            self.assertTrue(results_dir.exists())
            self.assertTrue(
                (
                    Path(tmp)
                    / "WS-563-3401-全3D-20250909_part_002"
                    / "review"
                    / "WS-563-3401-全3D-20250909_part_002.detected_spheres_merged.xyz"
                ).exists()
            )
            self.assertTrue(
                (
                    Path(tmp)
                    / "WS-563-3401-全3D-20250909_part_002"
                    / "review"
                    / "WS-563-3401-全3D-20250909_part_002.scene_overlay.step"
                ).exists()
            )
            self.assertTrue(
                (
                    Path(tmp)
                    / "WS-563-3401-全3D-20250909_part_002"
                    / "point_clouds"
                    / "sphere_1.xyz"
                ).exists()
            )

    def test_benchmark_meets_current_acceptance_targets(self) -> None:
        report = run_benchmark(BENCHMARK, points_per_candidate=128)
        self.assertGreaterEqual(report["metrics"]["accuracy"], 0.95)
        self.assertLessEqual(report["metrics"]["false_positive_rate"], 0.03)
        self.assertEqual(report["metrics"]["false_negative_rate"], 0.0)
        self.assertTrue(report["task_book_coverage"]["all_required_categories_covered"])
        self.assertIn("standard_sphere", report["categories"])
        self.assertIn("hemisphere", report["categories"])
        self.assertIn("multi_sphere", report["categories"])
        self.assertIn("cylinder_interference", report["categories"])
        self.assertIn("r_angle_interference", report["categories"])
        self.assertIn("non_smooth_sphere_interference", report["categories"])
        self.assertIn("mechanical_interference_combo", report["categories"])


if __name__ == "__main__":
    unittest.main()
