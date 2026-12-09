#!/usr/bin/env python3
"""Offline checks for mirror mapping, vanishing points and output handling."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
from river_reflection.core import analyze, fit_vanishing_point, save_result
from make_demo import make_scene


class ReflectionChecks(unittest.TestCase):
    def test_textureless_image_produces_valid_empty_outputs(self):
        image = np.zeros((180, 320, 3), dtype=np.uint8)
        result = analyze(image)
        self.assertEqual(result["stats"]["candidate_count"], 0)
        self.assertIsNone(result["stats"]["vanishing_point_homogeneous"])
        with tempfile.TemporaryDirectory() as directory:
            save_result(directory, image, result)
            stats = json.loads((Path(directory) / "result.json").read_text(encoding="utf-8"))
            self.assertFalse(stats["geometric_model_found"])
            self.assertTrue((Path(directory) / "matches.png").is_file())
            self.assertEqual(len((Path(directory) / "candidates.csv").read_text().splitlines()), 1)

    def test_parallel_lines_accept_vanishing_point_at_infinity(self):
        pairs = [{"a": [float(x), 40.0], "b": [float(x), 250.0]}
                 for x in np.linspace(30, 600, 20)]
        pairs += [{"a": [20.0 + i * 70, 20.0], "b": [300.0, 180.0 + i * 10]}
                  for i in range(5)]
        vp, mask, _ = fit_vanishing_point(pairs, 640, 300, seed=7)
        self.assertIsNotNone(vp)
        self.assertTrue(mask[:20].all())
        self.assertLess(abs(vp[2]), 1e-8)

    def test_finite_vanishing_point_survives_outliers(self):
        rng = np.random.default_rng(3)
        target = np.array([300.0, -600.0])
        pairs = []
        for _ in range(24):
            a = rng.uniform([30, 30], [600, 100])
            b = target + 1.25 * (a - target)
            pairs.append({"a": a.tolist(), "b": b.tolist()})
        for _ in range(8):
            pairs.append({"a": rng.uniform([0, 0], [640, 300]).tolist(),
                          "b": rng.uniform([0, 0], [640, 300]).tolist()})
        vp, mask, _ = fit_vanishing_point(pairs, 640, 300, seed=7)
        self.assertIsNotNone(vp)
        self.assertTrue(mask[:24].all())
        self.assertLess(np.linalg.norm(vp[:2] / vp[2] - target), 2.0)

    def test_mirror_candidates_map_back_to_original_image(self):
        image = make_scene()
        result = analyze(image)
        pairs = result["pairs"]
        self.assertGreater(len(pairs), 15)
        # Synthetic symmetry is y_a + y_b == height - 1, x_a == x_b.
        correct = [p for p in pairs if abs(p["a"][0] - p["b"][0]) < 2.0
                   and abs(p["a"][1] + p["b"][1] - (image.shape[0] - 1)) < 2.0]
        self.assertGreater(len(correct), 15)
        self.assertGreater(result["stats"]["geometric_inlier_count"], 8)
        for pair in pairs:
            self.assertGreaterEqual(np.linalg.norm(np.array(pair["a"]) - pair["b"]), 20.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
