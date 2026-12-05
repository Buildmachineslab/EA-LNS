"""Unit tests for the EA-LNS analytical model, validator, converter, and delay decomposition."""

from __future__ import annotations

import math
import os
import sys
import tempfile
import unittest

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SRC_DIR = os.path.join(REPO_ROOT, "src")
if SRC_DIR not in sys.path:
    sys.path.insert(0, SRC_DIR)

from ealns import adg_estimator, delay_decomposition, kinodynamics, lns2smart, validator


class TestKinodynamics(unittest.TestCase):
    def test_move_and_turn_durations(self):
        self.assertEqual(kinodynamics.move_time(0), 0.0)
        self.assertAlmostEqual(kinodynamics.move_time(1), 2.0 * math.sqrt(2.0), places=6)
        self.assertAlmostEqual(kinodynamics.move_time(8), 8.0, places=6)
        self.assertAlmostEqual(kinodynamics.move_time(12), 10.0, places=6)
        self.assertEqual(kinodynamics.turn_time(0), 0.0)
        self.assertAlmostEqual(kinodynamics.turn_time(90), 2.0, places=6)
        self.assertAlmostEqual(kinodynamics.turn_time(180), 3.0, places=6)
        self.assertAlmostEqual(kinodynamics.dist_time(4.0, 4.0), kinodynamics.move_time(4.0), places=6)


class TestEstimatorValidatorAndDecomposition(unittest.TestCase):
    def test_valid_plan_roundtrip_and_additive_decomposition(self):
        with tempfile.TemporaryDirectory() as tmp:
            lns_path = os.path.join(tmp, "plan.lns")
            smart_path = os.path.join(tmp, "plan.smart")
            with open(lns_path, "w", encoding="utf-8") as handle:
                handle.write("Agent 0:(0,0)->(0,1)->(0,2)->(1,2)\n")
                handle.write("Agent 1:(2,0)->(1,0)->(0,0)->(0,1)\n")
            n_agents = lns2smart.convert(lns_path, smart_path)
            self.assertEqual(n_agents, 2)

            v = validator.validate(smart_path, flip_coord=False)
            self.assertTrue(v["valid"])
            self.assertEqual(v["n_collisions"], 0)
            self.assertTrue(v["acyclic"])

            _, aet, mk, _ = adg_estimator.aet_from_path_file(smart_path, flip_coord=False)
            self.assertGreater(aet, 0.0)
            self.assertGreaterEqual(mk, aet)

            dec = delay_decomposition.decompose_file(smart_path, flip_coord=False)
            self.assertAlmostEqual(
                dec["mean_travel"] + dec["mean_turn"] + dec["mean_coupling"],
                dec["aet"],
                places=5,
            )


if __name__ == "__main__":
    unittest.main()
