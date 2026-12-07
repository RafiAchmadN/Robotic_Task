import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from soal2_obstacle import navigation as N
from soal2_obstacle.offline_sim import OfflineRobot
from soal2_obstacle.runner import run_scenario
from soal2_obstacle.scenarios import SCENARIOS


class TestMath(unittest.TestCase):
    def test_wheels_roundtrip(self):
        for v, w in [(0.3, 0.0), (0.0, 1.0), (0.2, -0.7)]:
            pl, pr = N.unicycle_to_wheels(v, w, 0.0975, 0.331)
            v2, w2 = N.wheels_to_unicycle(pl, pr, 0.0975, 0.331)
            self.assertAlmostEqual(v, v2); self.assertAlmostEqual(w, w2)

    def test_sonar_transform(self):
        T = np.array([[0, -1, 0, 0.1], [1, 0, 0, 0.2], [0, 0, 1, 0.3]])       # sensor diputar 90 deg
        np.testing.assert_allclose(N.sonar_points_robot(T, [1, 0, 0]), [0.1, 1.2, 0.3])

    def test_apf_repels_and_attracts(self):
        p = N.NavParams()
        f, fa, fr = N.apf_force(np.array([2.0, 0.0]), np.array([[0.4, 0.0]]), p)
        self.assertGreater(fa[0], 0); self.assertLess(fr[0], 0)


class TestScenarios(unittest.TestCase):
    def run_all(self, params, ids=None):
        out = {}
        for sc in SCENARIOS:
            if ids and sc["id"] not in ids:
                continue
            out[sc["id"]] = run_scenario(OfflineRobot(), sc, params, t_limit=150)
        return out

    def test_hybrid_solves_all_without_collision(self):
        res = self.run_all(N.NavParams(name="apf_bug2", use_bug2=True))
        for k, r in res.items():
            self.assertEqual(r["collisions"], 0, r)
        self.assertGreaterEqual(sum(r["success"] for r in res.values()), 8, res)
        for k in (7, 8, 9, 10):   # semua skenario jalan buntu wajib lolos
            self.assertEqual(res[k]["success"], 1, res[k])

    def test_pure_apf_fails_in_u_trap(self):
        res = self.run_all(N.NavParams(name="apf", use_bug2=False), ids=[7, 8])
        self.assertTrue(all(r["success"] == 0 for r in res.values()), res)


if __name__ == "__main__":
    unittest.main()
