import os
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from common.logger import TrialLogger
from soal1_pick_place import config as cfg
from soal1_pick_place.controller import PickPlaceController, S
from tests.fakes import FakeDobot


class TestController(unittest.TestCase):
    def test_round_all_blocks_placed(self):
        r = FakeDobot(n_blocks=3)
        log = TrialLogger("t", tempfile.mkdtemp())
        ctl = PickPlaceController(r, cfg, dict(v_scale=1.0, approach_h=0.06, order="nearest", profile="quintic"), log)
        end = ctl.run_round(0)
        self.assertIs(end, S.DONE)
        self.assertEqual(len(log.rows), 3)
        self.assertTrue(all(x["success"] for x in log.rows), log.rows)
        self.assertTrue(all(x["place_err_mm"] < 5 for x in log.rows))
        self.assertTrue(all(x["fk_err_mm"] < 1e-6 for x in log.rows))
        # urutan transisi state yang diharapkan untuk satu siklus
        names = [a for a, _ in ctl.transitions]
        self.assertEqual(names[:9], ["INIT", "HOME", "SELECT", "APPROACH", "DESCEND", "GRASP", "LIFT", "TRANSIT",
                                     "WAIT_ZONE"])
        self.assertEqual(names[-1], "RETURN_HOME")
        np.testing.assert_allclose(r.get_q(), r.q_home, atol=1e-6)  # kembali ke HOME

    def test_faster_params_reduce_cycle_time(self):
        def mean_t(v):
            r = FakeDobot(n_blocks=3); log = TrialLogger("t", tempfile.mkdtemp())
            PickPlaceController(r, cfg, dict(v_scale=v, approach_h=0.06, order="listed", profile="trap"), log).run_round(0)
            return np.mean([x["cycle_time_s"] for x in log.rows])
        self.assertLess(mean_t(1.0), mean_t(0.4))

    def test_unreachable_block_goes_to_fault_and_is_logged(self):
        r = FakeDobot(n_blocks=1)
        r._init[0] = np.array([0.6, 0.0, 0.01]); r.pos_b[0] = r._init[0].copy()
        log = TrialLogger("t", tempfile.mkdtemp())
        end = PickPlaceController(r, cfg, dict(cfg.DEFAULT_PARAMS), log).run_round(0)
        self.assertIs(end, S.FAULT)
        self.assertEqual(log.rows[-1]["success"], 0)


if __name__ == "__main__":
    unittest.main()
