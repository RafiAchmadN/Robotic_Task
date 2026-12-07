import os
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from common.logger import TrialLogger
from soal3_sorting import classifier as C
from soal3_sorting import config as cfg
from soal3_sorting.controller import SortController
from tests.fakes import FakeSorter


def synth(n, rng, noise=0.04):
    base = {"red": [0.9, 0.08, 0.08], "green": [0.08, 0.85, 0.12], "blue": [0.08, 0.12, 0.9]}
    X, y = [], []
    for c in C.CLASSES:
        for _ in range(n):
            X.append(np.clip(np.array(base[c]) + rng.normal(0, noise, 3), 0, 1)); y.append(c)
    return X, y


class TestClassifier(unittest.TestCase):
    def test_both_methods_high_accuracy(self):
        rng = np.random.default_rng(0)
        Xtr, ytr = synth(50, rng); Xte, yte = synth(200, rng)
        for clf in (C.NearestCentroid().fit(Xtr, ytr), C.HSVWindow().fit(Xtr, ytr)):
            M = C.confusion_matrix(yte, [clf.predict(x) for x in Xte])
            self.assertGreaterEqual(C.accuracy(M), 0.98, C.format_confusion(M))

    def test_block_rgb_mask_ignores_belt(self):
        img = np.full((32, 32, 3), 0.3); img[10:20, 10:20] = [0.9, 0.1, 0.1]
        np.testing.assert_allclose(C.block_rgb(img), [0.9, 0.1, 0.1])
        self.assertIsNone(C.block_rgb(np.full((32, 32, 3), 0.3)))

    def test_json_roundtrip(self):
        rng = np.random.default_rng(1); X, y = synth(50, rng)
        m = C.NearestCentroid().fit(X, y); p = os.path.join(tempfile.mkdtemp(), "c.json"); m.to_json(p)
        m2 = C.NearestCentroid.from_json(p)
        self.assertEqual([m.predict(x) for x in X], [m2.predict(x) for x in X])


class TestSortController(unittest.TestCase):
    def run_mode(self, mode, speed, dur=120.0):
        rng = np.random.default_rng(0); Xtr, ytr = synth(50, rng)
        clf = C.NearestCentroid().fit(Xtr, ytr)
        r = FakeSorter(); log = TrialLogger("t", tempfile.mkdtemp())
        ctl = SortController(r, cfg, dict(cfg.DEFAULT_PARAMS, mode=mode, v_scale=1.0, approach_h=0.05), log, clf)
        return ctl.run_session(dur, speed), log, ctl

    def test_stop_and_go_sorts_correctly(self):
        s, log, ctl = self.run_mode("stop", 0.05)
        self.assertGreater(s["sorted_ok"], 3, s)
        self.assertEqual(s["sorted_wrong"], 0, s)
        names = [a for a, _ in ctl.transitions]
        self.assertEqual(names[:6], ["INIT", "HOME", "WAIT_BLOCK", "STOP_BELT", "SETTLE", "READ_COLOR"])

    def test_predictive_picks_moving_blocks(self):
        s, log, ctl = self.run_mode("predict", 0.04)
        self.assertGreater(s["sorted_ok"], 2, s)
        errs = [x["grasp_err_mm"] for x in log.rows if x["kind"] == "block" and x["sorted_ok"]]
        self.assertTrue(errs and max(errs) < 15, errs)       # galat prediksi < jangkauan suction


if __name__ == "__main__":
    unittest.main()
