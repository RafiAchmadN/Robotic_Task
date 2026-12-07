"""Uji offline: FK/IK Dobot, identifikasi geometri, dan profil trajektori. Jalankan: python -m unittest discover tests"""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from common import dobot_kin as K
from common import trajectory as T

G = K.Geometry(0.135, 0.147, 0.0597, 0.0525)
# "sim palsu": tanda dan offset sengaja dibuat tidak trivial
A = np.diag([1.0, -1.0, 1.0, 1.0]); A[2, 1] = 1.0
JM = K.JointMap(A, np.array([0.1, np.pi / 2, -0.3, 0.0]))


class TestKin(unittest.TestCase):
    def test_fk_ik_roundtrip(self):
        rng = np.random.default_rng(0)
        for _ in range(200):
            q = np.array([rng.uniform(-1.5, 1.5), rng.uniform(0.1, 1.3), rng.uniform(-0.3, 0.9)])
            p = K.fk(q, G)
            sols = K.ik_branches(p, G)
            self.assertTrue(sols)
            errs = [np.linalg.norm(K.fk(s, G) - p) for s in sols]
            self.assertLess(max(errs), 1e-9)  # kedua cabang harus menghasilkan titik yang sama

    def test_unreachable(self):
        self.assertEqual(K.ik_branches(np.array([1.0, 0, 0]), G), [])

    def test_ik_select_limits_and_map(self):
        lo, hi = np.array([-2, -1.5, -1.5, -3]), np.array([2, 1.5, 1.5, 3])
        q_ref = np.array([0.0, 0.0, 0.0, 0.0])
        q_true = np.array([0.3, 0.2, 0.1, 0.0])
        p = K.fk(JM.to_model(q_true), G)
        q = K.ik_select(p, G, JM, lo, hi, q_true + 0.01)
        self.assertIsNotNone(q)
        self.assertLess(np.linalg.norm(K.fk(JM.to_model(q), G) - p), 1e-6)

    def test_fit_geometry_recovers(self):
        rng = np.random.default_rng(1)
        Q = np.stack([rng.uniform(-1.2, 1.2, 60), rng.uniform(-0.5, 0.9, 60), rng.uniform(-0.8, 0.8, 60),
                      np.zeros(60)], axis=1)
        P = np.array([K.fk(JM.to_model(q), G) for q in Q]) + rng.normal(0, 1e-5, (60, 3))
        g, jm, rms = K.fit_geometry(Q, P)
        self.assertLess(rms, 2e-4)
        # model hasil fit harus memprediksi posisi pose baru <= 1 mm
        for _ in range(50):
            q = np.array([rng.uniform(-1, 1), rng.uniform(-0.4, 0.8), rng.uniform(-0.6, 0.6), 0])
            self.assertLess(np.linalg.norm(K.fk(jm.to_model(q), g) - K.fk(JM.to_model(q), G)), 1e-3)


class TestTraj(unittest.TestCase):
    def test_profiles_endpoints_monotonic(self):
        for kind in ("trap", "quintic"):
            s = T.profile(np.linspace(0, 1, 501), kind)
            self.assertAlmostEqual(s[0], 0); self.assertAlmostEqual(s[-1], 1)
            self.assertTrue(np.all(np.diff(s) >= -1e-12))

    def test_duration_respects_limits(self):
        q0, q1 = np.zeros(4), np.array([1.0, 0.5, -0.8, 0.2])
        vmax, amax = np.full(4, 2.0), np.full(4, 8.0)
        for kind in ("trap", "quintic"):
            Tm = T.duration(q1 - q0, vmax, amax, kind)
            t, Q = T.sample_joint(q0, q1, Tm, 0.001, kind)
            V, Ac = T.derivatives(t, Q)
            self.assertLessEqual(np.abs(V).max(), 2.0 * 1.02)
            self.assertLessEqual(np.abs(Ac[5:-5]).max(), 8.0 * 1.05)

    def test_linear_is_straight(self):
        p0, p1 = np.array([0.2, 0, 0.1]), np.array([0.2, 0, -0.02])
        t, P = T.sample_linear(p0, p1, 1.0, 0.05, "quintic")
        self.assertLess(np.abs(P[:, :2] - p0[:2]).max(), 1e-12)


if __name__ == "__main__":
    unittest.main()
