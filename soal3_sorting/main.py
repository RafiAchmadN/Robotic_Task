"""Soal 3 - sorting robot.

Urutan kerja praktis (CoppeliaSim terbuka dengan scene Soal 3, simulasi BELUM di-Play):
    python -m soal3_sorting.main --teach                 # uji arah sendi (langkah 1)
    python -m soal3_sorting.main --calibrate             # identifikasi geometri Dobot (langkah 2)
    python -m soal3_sorting.main --fk-test 50
    python -m soal3_sorting.main --samples 50            # ambil 50 sampel warna per kelas -> fit classifier (langkah 3)
    python -m soal3_sorting.main --eval 50               # sampel baru -> confusion matrix (bukti akurasi)
    python -m soal3_sorting.main --session --mode stop   # sesi 5 menit, urutan kerja berhenti-ambil-jalan (langkah 4)
    python -m soal3_sorting.main --session --mode predict --speed 0.08   # pengembangan (langkah 5)
    python -m soal3_sorting.main --sweep                 # beberapa kecepatan, cari throughput tertinggi (langkah 7)
"""
from __future__ import annotations

import argparse
import csv
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from common.logger import TrialLogger  # noqa: E402
from soal3_sorting import classifier as C  # noqa: E402
from soal3_sorting import config as cfg  # noqa: E402
from soal3_sorting.controller import SortController  # noqa: E402
from soal3_sorting.robot import SortingRobot  # noqa: E402

SWEEP_SPEEDS = [0.02, 0.03, 0.05, 0.08, 0.12]


def collect(r, n, speed):
    X, y = [], []
    for k in range(n):
        for c in C.CLASSES:
            rgb = r.collect_color_sample(c, speed)
            if rgb is not None:
                X.append(rgb); y.append(c)
    return X, y


def load_classifier(kind="centroid"):
    if kind == "centroid" and os.path.exists(cfg.CLASSIFIER_FILE):
        return C.NearestCentroid.from_json(cfg.CLASSIFIER_FILE)
    X, y = [], []
    for row in csv.DictReader(open(cfg.SAMPLES_FILE)):
        X.append([float(row["r"]), float(row["g"]), float(row["b"])]); y.append(row["label"])
    return (C.HSVWindow() if kind == "hsv" else C.NearestCentroid()).fit(X, y)


def run_session(r, params, speed, duration, log):
    r.clear_session()
    r.calibrate_belt(speed)
    ctl = SortController(r, cfg, params, log, load_classifier(params["classifier"]))
    s = ctl.run_session(duration, speed)
    print(s)
    return s


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    for f in ("--teach", "--calibrate", "--session", "--sweep"):
        ap.add_argument(f, action="store_true")
    ap.add_argument("--fk-test", type=int, default=0)
    ap.add_argument("--samples", type=int, default=0)
    ap.add_argument("--eval", type=int, default=0)
    ap.add_argument("--mode", choices=["stop", "predict"], default="stop")
    ap.add_argument("--speed", type=float, default=cfg.BELT_SPEED)
    ap.add_argument("--optimized", action="store_true", help="pakai parameter hasil optimasi (config.OPTIMIZED)")
    ap.add_argument("--duration", type=float, default=cfg.SESSION_SECONDS)
    a = ap.parse_args()

    r = SortingRobot(cfg)
    r.start()
    r.setup()
    try:
        if a.teach:
            for j, d in r.teach_pendant_check():
                print(f"sendi {j}: +0.15 rad -> perpindahan ujung (m) = {d}")
        if a.calibrate or (r.geom is None and (a.fk_test or a.session or a.sweep)):
            print(f"RMS galat identifikasi: {1000 * r.calibrate():.3f} mm\n", r.geom)
        if a.fk_test:
            rng, errs = np.random.default_rng(1), []
            for _ in range(a.fk_test):
                q = r.safe_random_q(rng)
                if r.settle(q):
                    errs.append(r.fk_error())
            print(f"galat FK: maks {1000 * max(errs):.3f} mm, rata-rata {1000 * np.mean(errs):.3f} mm")
        if a.samples:
            X, y = collect(r, a.samples, a.speed)
            with open(cfg.SAMPLES_FILE, "w", newline="") as f:
                w = csv.writer(f); w.writerow(["r", "g", "b", "h", "s", "v", "label"])
                for x, c in zip(X, y):
                    w.writerow([*x.round(4), *np.round(C.rgb_to_hsv(x), 4), c])
            C.NearestCentroid().fit(X, y).to_json(cfg.CLASSIFIER_FILE)
            print(f"{len(X)} sampel -> {cfg.SAMPLES_FILE}; classifier -> {cfg.CLASSIFIER_FILE}")
        if a.eval:
            X, y = collect(r, a.eval, a.speed)
            for name in ("centroid", "hsv"):
                clf = load_classifier(name)
                M = C.confusion_matrix(y, [clf.predict(x) for x in X])
                print(f"\n[{name}] akurasi = {100 * C.accuracy(M):.2f} %  (target >= 98 %)\n{C.format_confusion(M)}")
        if a.session:
            log = TrialLogger(f"soal3_{a.mode}")
            extra = cfg.OPTIMIZED if a.optimized else {}
            run_session(r, dict(cfg.DEFAULT_PARAMS, mode=a.mode, **extra), a.speed, a.duration, log)
            print("log:", log.path)
        if a.sweep:
            log = TrialLogger("soal3_sweep")
            res = []
            print("== dasar (sebelum optimasi)")
            run_session(r, dict(cfg.DEFAULT_PARAMS, mode="stop"), cfg.BELT_SPEED, a.duration, log)
            print("== sapuan kecepatan dengan parameter optimasi")
            for mode in ("stop", "predict"):
                for v in SWEEP_SPEEDS:
                    res.append((mode, v, run_session(r, dict(cfg.DEFAULT_PARAMS, mode=mode, **cfg.OPTIMIZED), v, a.duration, log)))
            ok = [(m, v, s) for m, v, s in res if s["sorted_accuracy"] >= 0.95 and s["missed_rate"] <= 0.05]
            if ok:
                m, v, s = max(ok, key=lambda t: t[2]["throughput_per_min"])
                print(f"\nTERBAIK: mode={m} kecepatan={v} m/s throughput={s['throughput_per_min']:.2f} balok/menit")
            else:
                print("\nTidak ada konfigurasi yang memenuhi akurasi>=95% dan terlewat<=5%; lihat log.")
            print("log:", log.path)
    finally:
        r.stop()
