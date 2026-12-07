"""Soal 1 - jalankan pick and place otomatis.

Langkah praktis (CoppeliaSim terbuka dengan scene Soal 1, simulasi BELUM di-Play):
    python -m soal1_pick_place.main --teach          # uji arah sendi (langkah 1)
    python -m soal1_pick_place.main --calibrate      # identifikasi geometri -> geometry.json (langkah 2)
    python -m soal1_pick_place.main --fk-test 50     # uji galat FK vs simulator (target <= 1 mm)
    python -m soal1_pick_place.main --cycles 30      # >= 30 siklus, log CSV di logs/ (langkah 6)
    python -m soal1_pick_place.optimize              # langkah 7
"""
from __future__ import annotations

import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from common.logger import TrialLogger  # noqa: E402
from soal1_pick_place import config as cfg  # noqa: E402
from soal1_pick_place.controller import PickPlaceController  # noqa: E402
from soal1_pick_place.robot import PickPlaceRobot  # noqa: E402


def make_robot() -> PickPlaceRobot:
    r = PickPlaceRobot(cfg)
    r.start()
    r.setup()
    if r.geom is None:
        print("geometry.json belum ada -> kalibrasi otomatis ...")
        print(f"RMS galat identifikasi: {1000 * r.calibrate():.3f} mm")
    return r


def run_cycles(r: PickPlaceRobot, params: dict, n_cycles: int, logger: TrialLogger) -> list[dict]:
    """Jalankan ronde berulang (balok di-reset tiap ronde) sampai >= n_cycles siklus tercatat."""
    ctl = PickPlaceController(r, cfg, params, logger)
    start = len(logger.rows)
    rounds = math.ceil(n_cycles / len(r.blocks))
    for k in range(rounds):
        r.reset_blocks()
        r.trace.clear()
        ctl.run_round(k)
    return logger.rows[start:]


def summarize(rows: list[dict]) -> dict:
    ok = [x for x in rows if x["success"]]
    return dict(
        n=len(rows),
        success_rate=len(ok) / max(len(rows), 1),
        first_try_rate=float(np.mean([x["first_try"] for x in rows])) if rows else 0.0,
        place_err_mm=float(np.mean([x["place_err_mm"] for x in ok])) if ok else float("nan"),
        fk_err_max_mm=float(np.nanmax([x["fk_err_mm"] for x in rows])) if rows else float("nan"),
        cycle_time_s=float(np.mean([x["cycle_time_s"] for x in ok])) if ok else float("nan"),
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--teach", action="store_true")
    ap.add_argument("--calibrate", action="store_true")
    ap.add_argument("--fk-test", type=int, default=0)
    ap.add_argument("--cycles", type=int, default=0)
    a = ap.parse_args()

    r = PickPlaceRobot(cfg)
    r.start()
    r.setup()
    try:
        if a.teach:
            for j, d in r.teach_pendant_check():
                print(f"sendi {j}: +0.15 rad -> perpindahan ujung (m) = {d}")
        if a.calibrate or (r.geom is None and (a.fk_test or a.cycles)):
            print(f"RMS galat identifikasi: {1000 * r.calibrate():.3f} mm")
            print("geometri:", r.geom, "\nA =\n", r.jmap.A, "\no =", r.jmap.o)
        if a.fk_test:
            rng, errs = np.random.default_rng(1), []
            mid, half = (r.lo + r.hi) / 2, (r.hi - r.lo) / 2 * 0.7
            for _ in range(a.fk_test):
                q = mid + rng.uniform(-1, 1, 4) * half
                q[3] = r.q_home[3]
                if r.settle(q):
                    errs.append(r.fk_error())
            print(f"galat FK vs simulator: maks {1000 * max(errs):.3f} mm, rata-rata {1000 * np.mean(errs):.3f} mm "
                  f"({len(errs)} pose)  target <= 1 mm")
        if a.cycles:
            log = TrialLogger("soal1")
            rows = run_cycles(r, cfg.DEFAULT_PARAMS, a.cycles, log)
            print(summarize(rows), "\nlog:", log.path)
            r.save_trace(os.path.join(os.path.dirname(log.path), "soal1_trace_last_round.csv"))
    finally:
        r.stop()
