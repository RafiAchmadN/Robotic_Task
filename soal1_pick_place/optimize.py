"""Langkah 7: optimasi kecepatan, tinggi approach, dan urutan ambil (coordinate descent).

Aturan terima kandidat: keberhasilan >= 95 % DAN waktu siklus rata-rata lebih kecil dari terbaik sebelumnya.
Tiap kandidat dijalankan >= 30 siklus; semuanya tercatat ke satu log CSV (kolom p_* berisi parameter).
"""
from __future__ import annotations

import copy
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from common.logger import TrialLogger  # noqa: E402
from soal1_pick_place import config as cfg  # noqa: E402
from soal1_pick_place.main import make_robot, run_cycles, summarize  # noqa: E402

SPACE = dict(
    v_scale=[0.4, 0.6, 0.8, 1.0],
    approach_h=[0.04, 0.06, 0.08],
    order=["listed", "nearest", "farthest"],
    profile=["trap", "quintic"],
)

if __name__ == "__main__":
    r = make_robot()
    log = TrialLogger("soal1_opt")
    best_p = copy.deepcopy(cfg.DEFAULT_PARAMS)
    best = summarize(run_cycles(r, best_p, 30, log))
    history = [dict(params=copy.deepcopy(best_p), **best)]
    print("baseline", best_p, best)
    for key, values in SPACE.items():
        for v in values:
            if v == best_p[key]:
                continue
            cand = {**best_p, key: v}
            s = summarize(run_cycles(r, cand, 30, log))
            history.append(dict(params=cand, **s))
            print(cand, s)
            if s["success_rate"] >= 0.95 and s["cycle_time_s"] < best["cycle_time_s"]:
                best_p, best = cand, s
    out = os.path.join(os.path.dirname(log.path), "soal1_opt_result.json")
    json.dump(dict(best_params=best_p, best=best, history=history), open(out, "w"), indent=2)
    print("\nTERBAIK:", best_p, best, "\nhasil:", out)
    r.stop()
