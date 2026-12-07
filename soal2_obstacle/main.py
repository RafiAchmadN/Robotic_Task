"""Soal 2 - jalankan 10 skenario x beberapa algoritma di CoppeliaSim, log CSV per percobaan.

    python -m soal2_obstacle.main --info                 # langkah 1: pose 16 sonar, jari-jari roda, jarak roda
    python -m soal2_obstacle.main --run                  # langkah 7: semua skenario x semua konfigurasi
    python -m soal2_obstacle.main --run --scen 7 --algo apf_bug2 --trace   # satu percobaan + lintasan CSV (utk Simulink)
    python -m soal2_obstacle.main --offline              # validasi algoritma di simulator 2D (tanpa CoppeliaSim)
"""
from __future__ import annotations

import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from common.logger import TrialLogger  # noqa: E402
from soal2_obstacle import config as cfg  # noqa: E402
from soal2_obstacle.runner import run_scenario  # noqa: E402
from soal2_obstacle.scenarios import SCENARIOS  # noqa: E402


def run_all(robot, log, scen_ids, algos, do_trace=False, tag="coppelia"):
    for sc in SCENARIOS:
        if scen_ids and sc["id"] not in scen_ids:
            continue
        for p in cfg.CONFIGS:
            if algos and p.name not in algos:
                continue
            trace = [] if do_trace else None
            r = run_scenario(robot, sc, p, cfg.T_LIMIT, trace)
            r.update(source=tag, eta=p.eta, rho0=p.rho0, d_follow=p.d_follow)
            log.log(**r)
            print({k: r[k] for k in ("scenario", "algo", "success", "goals_reached", "collisions", "time_s",
                                      "path_m", "min_clearance_m")})
            if trace:
                path = os.path.join(os.path.dirname(log.path), f"soal2_trace_s{sc['id']}_{p.name}_{tag}.csv")
                np.savetxt(path, np.array([t[:8] for t in trace], dtype=object), delimiter=",", fmt="%s",
                           header="t,x,y,theta,v,w,clearance,mode", comments="")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--info", action="store_true")
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--offline", action="store_true")
    ap.add_argument("--scen", type=int, nargs="*")
    ap.add_argument("--algo", nargs="*")
    ap.add_argument("--trace", action="store_true")
    a = ap.parse_args()

    if a.offline:
        from soal2_obstacle.offline_sim import OfflineRobot
        log = TrialLogger("soal2_offline")
        run_all(OfflineRobot(), log, a.scen, a.algo, a.trace, tag="offline")
        print("log:", log.path)
    elif a.info or a.run:
        from soal2_obstacle.robot import P3DXRobot
        r = P3DXRobot(cfg)
        r.start()
        r.setup()
        try:
            if a.info:
                print(f"jari-jari roda R = {r.R:.4f} m | jarak antar-roda L = {r.L:.4f} m")
                for i, (p, ang) in enumerate(r.sonar_pose):
                    print(f"sonar[{i:2d}] posisi (x,y) = {p}  arah = {ang:7.1f} deg")
            if a.run:
                log = TrialLogger("soal2")
                run_all(r, log, a.scen, a.algo, a.trace)
                print("log:", log.path)
        finally:
            r.stop()
    else:
        ap.print_help()
