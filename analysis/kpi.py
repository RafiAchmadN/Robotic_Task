"""Rekap KPI dari log CSV semua soal (hanya csv + numpy). Hasilnya dimasukkan ke bab Analisis laporan.

    python -m analysis.kpi soal1  logs/soal1_*.csv
    python -m analysis.kpi soal1  logs/soal1_opt_*.csv --group p_v_scale p_approach_h p_order p_profile
    python -m analysis.kpi soal2  logs/soal2_*.csv
    python -m analysis.kpi soal3  logs/soal3_sweep_*.csv
Kolom "n" selalu ditampilkan; jangan melaporkan rata-rata tanpa n (dan simpangan baku) di laporan.
"""
from __future__ import annotations

import argparse
import csv
import glob
from collections import defaultdict

import numpy as np


def load(paths):
    rows = []
    for p in paths:
        for f in glob.glob(p):
            for r in csv.DictReader(open(f)):
                r["_file"] = f
                rows.append(r)
    return rows


def num(rows, key):
    out = []
    for r in rows:
        try:
            v = float(r.get(key, ""))
            if not np.isnan(v):
                out.append(v)
        except (TypeError, ValueError):
            pass
    return np.array(out)


def ms(rows, key, nd=2):
    x = num(rows, key)
    return f"{x.mean():.{nd}f} ± {x.std(ddof=1) if len(x) > 1 else 0:.{nd}f}" if len(x) else "-"


def group(rows, keys):
    g = defaultdict(list)
    for r in rows:
        g[tuple(r.get(k, "") for k in keys)].append(r)
    return g


def table(header, body):
    w = [max(len(str(x)) for x in col) for col in zip(header, *body)]
    line = lambda r: " | ".join(str(x).ljust(wi) for x, wi in zip(r, w))
    print(line(header)); print("-+-".join("-" * wi for wi in w))
    for r in body:
        print(line(r))


def soal1(rows, keys):
    rows = [r for r in rows if r.get("trial")]
    keys = keys or ["p_v_scale", "p_approach_h", "p_order", "p_profile"]
    body = []
    for k, rs in sorted(group(rows, keys).items()):
        ok = [r for r in rs if r["success"] == "1"]
        body.append([*k, len(rs), f"{100 * len(ok) / len(rs):.1f}", f"{100 * np.mean([r['first_try'] == '1' for r in rs]):.1f}",
                     ms(ok, "place_err_mm"), f"{num(rs, 'fk_err_mm').max():.3f}" if len(num(rs, 'fk_err_mm')) else "-",
                     ms(ok, "cycle_time_s"), ms(rs, "max_joint_acc", 1)])
    table([*[x.replace("p_", "") for x in keys], "n", "sukses%", "1x-coba%", "galat letak mm", "FK maks mm",
           "waktu siklus s", "acc maks rad/s²"], body)
    print("\nTarget: sukses >= 95 %, FK <= 1 mm, galat letak <= 5 mm, waktu siklus turun setelah optimasi.")


def soal2(rows, keys):
    rows = [r for r in rows if r.get("scenario")]
    for algo, rs in sorted(group(rows, ["algo"]).items()):
        done = [r for r in rs if r["success"] == "1"]
        print(f"\n== {algo[0]}: {len(done)}/{len(rs)} skenario tuntas, tabrakan total = {int(num(rs, 'collisions').sum())}")
        body = [[r["scenario"], r["name"], r["success"], r["goals_reached"] + "/" + r["goals"], r["collisions"],
                 r["time_s"], r["path_m"], r["min_clearance_m"], r.get("wall_entries", "")] for r in rs]
        table(["skn", "nama", "ok", "target", "tabrak", "waktu s", "lintasan m", "jarak aman min m", "masuk wall"], body)
    print("\nTarget: tuntas >= 8/10, tabrakan 0, jalan buntu wajib lolos, waktu/lintasan/jarak aman dilaporkan.")


def soal3(rows, keys):
    ses = [r for r in rows if r.get("kind") == "session"]
    body = [[r["p_mode"], r["belt_speed"], r["spawned"], r["sorted_ok"], r["sorted_wrong"], r["missed"],
             f"{100 * float(r['sorted_accuracy']):.1f}", f"{100 * float(r['missed_rate']):.1f}",
             f"{float(r['throughput_per_min']):.2f}"] for r in ses]
    table(["mode", "v m/s", "muncul", "benar", "salah", "terlewat", "akurasi sortir %", "terlewat %", "throughput/mnt"], body)
    blk = [r for r in rows if r.get("kind") == "block"]
    if blk:
        print(f"\nAkurasi klasifikasi warna (per balok): {100 * np.mean([r['class_ok'] == '1' for r in blk]):.2f} %  n={len(blk)}")
    print("\nTarget: klasifikasi >= 98 %, sortir >= 95 %, terlewat <= 5 %, sesi 5 menit tanpa intervensi.")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("soal", choices=["soal1", "soal2", "soal3"])
    ap.add_argument("files", nargs="+")
    ap.add_argument("--group", nargs="*")
    a = ap.parse_args()
    {"soal1": soal1, "soal2": soal2, "soal3": soal3}[a.soal](load(a.files), a.group)
