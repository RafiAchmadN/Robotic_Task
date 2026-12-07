# PjBL Semester 5 — Proyek 3: Robot Industri (Soal 1–3)

Kode Python (ZMQ Remote API, numpy), skrip MATLAB/Simulink, analisis KPI, dan dokumen desain untuk:

1. **Soal 1** — Pick and place Dobot Magician → `soal1_pick_place/`
2. **Soal 2** — Obstacle avoidance Pioneer P3DX (APF + Bug2) → `soal2_obstacle/`
3. **Soal 3** — Sorting robot Dobot + sensor warna → `soal3_sorting/`

## Menjalankan (tidak perlu menyesuaikan apa pun)

Scene siap pakai ada di `scenes/`; `config.py`, geometri Dobot (`geometry.json`) dan classifier warna sudah cocok
dengan scene tersebut. Setiap program **memuat scene-nya sendiri**.

Sekali saja:

```bash
python3 -m venv .venv
```

```bash
.venv/bin/pip install -r requirements.txt
```

Lalu buka **CoppeliaSim 4.9** (biarkan kosong, tidak perlu membuka scene atau menekan Play) dan jalankan dari folder ini:

```bash
.venv/bin/python -m soal1_pick_place.main --cycles 30
```

```bash
.venv/bin/python -m soal2_obstacle.main --run
```

```bash
.venv/bin/python -m soal3_sorting.main --session --mode stop --optimized
```

Perintah lain:

```bash
# Soal 1
.venv/bin/python -m soal1_pick_place.main --teach          # uji arah sendi
.venv/bin/python -m soal1_pick_place.main --calibrate      # identifikasi ulang geometri (opsional)
.venv/bin/python -m soal1_pick_place.main --fk-test 50
.venv/bin/python -m soal1_pick_place.optimize              # optimasi, +- 300 siklus

# Soal 2
.venv/bin/python -m soal2_obstacle.main --info
.venv/bin/python -m soal2_obstacle.main --run --scen 7 --algo apf_bug2 --trace

# Soal 3
.venv/bin/python -m soal3_sorting.main --samples 50        # ambil ulang sampel warna (opsional)
.venv/bin/python -m soal3_sorting.main --eval 50           # confusion matrix
.venv/bin/python -m soal3_sorting.main --session --mode predict --speed 0.02 --optimized
.venv/bin/python -m soal3_sorting.main --sweep             # semua kecepatan, 5 menit per sesi

# Rekap & uji
.venv/bin/python -m analysis.kpi soal1 "logs/soal1_*.csv"
.venv/bin/python -m unittest discover tests
.venv/bin/python tools/build_scenes.py                     # bangun ulang scene dari nol
```

Catatan: bila log CoppeliaSim menampilkan peringatan Python (`No module named 'zmq'`), program tetap berjalan.
Port lain dapat dipakai lewat variabel lingkungan `COPPELIA_PORT`.

## Status

| Bagian | Status |
|---|---|
| Soal 1, 2, 3 di CoppeliaSim 4.9.0 rev6 | **Sudah dijalankan** (mode headless); hasil di `docs/hasil_simulasi.md`, log di `results/` |
| Uji offline (`tests/`) | 20 uji lulus |
| Skrip MATLAB/Simulink (`matlab/`) | **Belum dijalankan** (tidak ada MATLAB) |
| Video, PPT, logbook, laporan final | Belum dibuat |

## Isi scene (buatan sendiri, `tools/build_scenes.py`)

Scene ini **bukan** scene resmi kelas. Bila dosen membagikan scene sendiri, nama objek di `config.py` perlu disesuaikan
(`tools/dump_scene.py` menampilkan daftarnya) dan Dobot perlu dikalibrasi ulang.

* Model Dobot Magician dan Pioneer P3DX dari pustaka bawaan CoppeliaSim; skrip demo bawaannya dibuang.
* Konveyor sederhana buatan sendiri (kecepatan diatur signal `beltVel`).
* Suction **kinematik**: balok di-*parent*-kan ke ujung bila berjarak <= 15 mm; bukan model gaya isap.
* Soal 3: balok diumpankan dengan menyalin `/blockTemplate`, warna diacak (seed tetap).
* Batas kecepatan/percepatan sendi Dobot dibaca dari scene (0,38 rad/s untuk tiga sendi pertama).

## Struktur

```
common/        robot_base, dobot_robot, dobot_kin, trajectory, motion, logger
soal1_pick_place/  config, robot, controller (state machine), main, optimize
soal2_obstacle/    config, robot, navigation (APF, Bug2), scenarios, runner, offline_sim, main
soal3_sorting/     config, robot, classifier, controller (state machine), main
analysis/kpi.py    rekap KPI dari log
matlab/            model Simulink per soal
scenes/            scene siap pakai (.ttt) untuk Soal 1-3
results/           log CSV hasil simulasi
docs/              derivasi_dan_desain.md, hasil_simulasi.md, laporan_draf.md, logbook_template.md
tests/             uji offline + robot palsu
```
