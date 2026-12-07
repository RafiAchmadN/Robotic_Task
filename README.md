# PjBL Semester 5 — Proyek 3: Robot Industri (Soal 1–3)

Kode Python (ZMQ Remote API, numpy), skrip MATLAB/Simulink, analisis KPI, dan dokumen desain untuk:

1. **Soal 1** — Pick and place Dobot Magician → `soal1_pick_place/`
2. **Soal 2** — Obstacle avoidance Pioneer P3DX (APF + Bug2) → `soal2_obstacle/`
3. **Soal 3** — Sorting robot Dobot + sensor warna → `soal3_sorting/`

## Status yang jujur

| Bagian | Status |
|---|---|
| FK/IK Dobot, identifikasi geometri, trajektori | **Teruji offline** (`tests/`) pada model sintetis |
| State machine Soal 1 & 3 | **Teruji pada robot palsu** (`tests/fakes.py`) — logika dan urutan state, bukan fisika CoppeliaSim |
| Algoritma navigasi Soal 2 | **Teruji pada simulator 2D buatan sendiri** (`--offline`); hasil di `docs/derivasi_dan_desain.md` §3.5 |
| Panggilan ke CoppeliaSim (`robot.py`, `common/*_robot.py`) | **Belum pernah dijalankan** — scene kelas tidak tersedia saat penulisan. Nama objek di `config.py` adalah tebakan; ambil nama asli dengan `tools/dump_scene.py` |
| Skrip MATLAB/Simulink (`matlab/`) | **Belum dijalankan** (tidak ada MATLAB) |
| Angka KPI CoppeliaSim, video, PPT, laporan | Belum ada — dihasilkan setelah menjalankan di scene |

CoppeliaSim yang terpasang di komputer ini adalah versi lama (4.0, API legacy `sim.py` port 1998). Soal meminta **ZMQ Remote API**
(CoppeliaSim ≥ 4.3 — "satu versi untuk seluruh kelas"); kode ini ditulis untuk ZMQ.

## Pemasangan

```bash
pip install numpy coppeliasim-zmqremoteapi-client
```

Buka scene soal di CoppeliaSim (jangan Play — skrip yang memulai simulasi dalam mode stepping), lalu jalankan dari folder ini.

## Alur kerja tiap soal

```bash
python tools/dump_scene.py                       # semua objek + batas sendi → isi config.py tiap soal

# Soal 1
python -m soal1_pick_place.main --teach          # uji arah sendi
python -m soal1_pick_place.main --calibrate      # → geometry.json (RMS harus ≲ 1 mm)
python -m soal1_pick_place.main --fk-test 50
python -m soal1_pick_place.main --cycles 30
python -m soal1_pick_place.optimize

# Soal 2
python -m soal2_obstacle.main --info
python -m soal2_obstacle.main --run
python -m soal2_obstacle.main --run --scen 7 --algo apf_bug2 --trace

# Soal 3
python -m soal3_sorting.main --teach && python -m soal3_sorting.main --calibrate
python -m soal3_sorting.main --samples 50 && python -m soal3_sorting.main --eval 50
python -m soal3_sorting.main --session --mode stop
python -m soal3_sorting.main --session --mode predict --speed 0.08
python -m soal3_sorting.main --sweep

# Rekap & uji
python -m analysis.kpi soal1 "logs/soal1_*.csv"
python -m unittest discover tests
python -m soal2_obstacle.main --offline          # validasi algoritma tanpa simulator
```

## Hal yang kemungkinan perlu disesuaikan di scene

* **Suction**: default kinematik (balok di-*parent*-kan ke ujung saat dalam `ATTACH_DIST`). Bila scene memakai signal suction, isi `SUCTION_SIGNAL`.
* **Konveyor**: `set_conveyor` memakai custom data `__ctrl__` (model konveyor CoppeliaSim) atau `CONVEYOR_SIGNAL`.
* **Titik letak Soal 1**: isi `PLACE_TARGET` (dummy di permukaan sabuk); tanpa itu z diambil dari sensor (kurang akurat).
* **Koordinat skenario Soal 2** (`scenarios.py`) mengandaikan arena ± 1,8 m; geser sesuai ukuran arena. Dinding/kotak dibuat otomatis, pot tanaman scene dipindah.
* **Soal 3**: balok bawaan scene diparkir; sesi memakai balok hasil salin dari cetakan (`BLOCK_TEMPLATE`) dengan warna acak.
* Aturan penugasan dipatuhi: tanpa `simIK`/`simOMPL`, hanya kelas `Robot` yang memanggil simulator, dimensi dibaca/diidentifikasi dari scene, tiap percobaan (termasuk gagal) masuk log CSV.

## Struktur

```
common/        robot_base, dobot_robot, dobot_kin, trajectory, motion, logger
soal1_pick_place/  config, robot, controller (state machine), main, optimize
soal2_obstacle/    config, robot, navigation (APF, Bug2), scenarios, runner, offline_sim, main
soal3_sorting/     config, robot, classifier, controller (state machine), main
analysis/kpi.py    rekap KPI dari log
matlab/            model Simulink per soal
docs/              derivasi_dan_desain.md, logbook_template.md
tests/             uji offline + robot palsu
```
