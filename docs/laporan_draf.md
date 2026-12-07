---
title: "Laporan Akhir PjBL Semester 5 — Proyek 3: Robot Industri"
subtitle: "Soal 1 Pick and Place · Soal 2 Obstacle Avoidance · Soal 3 Sorting Robot"
---

> **DRAF.** Angka CoppeliaSim berasal dari scene buatan sendiri (`scenes/`), CoppeliaSim 4.9.0 headless; rinciannya di `docs/hasil_simulasi.md` dan `results/`. Teks bertanda **[ISI]** menunggu MATLAB, gambar, identitas, atau tulisan kelompok.

**Kelompok:** [ISI nama dan NRP anggota] · **Dosen:** [ISI] · **Tanggal:** [ISI]

# 1. Pendahuluan

## 1.1 Latar belakang dan tujuan
Proyek ini menyelesaikan tiga soal robot industri yang disimulasikan di CoppeliaSim, dengan program kendali Python (ZMQ Remote API) dan pemodelan sistem kendali di MATLAB/Simulink. Tujuan tiap soal:

1. **Pick and place** — lengan Dobot Magician memindahkan beberapa balok dari meja ke konveyor secara otomatis dan presisi.
2. **Obstacle avoidance** — Pioneer P3DX mencapai target berurutan dan lolos dari jalan buntu.
3. **Sorting** — Dobot di samping konveyor mengklasifikasi balok berwarna dan memasukkannya ke wadah sesuai warna, terus-menerus.

## 1.2 Ketentuan yang dipatuhi
Kinematika, trajektori, dan navigasi ditulis sendiri (tanpa `simIK`, `simOMPL`, atau pustaka robotika siap pakai); hanya kelas `Robot` yang memanggil simulator; dimensi robot dan batas sendi dibaca atau diidentifikasi dari scene; robot berjalan tanpa intervensi; setiap percobaan, termasuk yang gagal, dicatat ke log CSV; repositori Git per kelompok.

## 1.3 Arsitektur perangkat lunak
Kelas `Robot` (satu-satunya pemanggil simulator) menyediakan sensor, aktuator, dan pengukuran. Di atasnya: perencana trajektori (`common/trajectory.py`), kinematika (`common/dobot_kin.py`), primitif gerak (`common/motion.py`), dan controller berbasis state machine per soal. Log CSV ditulis oleh `common/logger.py` dan direkap oleh `analysis/kpi.py`.

# 2. Landasan Teori dan Desain Algoritma

*(Salin dan ringkas dari `docs/derivasi_dan_desain.md`; tiap rumus di bawah harus bisa diturunkan ulang saat wawancara.)*

## 2.1 Profil trajektori
Profil quintic `s = 10τ³ − 15τ⁴ + 6τ⁵` dan trapesium (fraksi akselerasi f). Durasi sinkron semua sendi
`T = max_j max(k_v D_j/vmax_j, √(k_a D_j/amax_j))`.

## 2.2 Kinematika Dobot (Soal 1 dan 3)
Model bidang lengan: `r = L₁ sin q₂ + L₂ cos q₃ + r_off`, `z = L₁ cos q₂ + L₂ sin q₃ + z_off`, `p = (r cos q₁, r sin q₁, z)`.
IK: `q₁ = atan2(y,x)`; `cos δ = (r'² + z'² − L₁² − L₂²)/(2L₁L₂)`; `α₁ = atan2(z',r') − atan2(L₂ sin δ, L₁ + L₂ cos δ)`; `q₂ = π/2 − α₁`, `q₃ = α₁ + δ`.
Parameter `L₁, L₂, r_off, z_off` dan pemetaan sendi diidentifikasi dari pengukuran posisi ujung di simulator.
Identifikasi dari 80 pose: RMS galat 0,14 mm; nilai parameter di `soal1_pick_place/geometry.json`. Galat FK pada pose acak: maks 0,50 mm, rata-rata 0,10 mm.

## 2.4 Kinematika diferensial, APF, dan Bug2 (Soal 2)
`φR = (2v + ωL)/(2R)`, `φL = (2v − ωL)/(2R)`; go-to-goal `v = K₁ρ max(0,cos α)`, `ω = K₂α`.
APF: gaya atraktif konik–kuadratik, repulsif `η(1/ρ − 1/ρ₀)/ρ²`, ditambah komponen vortex. Mode Bug2 aktif saat kemajuan menuju goal terhenti; keluar bila dekat garis-m dan lebih dekat ke goal daripada titik-hit.

## 2.5 Klasifikasi warna dan prediksi posisi (Soal 3)
Rata-rata RGB piksel berwarna → HSV → jendela hue atau nearest-centroid. Prediksi balok bergerak `p̂(t) = p₀ + v_b(t − t₀)`.

## 2.6 State machine
**[ISI]** Sisipkan diagram state Soal 1 dan Soal 3 (sumber mermaid di `docs/derivasi_dan_desain.md` §2.1 dan §4.2).

# 3. Soal 1 — Pick and Place

## 3.1 Pelajari scene
Batas sendi dibaca dari scene: sendi 1 ±90°, sendi 2 0–85°, sendi 3 −10°–75°, sendi 4 ±90°; kecepatan maks 0,38 rad/s (sendi 1–3). **[ISI]** Hasil `--teach` (arah tiap sendi).

## 3.2 Hasil simulasi

| Kriteria | Target | Dasar (n=30) | Optimasi (n=30) | Memenuhi? |
|---|---|---|---|---|
| Keberhasilan pindah balok | ≥ 95 % | 100 % | 100 % | ya |
| Galat FK di titik kerja | ≤ 1 mm | 0,21 mm | 0,56 mm | ya |
| Galat posisi balok di konveyor | ≤ 5 mm | 0,03 mm | 2,19 mm | ya |
| Waktu siklus per balok | turun setelah optimasi | 16,7 s | 10,8 s | ya |
| Kehalusan gerak | tanpa hentakan/tabrakan | **[ISI]** grafik sendi dari `results/soal1_trace_last_round.csv` | | |

## 3.3 Optimasi (langkah 7)
Parameter terpilih: `v_scale=0.8`, `approach_h=0.04 m`, urutan terjauh dulu, profil trapesium (tabel semua kandidat di `docs/hasil_simulasi.md`). Kecepatan sendi di scene menjadi pembatas: `v_scale=1.0` membuat semua siklus gagal.

## 3.4 Simulink vs CoppeliaSim
**[ISI]** Gambar `soal1_simulink_vs_coppelia.png`, ωn dan ζ tiap sendi, RMS dan galat maks.

## 3.5 Analisis kegagalan
Selama pengembangan: (1) suction menyenggol balok karena gerak turun dimulai sebelum sendi sampai (galat letak sekitar 9–11 mm) — diperbaiki dengan menahan target akhir; (2) sabuk berjalan saat peletakan menggeser balok — sabuk dihentikan selama peletakan; (3) `v_scale=1.0` melampaui kemampuan sendi.

# 4. Soal 2 — Obstacle Avoidance

## 4.1 Pelajari scene
R = 0,0975 m, L = 0,331 m (dibaca dari scene). **[ISI]** Tabel pose dan arah 16 sonar dari `--info`.

## 4.2 Hasil

| Kriteria | Target | APF | APF + Bug2 | APF + Bug2 (param. 2) |
|---|---|---|---|---|
| Skenario tuntas | ≥ 8/10 | 7/10 | 10/10 | 8/10 |
| Tabrakan | 0 | 0 | 0 | 0 |
| Lolos jalan buntu (7–9) | wajib | tidak | ya | ya |
| Waktu, lintasan, jarak aman | dibandingkan | lihat `docs/hasil_simulasi.md` | | |

## 4.3 Simulink vs CoppeliaSim
**[ISI]** Gambar lintasan, τ hasil identifikasi, RMS deviasi lintasan.

## 4.4 Analisis kegagalan dan perbandingan algoritma
APF murni gagal (timeout) pada skenario 7–9 karena minimum lokal di rintangan U. Set parameter kedua gagal pada skenario 4 dan 6: jangkauan repulsif yang lebar menambah jarak aman tetapi menghambat jalur sempit. **[ISI]** Gambar lintasan.

# 5. Soal 3 — Sorting Robot

## 5.1 Pelajari scene dan klasifikasi warna
50 sampel latih per kelas (`soal3_sorting/color_samples.csv`) dan 50 sampel uji baru per kelas: nearest-centroid 100 %, jendela HSV 100 % (target ≥ 98 %); confusion matrix di `results/soal3_klasifikasi_dan_fk.txt`. Warna di simulasi ideal (tanpa derau cahaya).

## 5.2 Hasil sesi 5 menit

| Kriteria | Target | Mode stop (0,12 m/s) | Mode predict (0,05 m/s) |
|---|---|---|---|
| Akurasi klasifikasi warna | ≥ 98 % | 100 % | 100 % |
| Ketepatan sortir | ≥ 95 % | 100 % | 100 % |
| Balok terlewat | ≤ 5 % | 0 % | **78 % (tidak memenuhi)** |
| Throughput (balok benar/menit) | naik setelah optimasi | 2,2 → 2,6 | 2,6 |
| Sesi penuh 5 menit tanpa intervensi | ya | ya | ya |

Angka 2,2 adalah kondisi dasar (0,05 m/s, menunggu di HOME).

## 5.3 Kecepatan konveyor optimal
Mode stop dengan 0,12 m/s memberi throughput tertinggi (2,6 balok/menit) yang memenuhi akurasi ≥ 95 % dan terlewat ≤ 5 %. **[ISI]** Grafik throughput terhadap kecepatan dari `results/soal3_sweep.csv`.

## 5.4 Model Simulink/Stateflow vs CoppeliaSim
**[ISI]** Isi `Tc_*` dari rata-rata `cycle_time_s`, tumpuk throughput model dengan hasil CoppeliaSim, jelaskan selisihnya.

## 5.5 Analisis kegagalan
Mode predict: semua percobaan ambil berhasil sampai 0,05 m/s (galat xy 3,2–3,4 mm); pada 0,08 m/s setengahnya gagal dan pada 0,12 m/s semuanya gagal. Balok terlewat pada kecepatan rendah terjadi karena balok datang saat lengan masih bekerja (siklus sekitar 12,6 s).

# 6. Pembahasan Lintas Soal
**[ISI]** Persamaan komponen (trajektori, kinematika, state machine), keterbatasan model (tanpa dinamika penuh, suction kinematik, pose dari simulator), dan pelajaran.

# 7. Kesimpulan
**[ISI]** Satu paragraf per soal: target yang tercapai atau tidak, dengan angka dari bab 3–5.

# Lampiran
- A. Logbook (`docs/logbook_template.md`, dirujuk ke nama berkas log).
- B. Daftar berkas log CSV dan commit Git.
- C. Tautan video demo (≤ 3 menit) dan PPT.
- D. Derivasi lengkap: `docs/derivasi_dan_desain.md`.
