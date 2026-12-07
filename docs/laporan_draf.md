---
title: "Laporan Akhir PjBL Semester 5 — Proyek 3: Robot Industri"
subtitle: "Soal 1 Pick and Place · Soal 2 Obstacle Avoidance · Soal 3 Sorting Robot"
---

> **DRAF.** Teks bertanda **[ISI]** menunggu angka dari CoppeliaSim/MATLAB. Tidak ada angka simulator yang diisi dari perkiraan. Satu-satunya angka yang sudah ada berasal dari simulator 2D offline dan diberi label jelas.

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
**[ISI]** Tabel hasil identifikasi: nilai parameter, RMS galat (mm), jumlah pose.

## 2.4 Kinematika diferensial, APF, dan Bug2 (Soal 2)
`φR = (2v + ωL)/(2R)`, `φL = (2v − ωL)/(2R)`; go-to-goal `v = K₁ρ max(0,cos α)`, `ω = K₂α`.
APF: gaya atraktif konik–kuadratik, repulsif `η(1/ρ − 1/ρ₀)/ρ²`, ditambah komponen vortex. Mode Bug2 aktif saat kemajuan menuju goal terhenti; keluar bila dekat garis-m dan lebih dekat ke goal daripada titik-hit.

## 2.5 Klasifikasi warna dan prediksi posisi (Soal 3)
Rata-rata RGB piksel berwarna → HSV → jendela hue atau nearest-centroid. Prediksi balok bergerak `p̂(t) = p₀ + v_b(t − t₀)`.

## 2.6 State machine
**[ISI]** Sisipkan diagram state Soal 1 dan Soal 3 (sumber mermaid di `docs/derivasi_dan_desain.md` §2.1 dan §4.2).

# 3. Soal 1 — Pick and Place

## 3.1 Pelajari scene
**[ISI]** Hasil `--teach` (arah tiap sendi), batas sendi, geometri hasil `--calibrate`.

## 3.2 Hasil simulasi
**[ISI]** Hasil `python -m analysis.kpi soal1 "logs/soal1_*.csv"` (≥ 30 siklus):

| Kriteria | Target | Hasil | Memenuhi? |
|---|---|---|---|
| Keberhasilan pindah balok | ≥ 95 % | [ISI] | |
| Galat FK vs simulator | ≤ 1 mm | [ISI] | |
| Galat posisi balok di konveyor | ≤ 5 mm | [ISI] | |
| Waktu siklus per balok | turun setelah optimasi | [ISI] | |
| Kehalusan gerak | tanpa hentakan/tabrakan | [ISI] (grafik sendi) | |

## 3.3 Optimasi (langkah 7)
**[ISI]** Tabel sebelum/sesudah dari `optimize.py` (parameter: `v_scale`, `approach_h`, urutan, profil), dengan n dan simpangan baku. Periksa dulu apakah waktu tunggu zona letak, bukan kecepatan lengan, yang mendominasi siklus.

## 3.4 Simulink vs CoppeliaSim
**[ISI]** Gambar `soal1_simulink_vs_coppelia.png`, ωn dan ζ tiap sendi, RMS dan galat maks.

## 3.5 Analisis kegagalan
**[ISI]** Rekap kolom `reason` pada log (grasp gagal, IK gagal, galat letak > 5 mm, timeout zona) beserta penyebab dan perbaikan.

# 4. Soal 2 — Obstacle Avoidance

## 4.1 Pelajari scene
**[ISI]** Jari-jari roda R, jarak antar-roda L, pose dan arah 16 sonar (`--info`).

## 4.2 Hasil
**[ISI]** Hasil `python -m analysis.kpi soal2 "logs/soal2_*.csv"` dari CoppeliaSim, 10 skenario × 3 konfigurasi:

| Kriteria | Target | APF | APF + Bug2 | APF + Bug2 (param. 2) |
|---|---|---|---|---|
| Skenario tuntas | ≥ 8/10 | [ISI] | [ISI] | [ISI] |
| Tabrakan | 0 | [ISI] | [ISI] | [ISI] |
| Lolos jalan buntu | wajib | [ISI] | [ISI] | [ISI] |
| Waktu tempuh, panjang lintasan | dibandingkan | [ISI] | [ISI] | [ISI] |
| Jarak aman minimum | dilaporkan | [ISI] | [ISI] | [ISI] |

**Validasi awal offline (simulator 2D buatan sendiri, bukan CoppeliaSim):** APF murni menuntaskan 6/10 dan gagal di semua skenario jalan buntu; APF + Bug2 10/10 tanpa tabrakan; set parameter kedua (η = 0,15; ρ₀ = 1,0; d_follow = 0,55) 8/10 dengan satu tabrakan. Hasil ini hanya menunjukkan logika algoritma; pengaruh dinamika roda dan sonar nyata harus dilihat di CoppeliaSim.

## 4.3 Simulink vs CoppeliaSim
**[ISI]** Gambar lintasan, τ hasil identifikasi, RMS deviasi lintasan.

## 4.4 Analisis kegagalan dan perbandingan algoritma
**[ISI]** Skenario yang gagal, penyebab (minimum lokal, sonar buta, osilasi), dan pengaruh parameter.

# 5. Soal 3 — Sorting Robot

## 5.1 Pelajari scene dan klasifikasi warna
**[ISI]** Geometri Dobot, 50 sampel per kelas (`color_samples.csv`), confusion matrix dari data uji baru untuk HSV-window dan nearest-centroid, akurasi (target ≥ 98 %).

## 5.2 Hasil sesi 5 menit
**[ISI]** Hasil `python -m analysis.kpi soal3 "logs/soal3_sweep_*.csv"`:

| Kriteria | Target | Mode stop | Mode predict |
|---|---|---|---|
| Akurasi klasifikasi warna | ≥ 98 % | [ISI] | [ISI] |
| Ketepatan sortir | ≥ 95 % | [ISI] | [ISI] |
| Balok terlewat | ≤ 5 % | [ISI] | [ISI] |
| Throughput (balok benar/menit) | naik setelah optimasi | [ISI] | [ISI] |
| Sesi penuh 5 menit tanpa intervensi | ya | [ISI] | [ISI] |

## 5.3 Kecepatan konveyor optimal
**[ISI]** Grafik throughput terhadap kecepatan dan kecepatan terbaik yang memenuhi akurasi ≥ 95 % dan terlewat ≤ 5 %.

## 5.4 Model Simulink/Stateflow vs CoppeliaSim
**[ISI]** Isi `Tc_*` dari rata-rata `cycle_time_s`, tumpuk throughput model dengan hasil CoppeliaSim, jelaskan selisihnya.

## 5.5 Analisis kegagalan
**[ISI]** Rekap `reason` (warna tak terbaca, grasp gagal, balok lolos) dan galat prediksi `grasp_err_mm`.

# 6. Pembahasan Lintas Soal
**[ISI]** Persamaan komponen (trajektori, kinematika, state machine), keterbatasan model (tanpa dinamika penuh, suction kinematik, pose dari simulator), dan pelajaran.

# 7. Kesimpulan
**[ISI]** Satu paragraf per soal: target yang tercapai atau tidak, dengan angka dari bab 3–5.

# Lampiran
- A. Logbook (`docs/logbook_template.md`, dirujuk ke nama berkas log).
- B. Daftar berkas log CSV dan commit Git.
- C. Tautan video demo (≤ 3 menit) dan PPT.
- D. Derivasi lengkap: `docs/derivasi_dan_desain.md`.
