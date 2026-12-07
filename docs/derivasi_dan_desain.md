# Derivasi dan Desain — PjBL Robot Industri (Soal 1–3)

Dokumen ini adalah bahan bab *Desain Algoritma* laporan (20 %) sekaligus bahan wawancara *Pemahaman Teori* (15 %: menurunkan ulang rumus).
Angka hasil simulasi CoppeliaSim ada di `docs/hasil_simulasi.md`. Angka offline di §3.5 berasal dari simulator 2D buatan sendiri (ditandai jelas).

---

## 0. Pustaka bersama

| Berkas | Isi |
|---|---|
| `common/trajectory.py` | profil trapesium & quintic, durasi minimum dari v/a maks, MoveJ & MoveL |
| `common/dobot_kin.py` | FK, IK (dua cabang), pemilihan cabang, identifikasi geometri dari data simulator |
| `common/dobot_robot.py`, `common/robot_base.py` | kelas **Robot** — satu-satunya pemanggil simulator (aturan MP3) |
| `common/motion.py` | MoveJ / MoveL / move_above / tracking target bergerak di atas kelas Robot |
| `common/logger.py` | log CSV per percobaan (termasuk gagal) |

### 0.1 Profil trajektori

Profil ternormalisasi `s(τ)`, `τ = t/T`, `s(0)=0`, `s(1)=1`; posisi `x(t) = x₀ + s(τ)(x₁ − x₀)`.

* **Quintic**: `s = 10τ³ − 15τ⁴ + 6τ⁵` → `v` dan `a` nol di kedua ujung; puncak `v = 1,875 D/T`, `a = 5,7735 D/T²`.
* **Trapesium** (fraksi akselerasi `f`, di kode 0,2): `v_p = D/(T(1−f))`, `a = D/(f(1−f)T²)`.

Durasi sinkron semua sendi agar tidak melampaui `v_maks`, `a_maks`:

```
T = max_j max( k_v D_j / vmax_j ,  sqrt( k_a D_j / amax_j ) )
```

`(k_v, k_a) = (1,875 ; 5,7735)` untuk quintic, `(1/(1−f) ; 1/(f(1−f)))` untuk trapesium. Diuji di `tests/test_kinematics_traj.py`
(kecepatan/percepatan terukur tidak melebihi batas).

* **MoveJ** : interpolasi di ruang sendi (garis lurus di ruang sendi, melengkung di ruang kerja).
* **MoveL** : interpolasi garis lurus kartesian, IK di tiap sampel; gagal bila satu sampel di luar jangkauan (→ state FAULT, tercatat di log).

---

## 1. Kinematika Dobot Magician (Soal 1 & 3)

### 1.1 Model bidang lengan

Dobot punya mekanisme jajaran-genjang sehingga ujung selalu horizontal. Definisikan (frame basis, z ke atas):

* `q₁` yaw basis, `q₂` sudut lengan atas terhadap **vertikal**, `q₃` sudut lengan bawah terhadap **horizontal** (absolut), `q₄` rotasi ujung.
* `L₁`, `L₂` panjang lengan atas dan bawah.
* `r_off` = offset horizontal bahu → sumbu suction, `z_off` = tinggi bahu − turun suction.

Dalam bidang lengan (r, z):

```
r = L₁ sin q₂ + L₂ cos q₃ + r_off
z = L₁ cos q₂ + L₂ sin q₃ + z_off
p = ( r cos q₁ ,  r sin q₁ ,  z )
```

Hanya `r_off` dan `z_off` yang teramati dari posisi ujung (offset horizontal bahu dan offset ujung saling menjumlah, begitu pula yang vertikal),
sehingga model memakai dua parameter gabungan itu.

### 1.2 Invers (geometrik, tanpa simIK)

1. `q₁ = atan2(y, x)`.
2. Titik pergelangan relatif bahu: `r' = √(x²+y²) − r_off`, `z' = z − z_off`.
3. Sudut elevasi lengan atas `α₁ = π/2 − q₂`, lengan bawah `α₂ = q₃`; `δ = α₂ − α₁` (sudut tekuk siku).
4. Aturan kosinus: `cos δ = (r'² + z'² − L₁² − L₂²) / (2 L₁ L₂)`. Jika `|cos δ| > 1` → di luar jangkauan.
5. Dua cabang `δ = ±arccos(·)` (elbow-up/down). `α₁ = atan2(z', r') − atan2(L₂ sin δ, L₁ + L₂ cos δ)`.
6. `q₂ = π/2 − α₁`, `q₃ = α₁ + δ`.

`ik_select` memilih cabang yang berada dalam batas sendi (dibaca dari scene) dan terdekat dengan konfigurasi saat ini (menghindari lompatan).
Uji `fk(ik(p)) = p`: 200 titik acak, kedua cabang, galat < 1e-9 m (`test_fk_ik_roundtrip`).

### 1.3 Dimensi dibaca dari scene (bukan diketik)

Pemetaan sendi simulator → model: `q_model = A q_sim + o`, `A` segitiga-bawah dengan diagonal ±1 (arah sendi) dan kopling `q₃ ← q₂` (bila sendi
siku di scene bersifat relatif). `Robot.calibrate()` menggerakkan ±60 pose acak aman, membaca posisi ujung dari simulator, lalu
`fit_geometry` (Levenberg–Marquardt, semua kombinasi tanda × kopling × tebakan offset) mengidentifikasi `L₁, L₂, r_off, z_off, o`.
Hasil + RMS disimpan di `geometry.json`. Uji sintetis: parameter dengan tanda/offset non-trivial pulih dengan galat < 0,2 mm.
Langkah "uji arah tiap sendi" = `--teach` (tiap sendi digerakkan +0,15 rad, arah perpindahan ujung dicetak).

> **Anggapan yang harus dicek di scene**: model jajaran-genjang (q₃ absolut atau relatif terhadap lengan atas ditangani lewat kopling),
> poros q₁ melalui origin frame basis. Jika RMS identifikasi > 1 mm, anggapan ini yang pertama diperiksa.

### 1.4 Kriteria galat FK

`galat FK = ‖FK(q terbaca) − posisi ujung simulator‖` pada pose acak (`--fk-test`) dan pada tiap titik kerja (approach, grasp, place) tercatat
di kolom `fk_err_mm`. Target ≤ 1 mm.

---

## 2. Soal 1 — Pick and Place

### 2.1 State machine (`soal1_pick_place/controller.py`)

```mermaid
stateDiagram-v2
  [*] --> INIT
  INIT --> HOME
  HOME --> SELECT
  SELECT --> APPROACH : ada balok
  SELECT --> RETURN_HOME : antrean kosong
  APPROACH --> DESCEND : MoveJ ke atas balok
  DESCEND --> GRASP : MoveL turun
  GRASP --> LIFT : suction menempel
  GRASP --> LIFT : gagal, coba ulang (maks 1x)
  GRASP --> CHECK : gagal 2x -> dicatat
  LIFT --> TRANSIT : MoveL naik
  TRANSIT --> WAIT_ZONE : MoveJ ke atas zona letak
  WAIT_ZONE --> PLACE_DESCEND : sensor zona kosong
  WAIT_ZONE --> FAULT : timeout
  PLACE_DESCEND --> RELEASE : sabuk berhenti, MoveL turun
  RELEASE --> RETRACT : suction off, ukur galat letak
  RETRACT --> CHECK : MoveL naik, sabuk jalan, catat siklus
  CHECK --> SELECT : masih ada balok
  CHECK --> RETURN_HOME
  RETURN_HOME --> DONE
  FAULT --> [*]
```

Setiap MoveJ/MoveL diakhiri penahanan target (`Robot.hold`) sampai sendi dinamis menyusul. Batas kecepatan sendi dibaca dari scene.

Kegagalan IK/jangkauan (`MotionError`) pada state mana pun → siklus dicatat gagal, robot kembali ke HOME, ronde berhenti (FAULT).

### 2.2 Definisi KPI

| KPI | Definisi di kode |
|---|---|
| Keberhasilan | balok tersuction, dilepas, galat letak xy ≤ `PLACE_TOL` (5 mm), tidak ada grasp-gagal fatal |
| Galat FK | lihat 1.4 |
| Galat letak | jarak xy balok ke titik letak, 4 langkah setelah suction off, **dengan sabuk berhenti** selama peletakan |
| Waktu siklus | waktu simulasi dari SELECT sampai RETRACT selesai |
| Kehalusan | `max_joint_vel`, `max_joint_acc`, `rms_jerk` dari trace sendi aktual, + `track_err_rad`, `min_tip_z` (indikasi hentakan/tabrakan meja) |

### 2.3 Optimasi (langkah 7)

`optimize.py`: coordinate descent atas `v_scale`, `approach_h`, urutan ambil (`listed/nearest/farthest`), profil (`trap/quintic`).
Kandidat diterima bila keberhasilan ≥ 95 % **dan** waktu siklus rata-rata lebih kecil; tiap kandidat ≥ 30 siklus. Semua kandidat ada di log (kolom `p_*`),
sehingga tabel "sebelum vs sesudah" laporan = `python -m analysis.kpi soal1 logs/soal1_opt_*.csv`.
Catatan: waktu tunggu zona letak (menunggu sabuk mengosongkan zona) dapat mendominasi siklus; periksa `reason` dan waktu `WAIT_ZONE` sebelum menyimpulkan bahwa kecepatan lengan adalah bottleneck.

---

## 3. Soal 2 — Navigasi Pioneer P3DX

### 3.1 Kinematika diferensial dan pose control

`R` jari-jari roda, `L` jarak antar-roda (keduanya diukur dari scene di `P3DXRobot.setup`):

```
v = R (φR + φL)/2 ,  ω = R (φR − φL)/L     ⇒     φR = (2v + ωL)/(2R) ,  φL = (2v − ωL)/(2R)
```

Saturasi roda diskalakan seragam (arah gerak tetap). Go-to-goal (M4): `ρ = ‖g − p‖`, `α = atan2(Δy,Δx) − θ`; `v = K₁ ρ max(0, cos α)`, `ω = K₂ α`.

### 3.2 Sonar → frame robot (MP1)

Titik deteksi sensor `i` pada frame sensor `p_s` (dari `readProximitySensor`), matriks sensor→robot `T_i` (dibaca sekali dari scene):
`p_r = R_i p_s + t_i`. Hasilnya 2D (x,y) di frame robot dipakai semua algoritma. Diuji di `test_sonar_transform`.

### 3.3 Artificial Potential Field

Semua dalam frame robot. `F_att = k_att · û_goal · min(1, d/0,5)` (konik–kuadratik),
`F_rep = Σ_i η (1/ρ_i − 1/ρ₀)(1/ρ_i²) · û_menjauh` untuk `ρ_i < ρ₀`, dipotong di `f_rep_max`.
Tambahan **komponen vortex** `k_vortex |F_rep| · ⟂F_rep` (tanda dipilih menurut sisi goal, dengan histeresis) untuk memecah simetri saat rintangan
tepat di antara robot dan goal. Arah tujuan `atan2(F)`; `ω = K₂ e`, `v = min(v_max, K₁ρ)·max(0,cos e)`, dikalikan faktor jarak aman muka robot.

### 3.4 Lolos dari jalan buntu — Bug2 (wall-following)

**Pemicu** (APF terjebak minimum lokal): jarak ke goal tidak membaik ≥ `stuck_eps` dalam `stuck_window` detik **dan** ada rintangan di depan.
Saat pemicu: simpan titik-hit `H`, `d_hit = ‖H − G‖`; garis-m = garis awal-etape → goal; pilih sisi dinding (sisi rintangan terdekat; bila tepat di depan → sisi berlawanan goal).

**Wall-follow (vector field)**: `n` = arah ke pusat titik terdekat, tangen `t = R(∓90°) n`, tujuan `u = t + clip(k_r (d − d_follow)) n`; `ω = k_a ∠u`.
Sudut cekung dan cembung tertangani tanpa cabang khusus (tangen berputar mengikuti `n`).

**Keluar** (aturan Bug2): `jarak ke garis-m < m_eps` ∧ `‖P−G‖ < d_hit − leave_gain` ∧ arah ke goal bebas ∧ sudah ≥ `min_wall_time` di mode dinding.
Karena `d_hit` hanya turun, setiap keluar membuktikan kemajuan → lengkap untuk rintangan hingga terbatas.

### 3.5 Hasil validasi **offline** (simulator 2D buatan sendiri — BUKAN CoppeliaSim)

`python -m soal2_obstacle.main --offline` — sonar ray-casting ideal, roda lag orde-1, 10 skenario (`scenarios.py`, 4 di antaranya jalan buntu berbentuk U):

| Konfigurasi | Tuntas | Tabrakan | Catatan |
|---|---|---|---|
| `apf` (tanpa Bug2) | 6/10 | 0 | gagal di keempat skenario U (minimum lokal) — ini justru bukti perlunya Bug2 |
| `apf_bug2` | 10/10 | 0 | waktu 9–69 s; skenario U memakai mode dinding |
| `apf_bug2_lebar` (η=0,15; ρ₀=1,0; d_follow=0,55) | 8/10 | 1 | gagal di skenario 5 (tabrakan, dinding pendek) dan skenario 10 (timeout, 1 dari 2 target); koridor lolos tetapi 63 s karena masuk mode dinding tak perlu |

Gunakan hanya sebagai bukti logika algoritma; angka laporan harus dari CoppeliaSim. Perbandingan dua set parameter di atas dapat dijadikan kerangka tabel
laporan (waktu, panjang lintasan, jarak aman minimum sudah ada di log).

### 3.6 Perbandingan Simulink vs CoppeliaSim

`python -m soal2_obstacle.main --run --scen 7 --algo apf_bug2 --trace` menyimpan `(t, x, y, θ, v, ω)` perintah dan pose nyata.
`matlab/soal2_unicycle_model.m` memutar ulang perintah `(v, ω)` melalui model unicycle + lag orde-1 (τ diidentifikasi) di Simulink dan melaporkan
RMS deviasi lintasan. Selisih = galat model (slip roda, dinamika), bukan galat algoritma.

---

## 4. Soal 3 — Sorting Robot

### 4.1 Klasifikasi warna

Citra sensor → piksel "berwarna" (saturasi > 0,35, V > 0,15; sabuk abu-abu terbuang) → rata-rata RGB → HSV.

* **HSVWindow**: jendela hue sirkular (merah 0, hijau 1/3, biru 2/3) dengan lebar dari sampel + syarat saturasi.
* **NearestCentroid**: fitur `(cos 2πh, sin 2πh, s, v)`, jarak ternormalisasi simpangan baku kelas.

`--samples 50` mengambil 50 sampel/kelas dari sensor di scene (`color_samples.csv`) dan memfit centroid; `--eval 50` mengambil sampel **baru**
(bukan data latih) dan mencetak confusion matrix kedua metode. Target ≥ 98 %. (Uji sintetis di `tests/test_soal3.py` hanya memeriksa kode, bukan sensor nyata.)

### 4.2 State machine (`soal3_sorting/controller.py`)

```mermaid
stateDiagram-v2
  [*] --> INIT
  INIT --> HOME
  HOME --> WAIT_BLOCK
  WAIT_BLOCK --> STOP_BELT : mode stop, sensor picu
  WAIT_BLOCK --> READ_COLOR : mode predict, sensor picu
  WAIT_BLOCK --> END : waktu sesi habis
  STOP_BELT --> SETTLE
  SETTLE --> READ_COLOR : balok diam
  READ_COLOR --> APPROACH : mode stop
  READ_COLOR --> INTERCEPT : mode predict
  READ_COLOR --> RESUME : warna tak terbaca/ditolak
  APPROACH --> DESCEND
  DESCEND --> GRASP
  INTERCEPT --> TRACK_DESCEND : tiba di atas titik cegat
  TRACK_DESCEND --> GRASP
  GRASP --> LIFT : mode stop
  GRASP --> TRACK_LIFT : mode predict
  GRASP --> RESUME : gagal
  LIFT --> TRANSIT
  TRACK_LIFT --> TRANSIT
  TRANSIT --> RELEASE : MoveJ + MoveL ke wadah warna
  RELEASE --> RESUME : suction off, cek balok di wadah benar
  RESUME --> WAIT_BLOCK : lengan ke pose tunggu, lalu sabuk jalan lagi
```

### 4.3 Pengambilan tanpa menghentikan sabuk (langkah 5)

Vektor kecepatan sabuk `v_b` diukur dari perpindahan balok uji (`calibrate_belt`), bukan diasumsikan. Pada saat sensor memicu (`t₀`, posisi `p₀`):

```
p̂(t) = p₀ + v_b (t − t₀)                         (prediksi posisi balok)
```

Gerak **cegat**: ujung bergerak ke `p̂(t) + [0,0,h]` dengan durasi `T` yang bergantung pada titik cegat (dihitung iteratif, 4 iterasi). Gerak
**tracking**: `p(t) = p̂(t) + (1−s(τ)) Δ₀ + s(τ) o_akhir`, `Δ₀` = offset awal (ujung − target) sehingga tanpa lompatan; dipakai untuk turun,
dan naik kembali sambil mengikuti sabuk. Galat prediksi tercatat sebagai `grasp_err_mm` (jarak xy ujung–balok saat suction aktif; harus < `ATTACH_DIST`).

### 4.4 Model throughput (langkah 6)

Mode stop (sabuk berhenti selama siklus `T_c`, balok berikutnya berjarak `d` tiba `d/v` setelah sabuk jalan lagi):

```
throughput_stop ≈ 60 / ( T_c + d/v )        [balok/menit]
```

Mode predict: laju kedatangan `λ = v/d`; balok yang tiba saat robot sibuk (`T_c'`) lolos → `missed`.
`matlab/soal3_throughput_model.m` mensimulasikan keduanya per kecepatan dan menumpuknya dengan hasil `--sweep` CoppeliaSim.
Isi `Tc_*` dari rata-rata `cycle_time_s` log.

Kecepatan terbaik (langkah 7): `--sweep` memilih throughput tertinggi dengan syarat akurasi sortir ≥ 95 % dan terlewat ≤ 5 %.

---

## 5. Pemodelan Simulink (ringkas)

| Soal | Model | Skrip | Perbandingan |
|---|---|---|---|
| 1 | servo sendi orde-2 `ωn²/(s²+2ζωn s+ωn²)` per sendi, input = trajektori q_cmd | `matlab/soal1_servo_model.m` | respons sendi vs `qact` CoppeliaSim (RMS, galat maks) |
| 2 | unicycle + lag orde-1, input = (v, ω) terekam | `matlab/soal2_unicycle_model.m` | lintasan x–y |
| 3 | logika sortir + waktu konveyor (model peristiwa diskrit; padanan Stateflow) | `matlab/soal3_throughput_model.m` | throughput vs kecepatan |

> Skrip MATLAB **belum dijalankan** (tidak ada MATLAB di lingkungan pembuatan). Pembangunan model berbasis `add_block/add_line` standar;
> bila nama blok berbeda di versi MATLAB kelas, cukup menyesuaikan path blok. Gambar Stateflow dibuat manual dari diagram 2.1 / 4.2.

---

## 6. Daftar yang masih manual (tidak bisa dikerjakan kode)

- Bila dosen membagikan scene resmi: sesuaikan `config.py` (daftar objek dari `tools/dump_scene.py`) dan kalibrasi ulang.
- Menjalankan skrip MATLAB dan membandingkan Simulink vs CoppeliaSim; analisis kegagalan.
- Logbook (Git, satu repo per kelompok): lihat `docs/logbook_template.md`.
- Video demo ≤ 3 menit, PPT, laporan kelompok, laporan analisis korelasi mata kuliah (individu).
- Persiapan wawancara individu: turunkan ulang 1.2 (IK), 3.1 (kinematika diferensial), 3.3–3.4 (APF/Bug2), 4.3 (prediksi) tanpa melihat catatan.
