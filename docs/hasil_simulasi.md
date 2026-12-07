# Hasil Simulasi CoppeliaSim

Lingkungan: CoppeliaSim EDU 4.9.0 rev6 (headless), ZMQ Remote API, langkah simulasi 50 ms, scene di `scenes/`.
Semua angka waktu adalah **waktu simulasi**. Log mentah ada di `results/`.

**Batasan yang harus disebut di laporan:**
- Scene dibuat sendiri (`tools/build_scenes.py`), bukan scene resmi kelas.
- Suction kinematik (balok di-*parent*-kan ke ujung bila berjarak ≤ 15 mm); gaya isap dan selip tidak dimodelkan.
- Posisi balok dibaca dari simulator (tidak diestimasi dari sensor).
- Konveyor sederhana: kecepatan permukaan pada balok statik.
- Skrip MATLAB/Simulink belum dijalankan.

## Soal 1 — Pick and Place

Parameter dasar: `v_scale=0.6, approach_h=0.08 m, order=listed, profile=trap`. Terbaik: `v_scale=0.8, approach_h=0.04 m, order=farthest, profile=trap`.

| Kriteria | Target | Dasar (n=30) | Setelah optimasi (n=30) |
|---|---|---|---|
| Keberhasilan | ≥ 95 % | 100 % | 100 % |
| Galat letak | ≤ 5 mm | 0,03 mm | 2,19 mm |
| Galat FK maks di titik kerja | ≤ 1 mm | 0,21 mm | 0,56 mm |
| Waktu siklus per balok | turun | 16,7 s | **10,8 s** (−35 %) |

FK vs simulator pada pose acak: maks 0,50 mm, rata-rata 0,10 mm (45 pose).

Seluruh kandidat optimasi (30 siklus per kandidat, `results/soal1_optimasi.csv`):

| v_scale | approach_h | urutan | profil | sukses | galat letak mm | FK maks mm | siklus s |
|---|---|---|---|---|---|---|---|
| 0,4 | 0,08 | listed | trap | 100 % | 0,43 | 0,19 | 22,55 |
| 0,6 | 0,08 | listed | trap | 100 % | 0,04 | 0,24 | 16,72 |
| 0,8 | 0,08 | listed | trap | 100 % | 3,60 | 2,00 | 13,60 |
| 1,0 | 0,08 | listed | trap | **0 %** | – | 2,01 | – |
| 0,8 | 0,06 | listed | trap | 100 % | 1,23 | 0,43 | 12,77 |
| 0,8 | 0,04 | listed | trap | 100 % | 2,17 | 0,52 | 11,64 |
| 0,8 | 0,04 | nearest | trap | 100 % | 2,17 | 0,53 | 11,65 |
| 0,8 | 0,04 | farthest | trap | 100 % | 2,19 | 0,56 | **10,85** |
| 0,8 | 0,04 | farthest | quintic | 100 % | 2,25 | 0,85 | 14,40 |

Temuan:
- Batas sendi di scene (0,38 rad/s untuk sendi 1–3) menentukan waktu siklus. Memerintah lebih cepat dari batas membuat sendi tertinggal;
  pada `v_scale=1.0` semua siklus gagal.
- Galat pelacakan sendi saat bergerak mencapai 0,14 rad. Karena itu tiap gerak diakhiri penahanan target sampai sendi menyusul;
  tanpa itu suction menyenggol balok dan galat letak sekitar 9–11 mm.
- Selama peletakan sabuk dihentikan; bila sabuk tetap jalan, balok bergeser 2,5 mm tiap langkah simulasi.
- Pada `approach_h=0.08` dan `v_scale=0.8`, galat FK 2,0 mm melampaui target; konfigurasi terpilih memenuhi target.

## Soal 2 — Obstacle Avoidance

Dibaca dari scene: jari-jari roda 0,0975 m, jarak antar-roda 0,331 m.

| Konfigurasi | Tuntas (target ≥ 8/10) | Tabrakan | Skenario gagal |
|---|---|---|---|
| `apf` | 7/10 | 0 | 7, 8, 9 (jalan buntu U) — timeout |
| `apf_bug2` | **10/10** | 0 | – |
| `apf_bug2_lebar` (η=0,15; ρ₀=1,0; d_follow=0,55) | 8/10 | 0 | 4 (tiga target), 6 (koridor sempit) — timeout |

Rincian `apf_bug2`:

| Skenario | Waktu s | Lintasan m | Jarak aman min m |
|---|---|---|---|
| 1 bebas | 9,45 | 2,98 | 0,233 |
| 2 dua pot | 12,55 | 3,69 | 0,115 |
| 3 pot di garis | 11,40 | 3,38 | 0,110 |
| 4 tiga target | 22,90 | 6,07 | 0,124 |
| 5 dinding pendek | 13,55 | 4,02 | 0,134 |
| 6 koridor sempit | 9,95 | 3,09 | 0,132 |
| 7 U buntu | 33,35 | 7,53 | 0,078 |
| 8 U dalam | 36,85 | 8,65 | 0,114 |
| 9 U + pot | 42,55 | 9,59 | 0,086 |
| 10 U + dua target | 30,90 | 7,85 | 0,080 |

Rincian dua konfigurasi lain: `python -m analysis.kpi soal2 results/soal2_10_skenario.csv`.

Temuan: APF murni terjebak di minimum lokal pada tiga rintangan U; mode ikuti-dinding (Bug2) meloloskannya. Jangkauan repulsif yang lebih lebar
menambah jarak aman di skenario terbuka, tetapi membuat robot gagal di koridor sempit.

## Soal 3 — Sorting

Klasifikasi warna (50 sampel latih + 50 sampel uji per kelas): nearest-centroid 100 %, jendela HSV 100 % (target ≥ 98 %);
confusion matrix di `results/soal3_klasifikasi_dan_fk.txt`. FK: maks 0,50 mm.
Pembacaan ini ideal (warna murni, tanpa derau atau perubahan cahaya).

Sesi 5 menit tanpa intervensi (jarak umpan 0,25 m):

| Mode | v sabuk m/s | Muncul | Benar | Salah | Terlewat | Akurasi sortir | Terlewat | Balok/menit |
|---|---|---|---|---|---|---|---|---|
| stop, **dasar** (tunggu di HOME) | 0,05 | 12 | 11 | 0 | 0 | 100 % | 0 % | 2,20 |
| stop, optimasi | 0,02 | 11 | 10 | 0 | 0 | 100 % | 0 % | 2,00 |
| stop, optimasi | 0,03 | 12 | 11 | 0 | 0 | 100 % | 0 % | 2,20 |
| stop, optimasi | 0,05 | 13 | 12 | 0 | 0 | 100 % | 0 % | 2,40 |
| stop, optimasi | 0,08 | 13 | 12 | 0 | 0 | 100 % | 0 % | 2,40 |
| stop, optimasi | 0,12 | 14 | 13 | 0 | 0 | 100 % | 0 % | **2,60** |
| predict | 0,02 | 23 | 11 | 0 | 10 | 100 % | 47,6 % | 2,20 |
| predict | 0,03 | 35 | 12 | 0 | 21 | 100 % | 63,6 % | 2,40 |
| predict | 0,05 | 61 | 13 | 0 | 46 | 100 % | 78,0 % | 2,60 |
| predict | 0,08 | 91 | 10 | 0 | 80 | 100 % | 88,9 % | 2,00 |
| predict | 0,12 | 143 | 0 | 0 | 142 | – | 100 % | 0 |

(Sisa selisih terhadap kolom "Muncul" adalah balok yang masih di sabuk saat sesi berakhir.)

Optimasi = menunggu di atas stasiun (`wait=station`) dan `approach_h=0.04`: siklus ambil turun dari 15,3 s ke 13,1 s,
throughput pada 0,05 m/s naik dari 2,2 ke 2,4 balok/menit; pada 0,12 m/s mencapai 2,6.
Konfigurasi terbaik yang memenuhi akurasi ≥ 95 % dan terlewat ≤ 5 %: **mode stop, 0,12 m/s**.

Pengambilan tanpa menghentikan sabuk (langkah 5):

| v m/s | Percobaan ambil | Berhasil | Galat xy saat suction |
|---|---|---|---|
| 0,02 | 11 | 11 | 3,2 mm |
| 0,03 | 12 | 12 | 3,3 mm |
| 0,05 | 13 | 13 | 3,4 mm |
| 0,08 | 20 | 10 | 10,2 mm (yang berhasil) |
| 0,12 | 71 | 0 | – |

Temuan:
- Prediksi posisi bekerja sampai 0,05 m/s (semua percobaan ambil berhasil). Di atas itu lengan tidak cukup cepat.
- Mode `predict` **tidak memenuhi** target terlewat ≤ 5 %: dengan jarak umpan 0,25 m balok datang tiap 2–12 s, sedangkan satu siklus
  sekitar 12,6 s ditambah gerak kembali. Memenuhinya butuh jarak antar-balok yang lebih besar atau lengan yang lebih cepat (belum diuji).
- Pada uji awal dengan wadah sedalam 3 cm, balok ketiga dan seterusnya sering terhitung gagal karena menumpuk; wadah diperdalam menjadi 5,5 cm.
  Kapasitas wadah untuk sesi yang lebih panjang dari 5 menit belum diuji.
