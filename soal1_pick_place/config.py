"""Konfigurasi Soal 1 (Pick and Place Dobot). Sesuaikan path dengan hasil tools/dump_scene.py.

Yang BOLEH diisi di sini: nama objek, batas kendali (v/a maks), parameter strategi.
Yang TIDAK boleh diketik: panjang link / batas sendi -> dibaca / diidentifikasi dari scene.
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
GEOMETRY_FILE = os.path.join(HERE, "geometry.json")

# ---- nama objek (isi sesuai scene; None = cari otomatis seperlunya)
SCENE = os.path.join(os.path.dirname(HERE), "scenes", "soal1_pick_place.ttt")   # None = scene yang sedang terbuka
BASE = "/Dobot"
FRAME = "/dobotFrame"             # frame pengukuran (sejajar dunia, di sumbu yaw)
JOINT_PATHS = ["/Dobot/motor1", "/Dobot/motor2", "/Dobot/motor3", "/Dobot/motor4"]
JOINT_INDEX = [0, 1, 2, 3]        # indeks sendi (urutan pohon) bila JOINT_PATHS None
TIP = "/Dobot/tip"                # dummy ujung suction
SUCTION_SIGNAL = None             # nama signal suction bila scene memakainya; None = suction kinematik (parent)
BLOCKS = ["/block1", "/block2", "/block3"]
CONVEYOR = "/Conveyor"
CONVEYOR_SIGNAL = "beltVel"
PLACE_SENSOR = "/placeSensor"      # proximity sensor zona letak
PLACE_TARGET = "/placeTarget"      # dummy di permukaan konveyor (titik letak)
BELT_SPEED = 0.05                 # m/s, kecepatan sabuk saat siklus (parameter proses, bukan dimensi)

# ---- batas kendali (pilihan perancang, bukan dimensi robot)
KINEMATIC = False                 # False = sendi dinamis dengan PID di scene (agar bisa dibandingkan dengan Simulink)
V_MAX = 2.0                       # rad/s; dibatasi lagi oleh batas sendi di scene
A_MAX = 2.0                       # rad/s^2; idem
CART_V = 0.25                     # m/s untuk MoveL
CART_A = 1.0                      # m/s^2
Q_HOME = None                     # None = pose awal scene dipakai sebagai HOME

# ---- suction dan toleransi
ATTACH_DIST = 0.015               # m: jarak maks ujung-balok agar suction menempel
PLACE_TOL = 0.005                 # m (kriteria soal: galat letak <= 5 mm)
RELEASE_GAP = 0.002               # m di atas permukaan saat suction dilepas
ZONE_TIMEOUT = 20.0               # s menunggu zona letak kosong

# ---- parameter yang dioptimasi (langkah 7)
DEFAULT_PARAMS = dict(v_scale=0.6, approach_h=0.08, order="listed", profile="trap")
