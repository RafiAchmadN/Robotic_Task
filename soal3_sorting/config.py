"""Konfigurasi Soal 3 (Sorting). Sesuaikan path dengan hasil tools/dump_scene.py."""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
GEOMETRY_FILE = os.path.join(HERE, "geometry.json")
SAMPLES_FILE = os.path.join(HERE, "color_samples.csv")
CLASSIFIER_FILE = os.path.join(HERE, "classifier.json")
TAUGHT_FILE = os.path.join(HERE, "taught_points.json")

BASE = "/Dobot"
JOINT_PATHS = None
JOINT_INDEX = [0, 1, 2, 3]
TIP = None
SUCTION_SIGNAL = None
CONVEYOR = "/Conveyor"
CONVEYOR_SIGNAL = None
VISION_SENSOR = "/visionSensor"          # sensor warna di stasiun ambil
PICK_SENSOR = "/proximitySensor"         # proximity sensor stasiun ambil
BOWLS = {"red": "/Bowl[0]", "green": "/Bowl[1]", "blue": "/Bowl[2]"}   # wadah per warna (posisi dibaca dari scene)
END_MARKER = None                        # dummy garis ujung konveyor; None = dihitung dari bounding box konveyor
BLOCK_TEMPLATE = None                    # None = balok pertama bernama 'Cuboid*' dipakai sebagai cetakan
SPAWN_POS = None                         # posisi dunia titik muncul balok; None = dari posisi balok cetakan awal

KINEMATIC = False
V_MAX, A_MAX = 2.0, 8.0                  # rad/s, rad/s^2 (batas kendali)
CART_V, CART_A = 0.25, 1.0
Q_HOME = None
ATTACH_DIST = 0.015

BELT_SPEED = 0.05                        # m/s (parameter proses; disapu pada langkah 7)
BLOCK_SPACING = 0.25                     # m antar balok pada umpan; interval spawn = spacing / kecepatan sabuk
DROP_CLEARANCE = 0.05                    # m di atas tepi wadah saat suction dilepas
SETTLE_STEPS = 10                        # langkah menunggu balok diam setelah sabuk berhenti
SESSION_SECONDS = 300.0                  # sesi kontinu 5 menit (kriteria soal)

DEFAULT_PARAMS = dict(v_scale=0.8, approach_h=0.06, mode="stop", profile="quintic", classifier="centroid")
