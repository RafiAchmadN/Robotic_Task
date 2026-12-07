"""Konfigurasi Soal 3 (Sorting). Sesuaikan path dengan hasil tools/dump_scene.py."""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
GEOMETRY_FILE = os.path.join(HERE, "geometry.json")
SAMPLES_FILE = os.path.join(HERE, "color_samples.csv")
CLASSIFIER_FILE = os.path.join(HERE, "classifier.json")
TAUGHT_FILE = os.path.join(HERE, "taught_points.json")

SCENE = os.path.join(os.path.dirname(HERE), "scenes", "soal3_sorting.ttt")   # None = scene yang sedang terbuka
BASE = "/Dobot"
FRAME = "/dobotFrame"             # frame pengukuran (sejajar dunia, di sumbu yaw)
JOINT_PATHS = ["/Dobot/motor1", "/Dobot/motor2", "/Dobot/motor3", "/Dobot/motor4"]
JOINT_INDEX = [0, 1, 2, 3]
TIP = "/Dobot/tip"                # dummy ujung suction
SUCTION_SIGNAL = None
CONVEYOR = "/Conveyor"
CONVEYOR_SIGNAL = "beltVel"
VISION_SENSOR = "/visionSensor"          # sensor warna di stasiun ambil
PICK_SENSOR = "/proximitySensor"         # proximity sensor stasiun ambil
BOWLS = {"red": "/bowl_red", "green": "/bowl_green", "blue": "/bowl_blue"}   # posisi dibaca dari scene
END_MARKER = "/endMarker"                 # balok yang melewatinya dihitung terlewat
BLOCK_TEMPLATE = "/blockTemplate"         # cetakan balok untuk umpan
SPAWN_POINT = "/spawnPoint"               # titik muncul balok di sabuk

KINEMATIC = False
V_MAX, A_MAX = 2.0, 2.0                  # rad/s, rad/s^2; dibatasi lagi oleh batas sendi di scene
CART_V, CART_A = 0.25, 1.0
Q_HOME = None
ATTACH_DIST = 0.015

BELT_SPEED = 0.05                        # m/s (parameter proses; disapu pada langkah 7)
BLOCK_SPACING = 0.25                     # m antar balok pada umpan; interval spawn = spacing / kecepatan sabuk
DROP_CLEARANCE = 0.035                   # m di atas tepi wadah saat suction dilepas
SETTLE_STEPS = 10                        # langkah menunggu balok diam setelah sabuk berhenti
SESSION_SECONDS = 300.0                  # sesi kontinu 5 menit (kriteria soal)

DEFAULT_PARAMS = dict(v_scale=0.8, approach_h=0.06, mode="stop", profile="quintic", classifier="centroid",
                      wait="home")        # wait: "home" (dasar) atau "station" (optimasi: menunggu di atas stasiun)
OPTIMIZED = dict(wait="station", approach_h=0.04)   # hasil optimasi (--optimized, dan dipakai --sweep)
