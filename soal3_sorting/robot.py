"""Robot Soal 3: Dobot + konveyor + sensor warna (vision) + proximity + 3 wadah. Satu-satunya kelas yang memanggil simulator.

Tugas tambahan kelas ini dibanding Soal 1: umpan balok berwarna (copy dari cetakan), pencacahan balok terlewat,
estimasi vektor kecepatan sabuk, dan pembacaan warna dari citra sensor.
"""
from __future__ import annotations

import json
import os

import numpy as np

from common.dobot_robot import DobotRobot
from .classifier import CLASSES, block_rgb

RGB = {"red": [1.0, 0.0, 0.0], "green": [0.0, 1.0, 0.0], "blue": [0.0, 0.0, 1.0]}


class SortingRobot(DobotRobot):
    def __init__(self, cfg):
        super().__init__(cfg)
        self.feed, self.blocks, self.status = None, [], {}   # dipakai step() bahkan sebelum setup()

    def setup(self):
        super().setup()
        c, s = self.cfg, self.sim
        self.template = self.obj(c.BLOCK_TEMPLATE)
        self.spawn_pose = s.getObjectPose(self.template, s.handle_world)
        self.spawn_pose[:3] = s.getObjectPosition(self.obj(c.SPAWN_POINT), s.handle_world)
        self.end_marker = self.obj(c.END_MARKER) if c.END_MARKER else None
        self.vision = self.obj(c.VISION_SENSOR)
        self.pick_sensor = self.obj(c.PICK_SENSOR)
        self.bowls = {k: self.obj(p) for k, p in c.BOWLS.items()}
        self.conveyor = self.obj(c.CONVEYOR)
        self.blocks, self.truth, self.t_spawn, self.status = [], {}, {}, {}
        self.belt_v = np.zeros(3)
        self.feed = None
        self.end_along = np.inf
        self.taught = json.load(open(c.TAUGHT_FILE)) if os.path.exists(c.TAUGHT_FILE) else {}

    def _park(self, h):
        s = self.sim
        s.setObjectInt32Param(h, s.shapeintparam_static, 1)
        s.setObjectPosition(h, [0.0, 0.0, -10.0 - 0.1 * (h % 50)], s.handle_world)

    # ------------------------------------------------------------ umpan balok & pencatatan
    def spawn_block(self, color: str) -> int:
        s = self.sim
        h = s.copyPasteObjects([self.template], 0)[0]
        s.setObjectInt32Param(h, s.shapeintparam_static, 0)
        s.setObjectPose(h, self.spawn_pose, s.handle_world)
        s.setShapeColor(h, None, s.colorcomponent_ambient_diffuse, RGB[color])
        s.resetDynamicObject(h)
        self.blocks.append(h)
        self.truth[h], self.t_spawn[h], self.status[h] = color, self.time(), "on_belt"
        return h

    def start_feed(self, speed: float, spacing: float, seed: int = 0):
        rng = np.random.default_rng(seed)
        self.feed = dict(interval=spacing / max(speed, 1e-3), next=self.time(), rng=rng, spacing=spacing)

    def stop_feed(self):
        self.feed = None

    def _spawn_zone_free(self) -> bool:
        sp = np.array(self.spawn_pose[:3])
        return all(np.linalg.norm(self.pos(b)[:2] - sp[:2]) > self.feed["spacing"] * 0.8
                   for b in self.blocks if self.status.get(b) == "on_belt")

    def step(self, n: int = 1):
        for _ in range(n):
            super().step()
            self._housekeeping()

    def _housekeeping(self):
        if self.feed and self.time() >= self.feed["next"] and self._spawn_zone_free():
            self.spawn_block(CLASSES[int(self.feed["rng"].integers(len(CLASSES)))])
            self.feed["next"] = self.time() + self.feed["interval"]
        for b in list(self.blocks):
            if self.status.get(b) == "on_belt" and b != self.held and self._passed_end(b):
                self.status[b] = "missed"
                self.blocks.remove(b)
                self._park(b)

    def _passed_end(self, b: int) -> bool:
        if not np.any(self.belt_v):
            return False
        d = self.belt_v[:2] / np.linalg.norm(self.belt_v[:2])
        return float(self.block_pos_base(b)[:2] @ d) > self.end_along

    # ------------------------------------------------------------ sabuk
    def calibrate_belt(self, speed: float, steps: int = 20):
        """Ukur vektor kecepatan sabuk (frame basis) dari perpindahan balok uji, lalu hitung garis ujung sabuk."""
        self.set_conveyor(speed)
        h = self.spawn_block("red")
        self.step(5)
        p0, t0 = self.block_pos_base(h), self.time()
        self.step(steps)
        self.belt_v = (self.block_pos_base(h) - p0) / (self.time() - t0)
        self.belt_v[2] = 0.0
        self.set_conveyor(0.0)
        self.blocks.remove(h)
        self.sim.removeObjects([h])
        self.truth.pop(h), self.t_spawn.pop(h), self.status.pop(h)
        d = self.belt_v[:2] / np.linalg.norm(self.belt_v[:2])
        if self.end_marker is not None:
            self.end_along = float(self.pos(self.end_marker, self.base)[:2] @ d)
            self.set_conveyor(speed)
            return self.belt_v
        # ujung sabuk = pusat konveyor + setengah panjang sepanjang arah gerak (dari bounding box konveyor)
        M = np.array(self.sim.getObjectMatrix(self.conveyor, self.base)).reshape(3, 4)
        ext = self.bbox(self.conveyor)
        half = max(abs(M[:2, k] @ d) * ext[k] / 2 for k in range(3))
        self.end_along = float(self.pos(self.conveyor, self.base)[:2] @ d + half)
        self.set_conveyor(speed)
        return self.belt_v

    def collect_color_sample(self, color: str, speed: float, timeout: float = 90.0):
        """Muncul-kan balok `color`, tunggu sampai di stasiun, hentikan sabuk, baca warna. Mengembalikan rgb atau None."""
        h = self.spawn_block(color)
        self.set_conveyor(speed)
        t_end, rgb = self.time() + timeout, None
        while self.time() < t_end:
            if self.pick_triggered() == h:
                self.set_conveyor(0.0)
                self.step(self.cfg.SETTLE_STEPS)
                rgb = self.read_color_rgb()
                break
            self.step()
        self._discard(h)
        return rgb

    def _discard(self, h):
        if h in self.blocks:
            self.blocks.remove(h)
        self.sim.removeObjects([h])
        for d in (self.truth, self.t_spawn, self.status):
            d.pop(h, None)

    def clear_session(self):
        """Hapus semua balok hasil spawn (antar-sesi) dan reset pencatatan."""
        self.stop_feed()
        self.set_conveyor(0.0)
        self.suction_off()
        for h in list(self.truth):
            self._discard(h)
        self.blocks = []
        self.step(5)

    def station_point(self) -> np.ndarray:
        """Titik di atas balok pada stasiun ambil (frame basis): x dari konveyor, y dari sensor, z permukaan atas balok."""
        x = self.pos(self.conveyor, self.base)[0]
        y = self.pos(self.pick_sensor, self.base)[1]
        z = self.pos(self.conveyor, self.base)[2] + self.bbox(self.conveyor)[2] / 2 + self.bbox(self.template)[2]
        return np.array([x, y, z])

    # ------------------------------------------------------------ sensor
    def pick_triggered(self):
        """Handle balok yang sedang terdeteksi sensor proximity di stasiun ambil (atau None)."""
        res, dist, pt, handle, _ = self.sim.readProximitySensor(self.pick_sensor)
        return handle if res > 0 and handle in self.blocks and self.status.get(handle) == "on_belt" else None

    def read_color_rgb(self):
        img, (w, hgt) = self.sim.getVisionSensorImg(self.vision)
        arr = np.frombuffer(img, dtype=np.uint8).reshape(hgt, w, 3) / 255.0
        return block_rgb(arr)

    # ------------------------------------------------------------ wadah (posisi ajar, MP3)
    def bowl_drop_point(self, color: str) -> np.ndarray:
        if color in self.taught:
            return np.array(self.taught[color])
        h = self.bowls[color]
        p = self.pos(h, self.base)
        top = p[2] + self.bbox(h)[2] / 2
        return np.array([p[0], p[1], top + self.cfg.DROP_CLEARANCE])

    def teach_here(self, color: str):
        """Simpan posisi ujung saat ini sebagai titik lepas wadah `color` (jog manual lewat GUI lalu panggil ini)."""
        self.taught[color] = self.tip_position().tolist()
        json.dump(self.taught, open(self.cfg.TAUGHT_FILE, "w"), indent=2)

    def in_bowl(self, b: int, color: str) -> bool:
        h = self.bowls[color]
        ext = self.bbox(h)
        rad = float(max(ext[0], ext[1]) / 2)
        d = np.linalg.norm(self.pos(b)[:2] - self.pos(h)[:2])
        dz = self.pos(b)[2] - self.pos(h)[2]
        return bool(d < rad and -ext[2] < dz < ext[2] / 2 + self.block_height(b))   # termasuk tumpukan paling atas

    def block_top_z(self, b: int) -> float:
        return float(self.block_pos_base(b)[2] + self.block_height(b) / 2)
