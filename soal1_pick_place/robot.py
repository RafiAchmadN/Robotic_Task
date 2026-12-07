"""Robot Soal 1: Dobot + konveyor + proximity sensor zona letak. Satu-satunya kelas yang memanggil simulator."""
from __future__ import annotations

import numpy as np

from common.dobot_robot import DobotRobot


class PickPlaceRobot(DobotRobot):
    def setup(self):
        super().setup()
        c, s = self.cfg, self.sim
        if c.BLOCKS:
            self.blocks = [self.obj(p) for p in c.BLOCKS]
        else:
            shapes = s.getObjectsInTree(s.handle_scene, s.object_shape_type, 0)
            self.blocks = [h for h in shapes if self.alias(h).lower().startswith("cuboid")]
        if not self.blocks:
            raise RuntimeError("Balok tidak ditemukan; isi config.BLOCKS")
        self.place_sensor = self.obj(c.PLACE_SENSOR)
        self.place_dummy = self.obj(c.PLACE_TARGET) if c.PLACE_TARGET else None
        self.snapshot_blocks()

    # ---- zona letak
    def place_target(self) -> np.ndarray:
        """Titik letak pada frame basis (xy dari dummy / sensor, z = permukaan konveyor)."""
        if self.place_dummy is not None:
            return self.pos(self.place_dummy, self.base)
        p = self.pos(self.place_sensor, self.base)
        return p  # z sensor dipakai sebagai perkiraan; sebaiknya isi PLACE_TARGET

    def zone_clear(self) -> bool:
        return not self.proximity_detect(self.place_sensor)

    def place_error(self, b: int) -> float:
        """Galat posisi xy balok terhadap titik letak [m]."""
        return float(np.linalg.norm(self.block_pos_base(b)[:2] - self.place_target()[:2]))

    def block_settled(self, b: int, z_surface: float) -> bool:
        """Balok masih di permukaan konveyor (tidak jatuh / menggantung)."""
        z = self.block_pos_base(b)[2] - self.block_height(b) / 2
        return abs(z - z_surface) < 0.01
