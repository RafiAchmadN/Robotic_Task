"""Robot palsu (tanpa CoppeliaSim) yang meniru antarmuka PickPlaceRobot, untuk menguji logika controller/state machine.

BUKAN pengganti simulator: dinamika sendi dianggap ideal (dengan lag orde-1 kecil), balok titik, konveyor sederhana.
"""
import numpy as np

from common import dobot_kin as K


class FakeDobot:
    G = K.Geometry(0.135, 0.147, 0.0597, 0.0525)
    dt = 0.05

    def __init__(self, n_blocks=3, lag=0.2, belt=0.05):
        A = np.diag([1.0, -1.0, 1.0, 1.0]); A[2, 1] = 1.0
        self.jmap = K.JointMap(A, np.array([0.1, np.pi / 2, -0.3, 0.0]))
        self.geom = self.G
        self.lo = np.array([-2.0, -2.5, -2.5, -3.0]); self.hi = np.array([2.0, 2.5, 2.5, 3.0])
        self.q_home = self.jmap.to_sim(np.array([0.0, 0.5, 0.2, 0.0]))
        self.q = self.q_home.copy()
        self.vmax = np.full(4, 2.0); self.amax = np.full(4, 8.0)
        self.t = 0.0
        self.trace = []
        self.min_tip_z = np.inf
        self.lag, self.belt = lag, belt
        self.blocks = list(range(n_blocks))
        self.h = 0.02
        self._init = {b: np.array([0.18 + 0.03 * b, -0.12 + 0.05 * b, self.h / 2 + 0.0]) for b in self.blocks}
        self.pos_b = {b: p.copy() for b, p in self._init.items()}
        self.held = None
        self.target = np.array([0.0, 0.25, 0.0])
        self.placed = {}

    # --- antarmuka Robot
    def alias(self, b): return f"Cuboid[{b}]"
    def get_q(self): return self.q.copy()
    def time(self): return self.t
    def set_conveyor(self, v): self.belt = v
    def fk(self, q=None): return K.fk(self.jmap.to_model(self.q if q is None else q), self.geom)
    def ik(self, p, q_ref): return K.ik_select(np.asarray(p, float), self.geom, self.jmap, self.lo, self.hi, q_ref)
    def fk_error(self): return float(np.linalg.norm(self.fk() - self.tip_position()))
    def tip_position(self): return self.fk() + np.array([0.0, 0.0, 0.0])
    def block_height(self, b): return self.h
    def block_pos_base(self, b): return self.pos_b[b].copy()
    def place_target(self): return self.target.copy()
    def place_error(self, b): return float(np.linalg.norm(self.pos_b[b][:2] - self.target[:2]))

    def zone_clear(self):
        return all(np.linalg.norm(self.pos_b[b][:2] - self.target[:2]) > 0.04 for b in self.placed)

    def reset_blocks(self):
        self.pos_b = {b: p.copy() for b, p in self._init.items()}
        self.held, self.placed = None, {}

    def step(self, n=1):
        for _ in range(n):
            self.t += self.dt
            for b in list(self.placed):                       # konveyor menggeser balok yang sudah diletakkan
                self.pos_b[b][1] += self.belt * self.dt
            if self.held is not None:
                self.pos_b[self.held] = self.tip_position() - np.array([0, 0, self.h])

    def execute(self, t, Q, record=True):
        err = 0.0
        for qc in Q:
            self.q = self.q + (qc - self.q) * (1 - self.lag) if self.lag else qc
            err = max(err, float(np.max(np.abs(qc - self.q))))
            self.step()
            if record:
                self.trace.append((self.t, *qc, *self.q))
            self.min_tip_z = min(self.min_tip_z, self.tip_position()[2])
        self.q = qc.copy()
        return err

    def hold(self, q_target, tol=1e-3, max_s=0.6):
        self.q = np.array(q_target, float)

    def suction_on(self, max_dist=0.015):
        tp = self.tip_position()
        d, b = min((np.linalg.norm(self.pos_b[b] + [0, 0, self.h / 2] - tp), b) for b in self.blocks if b not in self.placed or True)
        if d > max_dist:
            return None
        self.held = b
        return b

    def suction_off(self):
        b, self.held = self.held, None
        if b is not None:
            self.pos_b[b] = np.array([self.tip_position()[0], self.tip_position()[1], self.h / 2])
            self.placed[b] = True
        return b


class FakeSorter(FakeDobot):
    """Tambahan FakeDobot untuk Soal 3: sabuk sepanjang +y di x=0.22, sensor stasiun, 3 wadah, umpan balok."""
    X_BELT, Y_ST, Y_SPAWN, Y_END = 0.22, -0.05, -0.30, 0.20

    def __init__(self, seed=0):
        super().__init__(n_blocks=0, lag=0.2, belt=0.0)
        self.status, self.truth, self.t_spawn = {}, {}, {}
        self.belt_v = np.array([0.0, 0.05, 0.0]); self.end_along = self.Y_END
        self.bowls = {"red": np.array([0.05, 0.22]), "green": np.array([-0.05, 0.22]), "blue": np.array([-0.05, -0.22])}
        self.feed, self.rng, self._n, self.seen_noise = None, np.random.default_rng(seed), 0, 0.01

    def start_feed(self, speed, spacing, seed=0):
        self.belt_v = np.array([0.0, speed, 0.0]); self.belt = speed
        self.feed = dict(interval=spacing / speed, next=self.t, spacing=spacing)

    def set_conveyor(self, v): self.belt = v

    def step(self, n=1):
        for _ in range(n):
            self.t += self.dt
            if self.feed and self.t >= self.feed["next"] and all(
                    abs(self.pos_b[b][1] - self.Y_SPAWN) > self.feed["spacing"] * 0.8
                    for b in self.blocks if self.status[b] == "on_belt"):
                b = self._n; self._n += 1
                self.pos_b[b] = np.array([self.X_BELT, self.Y_SPAWN, self.h / 2])
                self.truth[b] = ["red", "green", "blue"][int(self.rng.integers(3))]
                self.status[b], self.t_spawn[b] = "on_belt", self.t
                self.blocks.append(b)
                self.feed["next"] = self.t + self.feed["interval"]
            for b in list(self.blocks):
                if self.status[b] == "on_belt" and self.held != b:
                    self.pos_b[b][1] += self.belt * self.dt
                    if self.pos_b[b][1] > self.Y_END:
                        self.status[b] = "missed"; self.blocks.remove(b)
            if self.held is not None:
                self.pos_b[self.held] = self.tip_position() - np.array([0, 0, self.h])

    def suction_off(self):
        b, self.held = self.held, None
        if b is not None:
            self.pos_b[b] = np.array([self.tip_position()[0], self.tip_position()[1], self.h / 2])
            if abs(self.pos_b[b][0] - self.X_BELT) > 0.05:      # dilepas di luar sabuk -> tidak ikut bergerak
                self.status[b] = "free"
        return b

    def suction_on(self, max_dist=0.015):
        tp = self.tip_position()
        cand = [(np.linalg.norm(self.pos_b[b] + [0, 0, self.h / 2] - tp), b) for b in self.blocks]
        if not cand: return None
        d, b = min(cand)
        if d > max_dist: return None
        self.held = b
        return b

    def pick_triggered(self):
        for b in self.blocks:
            if self.status[b] == "on_belt" and abs(self.pos_b[b][1] - self.Y_ST) < 0.012 and self.held != b:
                return b
        return None

    def read_color_rgb(self):
        for b in self.blocks:
            if abs(self.pos_b[b][1] - self.Y_ST) < 0.06 and self.status[b] == "on_belt":
                base = {"red": [0.9, 0.05, 0.05], "green": [0.05, 0.85, 0.1], "blue": [0.05, 0.1, 0.9]}[self.truth[b]]
                return np.clip(np.array(base) + self.rng.normal(0, self.seen_noise, 3), 0, 1)
        return None

    def block_top_z(self, b): return float(self.pos_b[b][2] + self.h / 2)

    def bowl_drop_point(self, color):
        return np.array([*self.bowls[color], 0.06])

    def in_bowl(self, b, color):
        return bool(np.linalg.norm(self.pos_b[b][:2] - self.bowls[color]) < 0.05)
