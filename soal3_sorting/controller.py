"""State machine sorting (Soal 3). Dua mode:

  stop    : sabuk berhenti saat balok tiba di stasiun -> ambil -> letakkan ke wadah warna -> sabuk jalan lagi
  predict : sabuk TIDAK berhenti; posisi balok diprediksi p(t) = p0 + v_sabuk (t - t_trigger); ujung suction
            mencegat, turun sambil mengikuti sabuk, menghisap, naik sambil mengikuti, lalu ke wadah.

Diagram:
 INIT -> HOME -> WAIT_BLOCK -> [STOP_BELT -> SETTLE] -> READ_COLOR -> (APPROACH -> DESCEND | INTERCEPT -> TRACK_DESCEND)
      -> GRASP -> (LIFT | TRACK_LIFT) -> TRANSIT -> RELEASE -> [RESUME] -> WAIT_BLOCK ... -> END
 Kegagalan baca warna / grasp / IK: dicatat, sabuk dilanjutkan, kembali ke WAIT_BLOCK (balok yang lolos dihitung 'missed').
"""
from __future__ import annotations

from enum import Enum, auto

import numpy as np

from common import trajectory as T
from common.motion import ArmMotion, MotionError


class S(Enum):
    INIT = auto(); HOME = auto(); WAIT_BLOCK = auto(); STOP_BELT = auto(); SETTLE = auto(); READ_COLOR = auto()
    APPROACH = auto(); DESCEND = auto(); INTERCEPT = auto(); TRACK_DESCEND = auto(); GRASP = auto(); LIFT = auto()
    TRACK_LIFT = auto(); TRANSIT = auto(); RELEASE = auto(); RESUME = auto(); END = auto()


class SortController(ArmMotion):
    def __init__(self, robot, cfg, params, logger, classifier):
        self.r, self.cfg, self.p, self.log, self.clf = robot, cfg, dict(params), logger, classifier
        self.transitions: list[tuple[str, str]] = []
        self.handled: set[int] = set()
        self.n_logged = 0

    # ------------------------------------------------------------------ sesi
    def run_session(self, duration: float, speed: float):
        r = self.r
        self.speed, self.t_end = speed, r.time() + duration
        ctx = dict(b=None)
        handlers = {
            S.INIT: self._init, S.HOME: self._home, S.WAIT_BLOCK: self._wait, S.STOP_BELT: self._stop_belt,
            S.SETTLE: self._settle, S.READ_COLOR: self._read_color, S.APPROACH: self._approach,
            S.DESCEND: self._descend, S.INTERCEPT: self._intercept, S.TRACK_DESCEND: self._track_descend,
            S.GRASP: self._grasp, S.LIFT: self._lift, S.TRACK_LIFT: self._track_lift, S.TRANSIT: self._transit,
            S.RELEASE: self._release, S.RESUME: self._resume,
        }
        state = S.INIT
        while state is not S.END:
            try:
                nxt = handlers[state](ctx)
            except MotionError as e:
                self._fail(ctx, f"motion:{e}")
                nxt = S.RESUME
            self.transitions.append((state.name, nxt.name))
            state = nxt
        r.suction_off()
        return self._summary(duration)

    def _init(self, c):
        self.r.suction_off()
        return S.HOME

    def _goto_wait(self):
        """Pose menunggu balok: HOME, atau tepat di atas stasiun (parameter 'wait'; memperpendek gerak ambil)."""
        if self.p.get("wait", "home") == "station":
            p = self.r.station_point() + [0, 0, self.p["approach_h"]]
            if self.p["mode"] == "predict":                       # sedikit ke hilir: perkiraan titik cegat
                p = p + self.r.belt_v * 1.5
            self.move_above(p, 0.0)
        else:
            self.movej(self.r.q_home)

    def _home(self, c):
        self._goto_wait()                  # sabuk dan umpan baru dijalankan setelah lengan siap
        self.r.set_conveyor(self.speed)
        self.r.start_feed(self.speed, self.cfg.BLOCK_SPACING)
        return S.WAIT_BLOCK

    def _wait(self, c):
        r = self.r
        while r.time() < self.t_end:
            b = r.pick_triggered()
            if b is not None and b not in self.handled:
                self.handled.add(b)
                c.clear()
                c.update(b=b, t_trig=r.time(), p0=r.block_pos_base(b), grasp_err=float("nan"))
                return S.STOP_BELT if self.p["mode"] == "stop" else S.READ_COLOR
            r.step()
        return S.END

    def _stop_belt(self, c):
        self.r.set_conveyor(0.0)
        return S.SETTLE

    def _settle(self, c):
        self.r.step(self.cfg.SETTLE_STEPS)
        c["p0"], c["t_trig"] = self.r.block_pos_base(c["b"]), self.r.time()
        return S.READ_COLOR

    def _read_color(self, c):
        rgb = self.r.read_color_rgb()
        if rgb is None:
            self._fail(c, "tidak_ada_pembacaan_warna")
            return S.RESUME
        c["pred"] = self.clf.predict(rgb)
        if c["pred"] is None:
            self._fail(c, "warna_ditolak")
            return S.RESUME
        c["rgb"] = np.round(rgb, 3).tolist()
        return S.APPROACH if self.p["mode"] == "stop" else S.INTERCEPT

    # ---- mode stop
    def _pick_point(self, c):
        return np.array([c["p0"][0], c["p0"][1], self.r.block_top_z(c["b"])])

    def _approach(self, c):
        c["pick"] = self._pick_point(c)
        self.move_above(c["pick"], self.p["approach_h"])
        return S.DESCEND

    def _descend(self, c):
        self.movel(c["pick"])
        return S.GRASP

    # ---- mode predict
    def _predict_fn(self, c):
        v, p0, t0 = self.r.belt_v, c["p0"], c["t_trig"]
        z = p0[2] + self.r.block_height(c["b"]) / 2
        return lambda t: np.array([p0[0] + v[0] * (t - t0), p0[1] + v[1] * (t - t0), z])

    def _intercept(self, c):
        r, h = self.r, self.p["approach_h"]
        c["pred_fn"] = fn = self._predict_fn(c)
        Tm = 0.5
        for _ in range(4):                                         # durasi gerak bergantung pada titik cegat -> iterasi
            tgt = fn(r.time() + Tm) + [0, 0, h]
            Tm = self.cart_time(float(np.linalg.norm(tgt - r.fk())), 0.15)
            q = r.ik(tgt, r.get_q())
            if q is not None:                                      # patuhi juga batas kecepatan sendi dari scene
                v = self.p["v_scale"]
                Tm = max(Tm, T.duration(q - r.get_q(), r.vmax * v, r.amax * v * v, self.p["profile"]) + 0.15)
        self.track(fn, [0, 0, h], Tm)
        return S.TRACK_DESCEND

    def _track_descend(self, c):
        self.track(c["pred_fn"], [0, 0, 0], self.cart_time(self.p["approach_h"], 0.2))
        return S.GRASP

    # ---- ambil / angkat / letakkan
    def _grasp(self, c):
        r = self.r
        c["grasp_err"] = float(np.linalg.norm(r.block_pos_base(c["b"])[:2] - r.tip_position()[:2]))
        got = r.suction_on()
        if got != c["b"]:
            r.suction_off()
            self._fail(c, "grasp_gagal")
            return S.RESUME
        c["t_grasp"] = r.time()
        return S.LIFT if self.p["mode"] == "stop" else S.TRACK_LIFT

    def _lift(self, c):
        self.movel(self.r.fk() + [0, 0, self.p["approach_h"]])
        return S.TRANSIT

    def _track_lift(self, c):
        self.track(c["pred_fn"], [0, 0, self.p["approach_h"]], self.cart_time(self.p["approach_h"], 0.2))
        return S.TRANSIT

    def _transit(self, c):
        c["drop"] = self.r.bowl_drop_point(c["pred"])
        self.move_above(c["drop"], self.p["approach_h"])
        self.movel(c["drop"])
        return S.RELEASE

    def _release(self, c):
        r = self.r
        r.status[c["b"]] = "released"                             # sudah bukan balok di sabuk (jangan dihitung lolos)
        r.suction_off()
        r.step(int(1.0 / r.dt))                                   # beri waktu balok jatuh dan diam di wadah
        truth = r.truth[c["b"]]
        in_bowl = r.in_bowl(c["b"], truth)
        c["sorted_ok"] = int(in_bowl and c["pred"] == truth)
        r.status[c["b"]] = "sorted_ok" if c["sorted_ok"] else "sorted_wrong"
        if c["b"] in r.blocks:
            r.blocks.remove(c["b"])
        self._record(c, reason="")
        self.move_above(c["drop"], self.p["approach_h"])
        return S.RESUME

    def _resume(self, c):
        if self.p["mode"] == "predict":
            self.r.set_conveyor(self.speed)
        try:
            self._goto_wait()
        except MotionError:
            pass
        self.r.set_conveyor(self.speed)     # mode stop: sabuk baru jalan setelah lengan siap
        return S.WAIT_BLOCK

    # ------------------------------------------------------------------ pencatatan
    def _record(self, c, reason):
        r = self.r
        self.n_logged += 1
        truth = r.truth.get(c["b"], "?")
        self.log.log(
            kind="block", block=r.alias(c["b"]), true=truth, pred=c.get("pred", ""),
            class_ok=int(c.get("pred") == truth), sorted_ok=int(c.get("sorted_ok", 0)), reason=reason,
            cycle_time_s=round(r.time() - c["t_trig"], 3), grasp_err_mm=round(1000 * c.get("grasp_err", float("nan")), 2),
            belt_speed=self.speed, **{f"p_{k}": v for k, v in self.p.items()},
        )

    def _fail(self, c, reason):
        if c.get("b") is not None:
            self.r.suction_off()
            self._record(c, reason)

    def _summary(self, duration):
        r = self.r
        st = list(r.status.values())
        n = {k: st.count(k) for k in ("sorted_ok", "sorted_wrong", "missed", "on_belt")}
        spawned = len(st)
        done = n["sorted_ok"] + n["sorted_wrong"]
        s = dict(
            kind="session", belt_speed=self.speed, duration_s=duration, spawned=spawned, **n,
            sorted_accuracy=n["sorted_ok"] / max(done, 1), missed_rate=n["missed"] / max(spawned - n["on_belt"], 1),
            throughput_per_min=n["sorted_ok"] / (duration / 60.0), **{f"p_{k}": v for k, v in self.p.items()},
        )
        self.log.log(**s)
        return s
