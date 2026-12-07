"""State machine pick-and-place (Soal 1). Hanya memakai metode kelas Robot, tidak menyentuh simulator.

Diagram (juga ada di docs/derivasi_dan_desain.md):
 INIT -> HOME -> SELECT -> APPROACH -> DESCEND -> GRASP -> LIFT -> TRANSIT -> WAIT_ZONE
      -> PLACE_DESCEND -> RELEASE -> RETRACT -> CHECK -> (SELECT | RETURN_HOME) -> DONE
 GRASP gagal -> LIFT (coba ulang sekali) -> SELECT ; kegagalan fatal -> FAULT
"""
from __future__ import annotations

from enum import Enum, auto

import numpy as np

from common import trajectory as T
from common.motion import ArmMotion, MotionError


class S(Enum):
    INIT = auto(); HOME = auto(); SELECT = auto(); APPROACH = auto(); DESCEND = auto(); GRASP = auto()
    LIFT = auto(); TRANSIT = auto(); WAIT_ZONE = auto(); PLACE_DESCEND = auto(); RELEASE = auto()
    RETRACT = auto(); CHECK = auto(); RETURN_HOME = auto(); DONE = auto(); FAULT = auto()


class PickPlaceController(ArmMotion):
    def __init__(self, robot, cfg, params, logger):
        self.r, self.cfg, self.p, self.log = robot, cfg, dict(params), logger
        self.trial = 0
        self.transitions: list[tuple[str, str]] = []

    # ------------------------------------------------------------------ pemilihan balok
    def _order(self, blocks):
        mode, pt = self.p["order"], self.r.place_target()
        key = lambda b: np.linalg.norm(self.r.block_pos_base(b)[:2] - pt[:2])
        if mode == "nearest":
            return sorted(blocks, key=key)
        if mode == "farthest":
            return sorted(blocks, key=key, reverse=True)
        return list(blocks)

    # ------------------------------------------------------------------ satu ronde (semua balok)
    def run_round(self, round_id: int = 0):
        r, cfg = self.r, self.cfg
        ctx = dict(queue=self._order(r.blocks), block=None, retries=0, cyc=None, rec=None)
        handlers = {
            S.INIT: self._init, S.HOME: self._home, S.SELECT: self._select, S.APPROACH: self._approach,
            S.DESCEND: self._descend, S.GRASP: self._grasp, S.LIFT: self._lift, S.TRANSIT: self._transit,
            S.WAIT_ZONE: self._wait_zone, S.PLACE_DESCEND: self._place_descend, S.RELEASE: self._release,
            S.RETRACT: self._retract, S.CHECK: self._check, S.RETURN_HOME: self._return_home,
        }
        state, ctx["round"] = S.INIT, round_id
        while state not in (S.DONE, S.FAULT):
            try:
                nxt = handlers[state](ctx)
            except MotionError as e:
                self._finish_cycle(ctx, ok=False, reason=str(e))
                nxt = S.FAULT
            self.transitions.append((state.name, nxt.name))
            state = nxt
        if state is S.FAULT:
            r.suction_off()
            r.set_conveyor(self.cfg.BELT_SPEED)
            try:
                self.movej(r.q_home)
            except MotionError:
                pass
        return state

    # ------------------------------------------------------------------ handler tiap state
    def _init(self, c):
        self.r.suction_off()
        self.r.set_conveyor(self.cfg.BELT_SPEED)
        return S.HOME

    def _home(self, c):
        self.movej(self.r.q_home)
        return S.SELECT

    def _select(self, c):
        if not c["queue"]:
            return S.RETURN_HOME
        c["block"] = c["queue"][0]
        c["t0"], c["trace0"], c["retries"] = self.r.time(), len(self.r.trace), 0
        c["fk_err"] = []
        c["tip_z_min0"] = self.r.min_tip_z
        return S.APPROACH

    def _approach(self, c):
        pk = self.r.block_pos_base(c["block"])
        c["pick"] = np.array([pk[0], pk[1], pk[2] + self.r.block_height(c["block"]) / 2])  # sisi atas balok
        self.move_above(c["pick"], self.p["approach_h"])
        return S.DESCEND

    def _descend(self, c):
        self.movel(c["pick"])
        c["fk_err"].append(self.r.fk_error())
        return S.GRASP

    def _grasp(self, c):
        b = self.r.suction_on()
        if b == c["block"]:
            c["first_try"] = c["retries"] == 0
            return S.LIFT
        self.r.suction_off()
        c["retries"] += 1
        c["grasp_fail"] = c.get("grasp_fail", 0) + 1
        if c["retries"] > 1:
            self._finish_cycle(c, ok=False, reason="grasp_gagal")
            c["queue"].pop(0)
            return S.CHECK
        return S.LIFT

    def _lift(self, c):
        self.movel(c["pick"] + [0, 0, self.p["approach_h"]])
        return S.TRANSIT if self.r.held is not None else S.APPROACH  # coba ulang bila belum terhisap

    def _transit(self, c):
        tgt = self.r.place_target()
        c["place"] = np.array([tgt[0], tgt[1], tgt[2] + self.r.block_height(c["block"]) + self.cfg.RELEASE_GAP])
        self.move_above(c["place"], self.p["approach_h"])
        return S.WAIT_ZONE

    def _wait_zone(self, c):
        t_end = self.r.time() + self.cfg.ZONE_TIMEOUT
        while not self.r.zone_clear():
            self.r.step()
            if self.r.time() > t_end:
                self._finish_cycle(c, ok=False, reason="zona_tidak_kosong")
                return S.FAULT
        return S.PLACE_DESCEND

    def _place_descend(self, c):
        self.r.set_conveyor(0.0)          # sabuk berhenti selama peletakan agar posisi letak presisi
        self.movel(c["place"])
        c["fk_err"].append(self.r.fk_error())
        return S.RELEASE

    def _release(self, c):
        self.r.suction_off()
        for _ in range(4):                # tunggu balok diam di sabuk
            self.r.step()
        c["place_err"] = self.r.place_error(c["block"])
        return S.RETRACT

    def _retract(self, c):
        self.movel(c["place"] + [0, 0, self.p["approach_h"]])
        self.r.set_conveyor(self.cfg.BELT_SPEED)
        ok = c["place_err"] <= self.cfg.PLACE_TOL
        self._finish_cycle(c, ok=ok, reason="" if ok else "galat_letak_>5mm")
        c["queue"].pop(0)
        return S.CHECK

    def _check(self, c):
        return S.SELECT if c["queue"] else S.RETURN_HOME

    def _return_home(self, c):
        self.movej(self.r.q_home)
        return S.DONE

    # ------------------------------------------------------------------ pencatatan
    def _finish_cycle(self, c, ok, reason):
        if c.get("block") is None or "t0" not in c:
            return
        self.trial += 1
        tr = np.array(self.r.trace[c["trace0"]:]) if len(self.r.trace) > c["trace0"] else np.zeros((0, 9))
        vmax = amax = jrms = trk = 0.0
        if len(tr) > 5:
            t, qc, qa = tr[:, 0], tr[:, 1:5], tr[:, 5:9]
            V, A = T.derivatives(t, qa)
            J = np.gradient(A, t, axis=0)
            vmax, amax = float(np.abs(V).max()), float(np.abs(A).max())
            jrms, trk = float(np.sqrt((J**2).mean())), float(np.abs(qc - qa).max())
        self.log.log(
            trial=self.trial, round=c["round"], block=self.r.alias(c["block"]), success=int(ok), reason=reason,
            first_try=int(c.get("first_try", False)), grasp_fail=c.get("grasp_fail", 0),
            place_err_mm=round(1000 * c.get("place_err", float("nan")), 3),
            fk_err_mm=round(1000 * max(c["fk_err"]), 3) if c["fk_err"] else float("nan"),
            cycle_time_s=round(self.r.time() - c["t0"], 3),
            max_joint_vel=round(vmax, 3), max_joint_acc=round(amax, 3), rms_jerk=round(jrms, 2),
            track_err_rad=round(trk, 5), min_tip_z=round(float(self.r.min_tip_z), 4),
            **{f"p_{k}": v for k, v in self.p.items()},
        )
        c.pop("grasp_fail", None)
        c.pop("place_err", None)
        c.pop("first_try", None)
