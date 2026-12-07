"""Cetak seluruh objek scene (alias, tipe, posisi) + batas sendi.
Dipakai pada langkah 1 tiap soal ("pelajari scene") untuk mengisi config.py dengan path objek yang benar.

    python tools/dump_scene.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from common.robot_base import SimRobotBase  # noqa: E402

TYPES = {0: "shape", 1: "joint", 2: "graph", 3: "camera", 4: "light", 5: "dummy", 6: "proximity", 7: "octree",
         8: "pointcloud", 9: "force", 10: "mill", 11: "path", 12: "vision", 13: "fsensor", 14: "script"}

if __name__ == "__main__":
    r = SimRobotBase(sys.argv[1] if len(sys.argv) > 1 else None)
    r.start()
    s = r.sim
    for alias, t, p in r.describe_scene():
        print(f"{TYPES.get(t, t):10s} {alias:40s} " + " ".join(f"{v:8.4f}" for v in p))
    print("\nSendi dan batasnya:")
    for h in s.getObjectsInTree(s.handle_scene, s.object_joint_type, 0):
        lo, hi = r.joint_interval(h)
        print(f"  {r.alias(h):40s} [{lo:+.3f}, {hi:+.3f}] rad  pos={s.getJointPosition(h):+.3f}")
    r.stop()
