"""Bangun ulang scene CoppeliaSim untuk Soal 1-3 (hasilnya sudah disertakan di folder scenes/).

    python tools/build_scenes.py                 # CoppeliaSim 4.9 harus sedang berjalan

Hanya alat pembuat scene; program kendali tetap hanya mengakses simulator lewat kelas Robot.
Model robot diambil dari pustaka bawaan CoppeliaSim; skrip demo bawaan dibuang.
"""
from __future__ import annotations

import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
from coppeliasim_zmqremoteapi_client import RemoteAPIClient  # noqa: E402

SCENES = os.path.join(HERE, "scenes")
BLOCK_SIZE = [0.025, 0.04, 0.025]          # x, y (searah sabuk), z
COLORS = {"red": [1, 0, 0], "green": [0, 1, 0], "blue": [0, 0, 1]}
BELT_TOP = 0.05

client = RemoteAPIClient()
sim = client.require("sim")
MODELS = os.path.join(sim.getStringParam(sim.stringparam_application_path), "models")

BELT_SCRIPT = """sim=require'sim'
-- konveyor sederhana: kecepatan permukaan sabuk (+y dunia) diatur lewat signal 'beltVel'
function sysCall_init() belt=sim.getObject('..') end
function sysCall_actuation()
    local v=sim.getFloatSignal('beltVel') or 0
    sim.resetDynamicObject(belt)
    sim.setObjectFloatParam(belt,sim.shapefloatparam_init_velocity_y,v)
end
function sysCall_cleanup() sim.clearFloatSignal('beltVel') end
"""

DOBOT_INIT = """function sysCall_init()
    motorHandles={}
    for i=1,4,1 do motorHandles[i]=sim.getObject('../motor'..i) end
    auxMotor1=sim.getObject('../auxMotor1')
    auxMotor2=sim.getObject('../auxMotor2')
end

"""


# ------------------------------------------------------------------ util
def new_scene():
    if sim.getSimulationState() != sim.simulation_stopped:
        sim.stopSimulation()
        while sim.getSimulationState() != sim.simulation_stopped:
            time.sleep(0.05)
    sim.closeScene()


def alias(h, name):
    sim.setObjectAlias(h, name)
    return h


def shape(kind, size, pos, name, color=None, static=True, respondable=True, detectable=True, mass=None):
    h = sim.createPrimitiveShape(kind, size, 0)
    sim.setObjectPosition(h, pos, sim.handle_world)
    sim.setObjectInt32Param(h, sim.shapeintparam_static, int(static))
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, int(respondable))
    props = sim.objectspecialproperty_renderable
    if detectable:
        props |= (sim.objectspecialproperty_detectable | sim.objectspecialproperty_collidable
                  | sim.objectspecialproperty_measurable)
    sim.setObjectSpecialProperty(h, props)
    if color:
        sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, color)
    if mass:
        sim.setShapeMass(h, mass)
    return alias(h, name)


def box(size, pos, name, **kw):
    return shape(sim.primitiveshape_cuboid, size, pos, name, **kw)


def dummy(pos, name, parent=None, size=0.01):
    h = sim.createDummy(size)
    sim.setObjectPosition(h, pos, sim.handle_world)
    if parent is not None:
        sim.setObjectParent(h, parent, True)
    return alias(h, name)


def camera(eye, target):
    cam = sim.getObject("/DefaultCamera")
    z = np.array(target, float) - eye
    z /= np.linalg.norm(z)
    x = np.cross([0, 0, 1], z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    m = [x[0], y[0], z[0], eye[0], x[1], y[1], z[1], eye[1], x[2], y[2], z[2], eye[2]]
    sim.setObjectMatrix(cam, [float(v) for v in m], sim.handle_world)


def belt(y0, y1, x=0.23, width=0.08):
    h = box([width, y1 - y0, 0.02], [x, (y0 + y1) / 2, BELT_TOP - 0.01], "Conveyor", color=[0.2, 0.2, 0.2])
    sc = sim.createScript(sim.scripttype_simulation, BELT_SCRIPT, 0, "lua")
    sim.setObjectParent(sc, h, False)
    return h


def beam_sensor(y, name):
    """Proximity sensor sinar mendatar di tepi jauh sabuk, mengarah ke robot (-x)."""
    h = sim.createProximitySensor(sim.proximitysensor_ray_subtype, sim.objectspecialproperty_detectable, 0,
                                  [8, 8, 4, 8, 1, 4, 0, 0],
                                  [0.0, 0.11, 0.01, 0.01, 0.01, 0.01, 0.0, 0.002, 0.0, 0.0, 0.0, 0.0, 0.002, 0.0, 0.0])
    sim.setObjectPosition(h, [0.31, y, BELT_TOP + 0.012], sim.handle_world)
    sim.setObjectOrientation(h, [0, -np.pi / 2, 0], sim.handle_world)
    return alias(h, name)


def color_sensor(y):
    h = sim.createVisionSensor(2, [32, 32, 0, 0], [0.01, 0.3, np.deg2rad(20), 0.01, 0, 0, 0.5, 0.5, 0.5, 0, 0])
    sim.setObjectPosition(h, [0.33, y, BELT_TOP + 0.012], sim.handle_world)
    sim.setObjectOrientation(h, [0, -np.pi / 2, 0], sim.handle_world)
    return alias(h, "visionSensor")


def dobot():
    """Dobot menghadap +x, sumbu yaw di origin dunia; tambah dummy 'tip' (ujung suction) dan 'dobotFrame'."""
    h = sim.loadModel(os.path.join(MODELS, "robots", "non-mobile", "Dobot Magician.ttm"))
    m = np.array(sim.getObjectMatrix(h, sim.handle_world)).reshape(3, 4)
    rz = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    sim.setObjectMatrix(h, [float(v) for v in (rz @ m).ravel()], sim.handle_world)
    sc = sim.getObject("/Dobot/Script")
    code = sim.getObjectStringParam(sc, sim.scriptstringparam_text)
    code = code.decode() if isinstance(code, bytes) else code
    a, b = code.index("function sysCall_thread()"), code.index("function sysCall_joint")
    sim.setObjectStringParam(sc, sim.scriptstringparam_text, code[:a] + DOBOT_INIT + code[b:])
    conn = sim.getObject("/Dobot/connection")
    dummy(sim.getObjectPosition(conn, sim.handle_world), "tip", sim.getObject("/Dobot/suctionCup_link2"))
    dummy([0.0, 0.0, 0.0], "dobotFrame", size=0.02)
    return h


def save(name):
    os.makedirs(SCENES, exist_ok=True)
    path = os.path.join(SCENES, name)
    sim.saveScene(path)
    print("scene disimpan:", path)


# ------------------------------------------------------------------ Soal 1
def build_soal1():
    new_scene()
    dobot()
    belt(0.0, 0.6)
    for i, (x, y) in enumerate([(0.23, -0.05), (0.21, -0.11), (0.17, -0.17)]):   # balok di "meja" (lantai)
        box(BLOCK_SIZE, [x, y, BLOCK_SIZE[2] / 2], f"block{i + 1}", color=[0.7, 0.7, 0.95], static=False, mass=0.02)
    beam_sensor(0.10, "placeSensor")
    dummy([0.23, 0.10, BELT_TOP], "placeTarget")
    camera([0.75, -0.55, 0.6], [0.12, 0.02, 0.05])
    save("soal1_pick_place.ttt")


# ------------------------------------------------------------------ Soal 3
def bowl(color, x, y, radius=0.048, height=0.055):
    parts = [shape(sim.primitiveshape_cylinder, [2 * radius, 2 * radius, 0.004], [x, y, 0.002], "part",
                   detectable=False)]
    for k in range(10):
        a = 2 * np.pi * k / 10
        w = box([0.004, 2 * radius * np.tan(np.pi / 10) + 0.003, height],
                [x + radius * np.cos(a), y + radius * np.sin(a), height / 2], "part", detectable=False)
        sim.setObjectOrientation(w, [0, 0, float(a)], sim.handle_world)
        parts.append(w)
    h = sim.groupShapes(parts)
    sim.relocateShapeFrame(h, [0, 0, 0, 0, 0, 0, 0])             # frame sejajar dunia, di pusat bounding box
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 1)
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, [0.35 * c + 0.15 for c in COLORS[color]])
    return alias(h, f"bowl_{color}")


def build_soal3():
    new_scene()
    dobot()
    belt(-0.45, 0.30)
    beam_sensor(-0.05, "proximitySensor")          # stasiun ambil agak ke hulu: jendela cegat mode prediksi lebih panjang
    color_sensor(-0.062)
    bowl("red", 0.03, -0.23)
    bowl("green", 0.115, 0.185)
    bowl("blue", 0.01, 0.235)
    box(BLOCK_SIZE, [-0.4, 0.0, BLOCK_SIZE[2] / 2], "blockTemplate", color=[0.7, 0.7, 0.7], mass=0.02)
    dummy([0.23, -0.20, BELT_TOP + BLOCK_SIZE[2] / 2 + 0.0005], "spawnPoint")
    dummy([0.23, 0.17, BELT_TOP], "endMarker")
    camera([0.75, -0.5, 0.65], [0.12, 0.0, 0.05])
    save("soal3_sorting.ttt")


# ------------------------------------------------------------------ Soal 2
def build_soal2():
    new_scene()
    h = sim.loadModel(os.path.join(MODELS, "robots", "mobile", "pioneer p3dx.ttm"))
    sim.removeObjects([sim.getObject("/PioneerP3DX/Script")])     # buang demo Braitenberg
    z = sim.getObjectPosition(h, sim.handle_world)[2]
    sim.setObjectPosition(h, [-1.5, -1.0, z], sim.handle_world)
    for cx, cy, sx, sy in [(0, 2.025, 4.1, 0.05), (0, -2.025, 4.1, 0.05), (2.025, 0, 0.05, 4.0), (-2.025, 0, 0.05, 4.0)]:
        box([sx, sy, 0.4], [cx, cy, 0.2], "wall", color=[0.8, 0.8, 0.8])
    for x, y in [(-0.3, -0.2), (0.4, 0.4), (1.2, -0.8)]:
        shape(sim.primitiveshape_cylinder, [0.3, 0.3, 0.35], [x, y, 0.175], "plant", color=[0.2, 0.35, 0.8])
    camera([0.0, -4.2, 3.8], [0.0, 0.0, 0.0])
    save("soal2_obstacle.ttt")


# ------------------------------------------------------------------ kalibrasi geometri (disertakan di repo)
def calibrate():
    from soal1_pick_place import config as c1
    from soal1_pick_place.robot import PickPlaceRobot
    from soal3_sorting import config as c3

    new_scene()
    dobot()
    save("_kalibrasi.ttt")
    tmp = os.path.join(SCENES, "_kalibrasi.ttt")

    class Cal(PickPlaceRobot):
        def setup(self):                       # hanya lengan, tanpa balok/sensor
            super(PickPlaceRobot, self).setup()

    old = c1.SCENE
    c1.SCENE = tmp
    try:
        r = Cal(c1)
        r.start()
        r.setup()
        r.geom = None
        rms = r.calibrate(80)
        print(f"RMS identifikasi geometri: {1000 * rms:.3f} mm -> {c1.GEOMETRY_FILE}")
        with open(c1.GEOMETRY_FILE) as f, open(c3.GEOMETRY_FILE, "w") as g:
            g.write(f.read())
        r.stop()
    finally:
        c1.SCENE = old
        new_scene()
        os.remove(tmp)


if __name__ == "__main__":
    build_soal1()
    build_soal2()
    build_soal3()
    calibrate()
