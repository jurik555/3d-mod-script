"""Параметрическая рама-корпус спасательного дрона, версия 4 (CadQuery).

Запуск:  python drone_frame.py [--check]    (--check: поиск пересечений деталей)
Результат: папка out/ с STEP (для Onshape) и STL (для печати) по каждой детали
и общий STEP сборки с макетами компонентов.

Оси: X вперёд (по стрелке Pixhawk), Y влево, Z вверх. Все размеры в мм.
Z = 0 — нижняя плоскость палубы (верх лучей) и линия разъёма корпуса.
Параметры с пометкой "ИЗМЕРИТЬ" взяты из спецификаций или угаданы.

Форма корпуса — две гладкие поверхности: фюзеляж FUSELAGE и брюхо BELLY.
Каждая задана таблицей сечений, между сечениями плавные сплайны, нос и хвост
скругляются сами. Чтобы изменить форму, правьте цифры в таблицах.

Детали:
  canopy_front, canopy_rear  обтекатель из двух частей, стык на винтах M3 изнутри
  deck          палуба: сверху электроника, снизу крестовина, нижний корпус, гимбал
  hub           крестовина под палубой: делает раму жёсткой, верхняя половина хомутов
  tube_clamp x4 нижняя половина хомута трубки
  lower_shell   нижний корпус: батарея, 4 ESC по бокам от неё, вырез гимбала
  tail_cap      хвостовой люк: батарея вставляется сзади, 2 винта M3 по бокам
  motor_top x4, motor_leg x4   мотогондола из двух половин, зажимает трубку; снизу опора
  flow_bracket  кронштейн MTF-02P, крепится к трубке стяжками
Покупное: карбоновая трубка TUBE_D x TUBE_ID, 4 отрезка длиной TUBE_L.
"""

import math
import sys
from itertools import combinations
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.GeomAPI import GeomAPI_PointsToBSplineSurface
from OCP.TColgp import TColgp_Array2OfPnt
from OCP.gp import gp_Dir, gp_Pln, gp_Pnt
from scipy.interpolate import PchipInterpolator

# ---------------------------------------------------------------------------
# Печать: Elegoo Neptune 4, PETG
# ---------------------------------------------------------------------------
BED_X, BED_Y, BED_Z = 225, 225, 265
PETG_DENSITY = 1.27  # г/см3
FIT = 0.3            # зазор на сторону для посадки
WALL = 2.4           # стенки (6 периметров при сопле 0.4)
SKIN = 1.6           # обшивка корпуса (4 периметра): легче, чем WALL
INSERT_D = 4.2       # отверстие под термовставку M3 (ИЗМЕРИТЬ вставку)
INSERT_H = 5.0       # глубина под термовставку
M3_CLEAR = 3.4       # сквозное отверстие под винт M3
M3_HEAD_D = 6.5      # зенковка под головку M3
BOSS_D = 9.0         # бобышки под термовставки

# ---------------------------------------------------------------------------
# Компоненты (Д x Ш x В)
# ---------------------------------------------------------------------------
PIXHAWK = (81.5, 50.0, 15.5)       # Pixhawk 2.4.8 (ИЗМЕРИТЬ, клоны отличаются)
DAMPER_PLATE = (100.0, 70.0, 1.5)  # нижняя пластина виброразвязки из комплекта (ИЗМЕРИТЬ)
DAMPER_HOLES = (90.0, 60.0)        # шаг отверстий нижней пластины (ИЗМЕРИТЬ)
DAMPER_BALL_H = 12.0               # высота резиновых шаров (ИЗМЕРИТЬ)
DAMPER_TOP_T = 1.5
DAMPER_BOSS_H = 3.0
PIXHAWK_TAPE = 1.0
PIXHAWK_STACK_H = (DAMPER_BOSS_H + DAMPER_PLATE[2] + DAMPER_BALL_H
                   + DAMPER_TOP_T + PIXHAWK_TAPE + PIXHAWK[2])

OPI = (65.0, 32.0, 1.6)            # Orange Pi Zero 3W (ИЗМЕРИТЬ)
OPI_HOLES = (58.0, 25.0)           # шаг отверстий платы (ИЗМЕРИТЬ)
OPI_TOP_H = 14.0                   # высота над платой с радиатором (ИЗМЕРИТЬ)
OPI_STANDOFF_H = 5.0
RX = (47.0, 26.2, 15.0)            # FlySky FS-iA6B, антенны внутри обтекателя
PDB = (36.0, 36.0)                 # плата распределения питания (ИЗМЕРИТЬ свою)
PDB_HOLES = 30.5
PDB_STANDOFF_H = 5.0
PM = (25.0, 21.0, 9.0)             # power module 3DR (ИЗМЕРИТЬ)
ESC = (73.0, 28.0, 12.0)           # Emax BLHeli 40A без проводов (ИЗМЕРИТЬ)
FLOW = (21.6, 16.0, 6.5)           # MicoAir MTF-02P
GIMBAL = (55.0, 55.0, 70.0)        # SIYI A8 Mini
GIMBAL_HOLES = (40.0, 40.0)        # шаг крепёжных отверстий гимбала (ИЗМЕРИТЬ)
GIMBAL_CABLE_D = 14.0
BATTERY = (140.0, 45.0, 40.0)      # Gens Ace 4S (ИЗМЕРИТЬ свою!)
BATT_FOAM = 4.0                    # пена сверху батареи
BATT_SLIDE = 4.0                   # запас по длине

# Моторы 2212 и винты 1045
MOTOR_DIAG = 450.0
MOTOR_HOLES = (16.0, 19.0)         # крестовой шаг отверстий мотора
MOTOR_SHAFT_D = 8.0
MOTOR_D, MOTOR_H = 28.0, 30.0      # для макета и расчёта высоты винтов
PROP_D = 254.0                     # 10 дюймов
PROP_HUB_H = 6.0                   # от верха мотора до плоскости винта
PROP_CLEAR = 6.0                   # минимальный зазор от винта до корпуса

# ---------------------------------------------------------------------------
# Форма корпуса
# ---------------------------------------------------------------------------
# Сечение (x, полуширина, высота вверх, глубина вниз, z самого широкого места).
# end_p: острота концов (нос, хвост): 2 — эллипс, больше — тупее.
# n: форма сечения: 2 — эллипс, больше — ближе к прямоугольнику.
FUSELAGE = dict(front=156.0, rear=-180.0, end_p=(2.3, 1.9), n=2.35, sections=[
    (156, 58, 34, 25, 6),
    (110, 61, 44, 24, 7),
    (60, 68, 53, 26, 8),
    (0, 71, 58, 30, 8),
    (-60, 69, 57, 32, 9),
    (-110, 63, 51, 33, 11),
    (-180, 52, 42, 30, 15),
])
BELLY = dict(front=62.0, rear=-172.0, end_p=(8.0, 2.7), n=2.7, sections=[
    (62, 64, 10, 69, 0),
    (0, 67, 10, 69, 0),
    (-60, 66, 10, 69, 0),
    (-110, 59, 10, 69, 0),
    (-172, 44, 10, 52, 0),
])

DECK_T = 5.0
DECK_X = (-104.0, 118.0)
X_JOINT = 0.0                      # стык передней и задней половины обтекателя
X_NOSE = 125.0                     # дальше вперёд нос целиком в обтекателе
X_TAIL = -92.0                     # стык нижнего корпуса и хвостового люка

# Раскладка на палубе (центры)
PIXHAWK_POS = (0.0, 0.0)
OPI_POS = (-76.0, 0.0)
PDB_POS = (75.0, 0.0)
RX_POS = (0.0, -49.5)
PM_POS = (0.0, 50.0)
CABLE_NOTCH = (8.0, 26.0)          # вырез у хвоста под провод батареи (разъём у люка)
CANOPY_SCREW_X = (98.0, 29.0, -92.0)   # винты обтекателя по бортам
CANOPY_SCREW_Z = 11.0
TAB_T, TAB_L = 7.5, 9.0
LOWER_SCREWS = [(0.0, 57.5), (0.0, -57.5), (-75.5, 41.0), (-75.5, -41.0), (48.5, 0.0),
                (107.0, 37.5), (107.0, -37.5)]
CABLE_SLOTS = [(54.0, 13.5), (54.0, -13.5), (-55.0, 13.5), (-55.0, -13.5)]   # провода вниз к ESC
CABLE_SLOT = (7.0, 15.0)

# Гимбал
GIMBAL_X = 91.0
GIMBAL_SPACER = 5.0
GIMBAL_OPENING = (57.0, 61.0)

# Обтекатель
JOINT_T, JOINT_W, JOINT_Z = 4.0, 8.0, 22.0
JOINT_ANGLES = (22.0, 56.0, 90.0, 124.0, 158.0)
GPS_HOLDER_HOLES = (27.0, 27.0)    # шаг отверстий основания стойки GPS (ИЗМЕРИТЬ)
GPS_HOLDER_POS = (-38.0, 0.0)
GPS_PAD_D = 46.0
GPS_CABLE_D = 8.0
SAFETY_D = 12.0                    # корпус кнопки safety (ИЗМЕРИТЬ)
SAFETY_POS = (-112.0, 0.0)
GILL_X, GILL_L, GILL_W = -58.0, 30.0, 2.6    # жабры: наклонены, вода не затекает
GILL_Z = (22.0, 28.0, 34.0)
INTAKE_X, INTAKE_W, INTAKE_L = 116.0, 36.0, 9.0   # ниша на носу, глухая: дождь не попадает
EYE_X, EYE_Z, EYE_SIZE, EYE_DEPTH = 134.0, 13.0, (26.0, 13.0), 1.0

# Батарея и контейнер
BATT_FRONT = 37.0
BATT_RAISE = 4.2                   # над полом: под батареей вставки контейнера
BELLY_BOTTOM = -69.0
BATT_Z0 = BELLY_BOTTOM + SKIN + FIT + BATT_RAISE
CONTAINER_HOLES = (100.0, 32.0)    # точки крепления будущего контейнера
CONTAINER_X = -28.0
CONTAINER_H = 0.0                  # высота контейнера: прибавится к высоте шасси
TAIL_LUG_Z, TAIL_LUG_H, TAIL_LUG_L, TAIL_LUG_T = -36.0, 14.0, 11.0, 8.0

# ESC стоят на ребре по два с каждой стороны батареи
ESC_X = -18.0
ESC_Y = (32.2, 45.4)               # центры по ширине
ESC_TOP = -23.0
ESC_RIB_X = (-45.0, -18.0, 9.0)
VENT_X, VENT_L, VENT_Z = 34.0, 22.0, (-31.0, -37.0, -43.0)     # забор воздуха в бортах брюха
TAIL_VENT_X, TAIL_VENT_Z = -125.0, (-24.0, -30.0)              # выход воздуха у хвоста

# Лучи: карбоновая трубка. Местные координаты: x — расстояние от центра дрона
ARM_ANGLES = (45.0, 135.0, 225.0, 315.0)
MOTOR_R = MOTOR_DIAG / 2
ARM_ROOT_R = 0.0
TUBE_D, TUBE_ID = 16.0, 14.0       # ИЗМЕРИТЬ свою трубку
TUBE_Z = -10.5                     # ось трубки
TUBE_X = (36.0, MOTOR_R - 14.0)
TUBE_L = TUBE_X[1] - TUBE_X[0]
SPLIT_GAP = 0.2                    # недожим каждой половины хомута

# Крестовина и хомуты
HUB_X, HUB_W, HUB_END_W = 71.0, 31.0, 22.0
HUB_PAD_X = 65.5                   # до сюда полная ширина, дальше уже: мешает борт
CLAMP_X0, CLAMP_H = 38.0, 11.0
CLAMP_BOLTS = [(43.5, -11.6), (43.5, 11.6), (60.5, -11.6), (60.5, 11.6)]
CLAMP_PIN_X = 52.0                 # винт насквозь через трубку: держит от проворота
HEAD_SINK = 1.7                    # утопить головки в палубу (винты с низкой головкой)
COLLAR_R, COLLAR_HW, COLLAR_HH = (62.0, 106.0), 15.5, 14.5   # гнездо луча на корпусе

# Мотогондола
POD_R = 21.0
POD_H = 12.0                       # винты идут рядом с корпусом, а не над ним
POD_TOP_R = 17.5
POD_TOP_T = 4.0
POD_CAVITY_R = 10.8                # полость под провода и винты мотора
POD_SCREW_R = 15.5
SLEEVE_X0, SLEEVE_HW, SLEEVE_HH = 174.0, 17.0, 12.5
SLEEVE_BOLTS = [(181.0, -12.5), (181.0, 12.5)]
SLEEVE_PIN_X = 193.0
LEG_WALL = 2.6
LEG_FLANGE_Z = -23.0               # толщина нижней половины гондолы до полости опоры
LEG_FOOT_R = 9.0

# Кронштейн MTF-02P
FLOW_BRACKET_T = 2.0
FLOW_WINDOW = (14.0, 10.0)   # окно под оптику и лидар (ИЗМЕРИТЬ)

# Высота шасси: гимбал и будущий контейнер на 15 мм выше земли
GROUND_Z = min(-(GIMBAL_SPACER + GIMBAL[2]), BELLY_BOTTOM - CONTAINER_H) - 15.0
FLOW_X = 150.0                     # место датчика потока на трубке

OUT_DIR = Path(__file__).parent / "out"
MOTOR_XY = [(MOTOR_R * math.cos(math.radians(a)), MOTOR_R * math.sin(math.radians(a)))
            for a in ARM_ANGLES]


# ---------------------------------------------------------------------------
# Гладкие поверхности
# ---------------------------------------------------------------------------
def profile(spec):
    """Функция x -> (полуширина, вверх, вниз, z центра) с учётом скругления концов."""
    a = np.array(sorted(spec["sections"]), float)
    curves = [PchipInterpolator(a[:, 0], a[:, k]) for k in range(1, 5)]
    xm = (spec["front"] + spec["rear"]) / 2
    half = (spec["front"] - spec["rear"]) / 2

    def at(x):
        u = (x - xm) / half
        p = spec["end_p"][0] if u > 0 else spec["end_p"][1]
        e = max(0.0, 1 - abs(u) ** p) ** (1 / p)
        hw, up, dn, c = (float(f(x)) for f in curves)
        return hw * e, up * e, dn * e, c
    return at


def ring(hw, up, dn, c, n, count):
    """Точки сечения-суперэллипса, равномерно по длине контура."""
    a = np.linspace(-np.pi / 2, 1.5 * np.pi, 1441)
    k = (np.abs(np.cos(a)) ** n + np.abs(np.sin(a)) ** n) ** (-1 / n)
    y = hw * np.cos(a) * k
    z = np.where(np.sin(a) >= 0, up, dn) * np.sin(a) * k
    d = np.r_[0, np.cumsum(np.hypot(np.diff(y), np.diff(z)))]
    q = np.arange(count) / count * d[-1]
    return np.c_[np.interp(q, d, y), c + np.interp(q, d, z)]


def surface_solid(pts):
    """Тело по сетке точек [вокруг][вдоль][xyz]; торцы — плоскости x = const."""
    nu, nv, _ = pts.shape
    arr = TColgp_Array2OfPnt(1, nu, 1, nv)
    for i in range(nu):
        for j in range(nv):
            arr.SetValue(i + 1, j + 1, gp_Pnt(*map(float, pts[i, j])))
    api = GeomAPI_PointsToBSplineSurface()
    api.Interpolate(arr, True)
    side = cq.Face(BRepBuilderAPI_MakeFace(api.Surface(), 1e-6).Face())
    caps = []
    for e in side.Edges():
        bb = e.BoundingBox()
        if bb.xlen < 0.01:
            pln = gp_Pln(gp_Pnt(bb.center.x, 0, 0), gp_Dir(1, 0, 0))
            wire = cq.Wire.assembleEdges([e])
            caps.append(cq.Face(BRepBuilderAPI_MakeFace(pln, wire.wrapped, True).Face()))
    solid = cq.Solid.makeSolid(cq.Shell.makeShell([side] + caps)).fix()
    return cq.Workplane().add(solid)


def egg(spec, inset=0.0, along=54, around=44):
    """Замкнутое обтекаемое тело, стенка смещена внутрь на inset."""
    if inset > 3:      # большое смещение: уменьшаем сечения, иначе поверхность перекрутится
        spec = dict(spec, front=spec["front"] - inset, rear=spec["rear"] + inset,
                    sections=[(x, hw - inset, up - inset, dn - inset, c)
                              for x, hw, up, dn, c in spec["sections"]])
        inset = 0.0
    at = profile(spec)
    t = np.linspace(0, np.pi, 4001)[1:-1]
    x = (spec["front"] + spec["rear"]) / 2 + (spec["front"] - spec["rear"]) / 2 * np.cos(t)
    prof = np.array([at(v) for v in x])
    r = prof[:, 0] + prof[:, 2]
    d = np.r_[0, np.cumsum(np.hypot(np.diff(x), np.diff(r)))]
    e = 1.2 + 1.5 * inset          # маленькие плоские торцы на носу и хвосте
    s = np.r_[e, e + 2.5, np.linspace(0, d[-1], along + 1)[2:-2], d[-1] - e - 2.5, d[-1] - e]
    xs = np.interp(s, d, x)
    pts = np.zeros((around, len(xs), 3))
    for j, v in enumerate(xs):
        pts[:, j, 0] = v
        pts[:, j, 1:] = ring(*at(v), spec["n"], around)
    if inset:
        nrm = np.cross(np.roll(pts, -1, 0) - np.roll(pts, 1, 0), np.gradient(pts, axis=1))
        nrm /= np.linalg.norm(nrm, axis=2, keepdims=True)
        sign = np.sign((nrm * (pts - pts.mean(0, keepdims=True))).sum())
        pts = pts - sign * nrm * inset
        pts[:, 0, 0] = pts[:, 0, 0].min()
        pts[:, -1, 0] = pts[:, -1, 0].max()
    return surface_solid(pts)


def tube(sections, zc, hh, n, inset=0.0, x0=None, x1=None):
    """Труба переменной ширины вдоль X (луч)."""
    a = np.array(sections, float)
    f = PchipInterpolator(a[:, 0], a[:, 1], extrapolate=True)
    xs = np.linspace(a[0, 0] if x0 is None else x0, a[-1, 0] if x1 is None else x1, 16)
    pts = np.zeros((40, len(xs), 3))
    for j, v in enumerate(xs):
        pts[:, j, 0] = v
        pts[:, j, 1:] = ring(float(f(v)) - inset, hh - inset, hh - inset, zc, n, 40)
    return surface_solid(pts)


_cache = {}


def hull(inset=0.0):
    """Фюзеляж + брюхо, смещённые внутрь на inset."""
    if inset not in _cache:
        _cache[inset] = egg(FUSELAGE, inset).union(egg(BELLY, inset))
    return _cache[inset]


def outer_skin():
    """Внешняя форма корпуса вместе с гнёздами лучей."""
    if "skin" not in _cache:
        r0, r1 = COLLAR_R
        s = hull()
        spec = dict(front=r1, rear=r0 - 40, end_p=(3.2, 3.0), n=2.4,
                    sections=[(r0 - 40, COLLAR_HW, COLLAR_HH, COLLAR_HH, TUBE_Z),
                              (r1, COLLAR_HW, COLLAR_HH, COLLAR_HH, TUBE_Z)])
        collar = egg(spec, along=26, around=32).intersect(zbox(r0, 300, -99, 99, -99, 99))
        for a in ARM_ANGLES:
            s = s.union(collar.rotate((0, 0, 0), (0, 0, 1), a))
        _cache["skin"] = s
    return _cache["skin"]


# ---------------------------------------------------------------------------
# Вспомогательные функции
# ---------------------------------------------------------------------------
def rot(pt, angle):
    a = math.radians(angle)
    x, y = pt
    return (x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a))


def arm_point(angle, x, y=0.0):
    return rot((ARM_ROOT_R + x, y), angle)


def place_on_arm(shape, angle):
    return shape.translate((ARM_ROOT_R, 0, 0)).rotate((0, 0, 0), (0, 0, 1), angle)


def cyls(points, d, z0, h):
    return cq.Workplane("XY").workplane(offset=z0).pushPoints(points).circle(d / 2).extrude(h)


def zbox(x0, x1, y0, y1, z0, z1):
    return (cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False)
            .translate((x0, y0, z0)))


def slab(z0, z1):
    return zbox(-500, 500, -500, 500, z0, z1)


def rect_ring(center, size, wall, z0, h, angle=0.0):
    il, iw = size
    ring = (cq.Workplane("XY").workplane(offset=z0)
            .rect(il + 2 * wall, iw + 2 * wall).rect(il, iw).extrude(h))
    return ring.rotate((0, 0, 0), (0, 0, 1), angle).translate((*center, 0))


def square_pts(center, sx, sy):
    cx, cy = center
    return [(cx + dx, cy + dy) for dx in (-sx / 2, sx / 2) for dy in (-sy / 2, sy / 2)]


def polar_pts(center, r, angles):
    cx, cy = center
    return [(cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a)))
            for a in angles]


def rounded_cut(x0, x1, w, r, z0, z1):
    return zbox(x0, x1, -w / 2, w / 2, z0, z1).edges("|Z").fillet(r)


def ycyl(x, y0, y1, z, d):
    """Цилиндр вдоль Y."""
    return cq.Workplane().add(cq.Solid.makeCylinder(
        d / 2, abs(y1 - y0), cq.Vector(x, y0, z), cq.Vector(0, 1 if y1 > y0 else -1, 0)))


def half_width(shape, x, z):
    line = zbox(x - 0.2, x + 0.2, 0, 300, z - 0.2, z + 0.2)
    return shape.intersect(line).val().BoundingBox().ymax


def z_top(shape, x, y):
    return shape.intersect(cyls([(x, y)], 0.6, 0, 300)).val().BoundingBox().zmax


def arms_clearance(z1=1.0):
    """Паз под трубки: снизу круглый, вверх открыт, чтобы нижний корпус снимался вниз."""
    if z1 not in _cache.setdefault("arms", {}):
        d0 = TUBE_D + 2 * FIT
        one = bar(60, 200, d0).union(zbox(60, 200, -d0 / 2, d0 / 2, TUBE_Z, z1))
        _cache["arms"][z1] = on_arms(one)
    return _cache["arms"][z1]


def bar(x0, x1, d):
    """Цилиндр вдоль луча по оси трубки."""
    return cq.Workplane("YZ").workplane(offset=x0).center(0, TUBE_Z).circle(d / 2).extrude(x1 - x0)


def on_arms(shape):
    out = None
    for a in ARM_ANGLES:
        q = place_on_arm(shape, a)
        out = q if out is None else out.union(q)
    return out


# ---------------------------------------------------------------------------
# Палуба
# ---------------------------------------------------------------------------
def deck_plate():
    """Плита по контуру фюзеляжа с зазором до обтекателя, борта вертикальные."""
    at = profile(FUSELAGE)

    def edge(x):
        ys = []
        for z in (0.0, DECK_T):
            hw, up, dn, c = at(x)
            t = abs(z - c) / (up if z > c else dn)
            ys.append(hw * (1 - t ** FUSELAGE["n"]) ** (1 / FUSELAGE["n"]))
        return min(ys)

    pts = []
    for x in np.linspace(*DECK_X, 15):
        slope = (edge(x + 0.5) - edge(x - 0.5))
        pts.append((float(x), edge(x) - (SKIN + FIT) * math.hypot(1, slope)))
    return (cq.Workplane("XY").moveTo(pts[0][0], 0).lineTo(*pts[0])
            .spline(pts[1:], includeCurrent=True).lineTo(pts[-1][0], 0).close()
            .extrude(DECK_T).union(
                cq.Workplane("XY").moveTo(pts[0][0], 0).lineTo(pts[0][0], -pts[0][1])
                .spline([(x, -y) for x, y in pts[1:]], includeCurrent=True)
                .lineTo(pts[-1][0], 0).close().extrude(DECK_T)).clean())


def make_deck():
    deck = deck_plate()
    top = DECK_T

    # Ушки по бортам: винты обтекателя входят сбоку
    zone = hull(SKIN + FIT)
    for x in CANOPY_SCREW_X:
        for s in (-1, 1):
            # наружная грань плоская и нигде не выходит за внутреннюю стенку обтекателя
            yw = min(half_width(zone, x + dx, z) for dx in (-TAB_L / 2, TAB_L / 2)
                     for z in (DECK_T, CANOPY_SCREW_Z + 4.5))
            y0, y1 = sorted((s * (yw - TAB_T), s * yw))
            deck = deck.union(zbox(x - TAB_L / 2, x + TAB_L / 2, y0, y1, 1.0, CANOPY_SCREW_Z + 4.5))
            deck = deck.cut(ycyl(x, s * (yw + 2), s * (yw - INSERT_H - 1), CANOPY_SCREW_Z, INSERT_D))

    damper = square_pts(PIXHAWK_POS, *DAMPER_HOLES)
    deck = deck.union(cyls(damper, BOSS_D - 2, top, DAMPER_BOSS_H))
    deck = deck.cut(cyls(damper, INSERT_D, top + DAMPER_BOSS_H - INSERT_H, INSERT_H))

    opi = square_pts(OPI_POS, OPI_HOLES[1], OPI_HOLES[0])
    deck = deck.union(cyls(opi, 6.0, top, OPI_STANDOFF_H))
    deck = deck.cut(cyls(opi, 2.2, 0, top + OPI_STANDOFF_H))

    # Крепление гимбала снизу, над ним плата питания
    gimbal = square_pts((GIMBAL_X, 0), *GIMBAL_HOLES)
    deck = deck.union(cyls(gimbal, BOSS_D - 2, top, 2.0))
    deck = deck.cut(cyls(gimbal, INSERT_D, 0, INSERT_H))
    deck = deck.cut(cyls([(GIMBAL_X + 14, 0)], GIMBAL_CABLE_D, 0, top))
    pdb = square_pts(PDB_POS, PDB_HOLES, PDB_HOLES)
    deck = deck.union(cyls(pdb, 7.0, top, PDB_STANDOFF_H))
    deck = deck.cut(cyls(pdb, INSERT_D, top + PDB_STANDOFF_H - INSERT_H, INSERT_H))

    for pos, size in ((RX_POS, RX), (PM_POS, PM)):
        deck = deck.union(rect_ring(pos, (size[0] + 2 * FIT, size[1] + 2 * FIT), 1.6, top, 3.0))

    # Провод батареи: вырез у хвоста, разъём доступен через люк
    deck = deck.cut(zbox(DECK_X[0] - 1, DECK_X[0] + CABLE_NOTCH[0],
                         -CABLE_NOTCH[1] / 2, CABLE_NOTCH[1] / 2, -1, top + 1))
    deck = deck.cut(cyls(LOWER_SCREWS, INSERT_D, 0, top))
    for x, y in CABLE_SLOTS:
        deck = deck.cut(zbox(x - CABLE_SLOT[0] / 2, x + CABLE_SLOT[0] / 2,
                             y - CABLE_SLOT[1] / 2, y + CABLE_SLOT[1] / 2, -1, top + 1))

    # Болты хомутов: головки утоплены
    pts = [arm_point(a, x, y) for a in ARM_ANGLES for x, y in CLAMP_BOLTS + [(CLAMP_PIN_X, 0)]]
    deck = deck.cut(cyls(pts, M3_CLEAR, 0, top))
    return deck.cut(cyls(pts, M3_HEAD_D, top - HEAD_SINK, HEAD_SINK))


# ---------------------------------------------------------------------------
# Крестовина и хомуты
# ---------------------------------------------------------------------------
def clamp_outline(x0, z0, z1):
    return (zbox(x0, HUB_PAD_X, -HUB_W / 2, HUB_W / 2, z0, z1)
            .union(zbox(x0, HUB_X, -HUB_END_W / 2, HUB_END_W / 2, z0, z1)))


def make_hub():
    """Крестовина под палубой: z от TUBE_Z до 0. Печатать верхом (к палубе) на стол."""
    hub = on_arms(clamp_outline(0, TUBE_Z + SPLIT_GAP, 0))
    # Канавка под трубку; ближе к центру она открыта вниз, там выходят провода мотора
    hub = hub.cut(on_arms(bar(24, 200, TUBE_D)))
    hub = hub.cut(cyls([(0, 0)], 20.0, -50, 60))
    hub = hub.cut(cyls(LOWER_SCREWS, 11.0, -50, 60))
    for x, y in CABLE_SLOTS:
        hub = hub.cut(zbox(x - CABLE_SLOT[0] / 2, x + CABLE_SLOT[0] / 2,
                           y - CABLE_SLOT[1] / 2, y + CABLE_SLOT[1] / 2, -50, 1))
    gimbal = square_pts((GIMBAL_X, 0), *GIMBAL_HOLES)
    hub = hub.cut(cyls(gimbal, 8.0, -50, 60))
    pts = [arm_point(a, x, y) for a in ARM_ANGLES for x, y in CLAMP_BOLTS + [(CLAMP_PIN_X, 0)]]
    return hub.cut(cyls(pts, M3_CLEAR, -50, 60))


def make_tube_clamp():
    """Нижняя половина хомута, координаты луча. Вставки M3 запрессовать снизу."""
    z0 = TUBE_Z - CLAMP_H
    c = clamp_outline(CLAMP_X0, z0, TUBE_Z - SPLIT_GAP).edges("|X and <Z").fillet(2.5)
    c = c.cut(bar(0, 200, TUBE_D))
    c = c.cut(cyls(CLAMP_BOLTS, M3_CLEAR, -50, 60)).cut(cyls(CLAMP_BOLTS, INSERT_D, z0, INSERT_H))
    # Сквозной винт: гайка M3 частично утоплена снизу, до ESC остаётся около 0.8 мм
    nut = (cq.Workplane("XY").workplane(offset=z0).center(CLAMP_PIN_X, 0)
           .polygon(6, 6.6).extrude(1.7))
    return c.cut(cyls([(CLAMP_PIN_X, 0)], M3_CLEAR, -50, 60)).cut(nut)


def make_tube():
    """Карбоновая трубка (покупная), сверлить 2 отверстия 3.2 мм насквозь."""
    t = bar(*TUBE_X, TUBE_D).cut(bar(0, 300, TUBE_ID))
    return t.cut(cyls([(CLAMP_PIN_X, 0), (SLEEVE_PIN_X, 0)], 3.2, -50, 60))


# ---------------------------------------------------------------------------
# Обтекатель
# ---------------------------------------------------------------------------
def make_canopy():
    skin, inner = outer_skin(), hull(SKIN)
    zone = slab(0, 300).union(zbox(X_NOSE, 500, -300, 300, -300, 1))
    # Язычки закрывают паз над трубками
    top_z = TUBE_Z + TUBE_D / 2 + FIT
    zone = zone.union(on_arms(zbox(74, 120, -TUBE_D / 2, TUBE_D / 2, top_z, 0.5)))
    canopy = skin.cut(inner)

    # Площадка стойки GPS
    gz = z_top(skin, *GPS_HOLDER_POS)
    pad = (cq.Workplane("XY").workplane(offset=gz - 7).center(*GPS_HOLDER_POS)
           .circle(GPS_PAD_D / 2 + 5).workplane(offset=8.5).circle(GPS_PAD_D / 2).loft())
    canopy = canopy.union(pad)
    canopy = canopy.intersect(zone)

    # Стык половин: внутренний фланец с винтами вдоль X
    band = (inner.cut(hull(SKIN + JOINT_W))
            .intersect(zbox(X_JOINT - JOINT_T, X_JOINT + JOINT_T, -200, 200, JOINT_Z, 200)))
    canopy = canopy.union(band)
    hw, up, _, c = profile(FUSELAGE)(X_JOINT)
    off = SKIN + JOINT_W / 2 + 0.5
    n = FUSELAGE["n"]
    for deg in JOINT_ANGLES:
        ca, sa = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        k = (abs(ca) ** n + sa ** n) ** (-1 / n)
        canopy = canopy.cut(cq.Workplane("YZ").workplane(offset=X_JOINT - 10)
                            .center((hw - off) * ca * k, c + (up - off) * sa * k)
                            .circle(M3_CLEAR / 2).extrude(20))

    canopy = canopy.cut(cyls(square_pts(GPS_HOLDER_POS, *GPS_HOLDER_HOLES), M3_CLEAR, gz - 12, 30))
    gx, gy = GPS_HOLDER_POS
    canopy = canopy.cut(cyls([(gx - 17, gy)], GPS_CABLE_D, gz - 12, 30))
    canopy = canopy.cut(cyls([SAFETY_POS], SAFETY_D, 25, 300))

    # Винты по бортам
    for x in CANOPY_SCREW_X:
        yo = half_width(skin, x, CANOPY_SCREW_Z)
        for s in (-1, 1):
            canopy = canopy.cut(ycyl(x, s * (yo - 8), s * (yo + 5), CANOPY_SCREW_Z, M3_CLEAR))
            canopy = canopy.cut(ycyl(x, s * (yo - 0.8), s * (yo + 5), CANOPY_SCREW_Z, M3_HEAD_D))

    # Жабры: щель поднимается внутрь под 25 градусов, вода стекает наружу
    for z in GILL_Z:
        for s in (-1, 1):
            yo = half_width(skin, GILL_X, z)
            slot = (cq.Workplane("XY").box(GILL_L, 30, GILL_W).edges("|Y").fillet(GILL_W / 2 - 0.05)
                    .rotate((0, 0, 0), (1, 0, 0), -25 * s).translate((GILL_X, s * (yo - 1), z)))
            canopy = canopy.cut(slot)

    # «Глаза»: неглубокие ниши под наклейку или светодиод
    shallow = skin.cut(hull(EYE_DEPTH))
    niche = (cq.Workplane("XY").center(INTAKE_X, 0).slot2D(INTAKE_W, INTAKE_L, angle=90).extrude(200))
    canopy = canopy.cut(niche.intersect(shallow))
    for s in (-1, 1):
        eye = (cq.Workplane("XZ").ellipse(EYE_SIZE[0] / 2, EYE_SIZE[1] / 2).extrude(40, both=True)
               .rotate((0, 0, 0), (0, 0, 1), -s * 48).translate((EYE_X, s * 38, EYE_Z)))
        eye = eye.intersect(zbox(0, 300, 5 if s > 0 else -300, 300 if s > 0 else -5, -99, 99))
        canopy = canopy.cut(eye.intersect(shallow))

    canopy = canopy.cut(on_arms(bar(60, 200, TUBE_D + 2 * FIT)))
    front = canopy.intersect(zbox(X_JOINT, 500, -300, 300, -300, 300))
    rear = canopy.intersect(zbox(-500, X_JOINT, -300, 300, -300, 300))
    return front, rear


# ---------------------------------------------------------------------------
# Нижний корпус и хвостовой люк
# ---------------------------------------------------------------------------
def safe_cut(shape, tool):
    """Вычитание с проверкой: на сплайнах OCC иногда теряет тело, тогда чуть сдвигаем инструмент."""
    volume = shape.val().Volume()
    for dx, dz in ((0, 0), (0.11, 0.07), (-0.13, 0.05), (0.21, -0.09), (-0.27, -0.13)):
        out = shape.cut(tool.translate((dx, 0, dz)))
        solids = out.solids().vals()
        if solids and all(v.isValid() for v in solids):
            if 0.9 * volume < sum(v.Volume() for v in solids) < 1.003 * volume:
                return out
    raise RuntimeError("Вычитание не удалось, измените размеры")


def main_solid(shape):
    """Самое большое тело: отбрасывает крошки после вычитаний."""
    return cq.Workplane().add(max(shape.solids().vals(), key=lambda v: v.Volume()))


def make_lower():
    skin, inner = outer_skin(), hull(SKIN)
    zone = zbox(X_TAIL, X_NOSE, -300, 300, -300, 0)
    shell = skin.cut(inner).intersect(zone)
    body = skin.intersect(zone)

    # Вентиляция брюха: щели поднимаются внутрь, вода стекает
    def vents(target, x, length, zs):
        for z in zs:
            yo = half_width(hull(), x, z)
            for s in (-1, 1):
                slot = (cq.Workplane("XY").box(length, 24, GILL_W).edges("|Y").fillet(GILL_W / 2 - 0.3)
                        .rotate((0, 0, 0), (1, 0, 0), -25 * s).translate((x, s * (yo - 1), z)))
                target = safe_cut(target, slot)
        return target

    shell = vents(shell, VENT_X, VENT_L, VENT_Z)

    # Отверстия под винты хвостового люка (сверлим до сложных ребер, так надёжнее)
    fitz = hull(SKIN + FIT)
    xs = X_TAIL + TAIL_LUG_L / 2
    yw = half_width(fitz, xs, TAIL_LUG_Z)
    for s in (-1, 1):
        shell = safe_cut(shell, ycyl(xs, s * (yw - 1), s * (yw + 20), TAIL_LUG_Z, M3_CLEAR))

    # Колонны под винты в палубу: головка утоплена снизу
    screws = LOWER_SCREWS
    shell = shell.union(cyls(screws, 10.0, -90, 90).intersect(body))
    shell = shell.cut(cyls(screws, M3_CLEAR, -90, 91))
    shell = shell.cut(cyls(screws, M3_HEAD_D, -90, 82))

    # Ложе батареи: две полозья, боковые направляющие, упор спереди
    y_out = BATTERY[1] / 2 + FIT + 0.4
    for s in (-1, 1):
        a, b = sorted((s * 5.0, s * 7.5))
        shell = shell.union(zbox(X_TAIL + 1, BATT_FRONT, a, b, -90, BATT_Z0).intersect(body))
        a, b = sorted((s * y_out, s * (y_out + 2.0)))
        shell = shell.union(zbox(X_TAIL + 1, BATT_FRONT, a, b, -90, BATT_Z0 + 10).intersect(body))
    shell = shell.union(zbox(BATT_FRONT + 0.5, BATT_FRONT + 3, -14, 14, -90, BATT_Z0 + 16)
                        .intersect(body))

    # Вставки под сбрасываемый контейнер
    cont = square_pts((CONTAINER_X, 0), *CONTAINER_HOLES)
    shell = shell.union(cyls(cont, BOSS_D, -90, 90 + BATT_Z0 - 0.4).intersect(body))
    shell = shell.cut(cyls(cont, INSERT_D, -90, 90 + BATT_Z0 - 1.2))

    # Вырез гимбала
    lx, ly = GIMBAL_OPENING
    shell = shell.cut(rounded_cut(GIMBAL_X - lx / 2, GIMBAL_X + lx / 2, ly, 4.0, -90, 1))
    shell = shell.cut(arms_clearance())

    # ESC на ребре: гребёнки, снизу опора, между ESC перегородка. Держать липучкой или стяжкой
    zb = ESC_TOP - ESC[1] - 0.5
    mid = hull(SKIN / 2)            # ребро кончается внутри обшивки: без совпадающих граней
    for s in (-1, 1):
        for x in ESC_RIB_X:
            rib = zbox(x - 1, x + 1, *sorted((s * (y_out + 1), s * 80)), -90, zb + 14)
            for y in ESC_Y:
                rib = rib.cut(ghost_box((9, ESC[2] + 0.8, 60), (x, s * y), zb))
            shell = shell.union(rib.intersect(mid))

    # Хвостовой люк: два выступа входят внутрь, винты M3 с бортов
    cap = skin.cut(inner).intersect(zbox(-500, X_TAIL, -300, 300, -300, 0))
    cap = vents(cap, TAIL_VENT_X, VENT_L, TAIL_VENT_Z)
    lug = fitz.cut(hull(SKIN + FIT + TAIL_LUG_T)).intersect(
        zbox(X_TAIL - 6, X_TAIL + TAIL_LUG_L, -300, 300,
             TAIL_LUG_Z - TAIL_LUG_H / 2, TAIL_LUG_Z + TAIL_LUG_H / 2))
    root = inner.cut(hull(SKIN + FIT + TAIL_LUG_T)).intersect(
        zbox(X_TAIL - 6, X_TAIL, -300, 300,
             TAIL_LUG_Z - TAIL_LUG_H / 2, TAIL_LUG_Z + TAIL_LUG_H / 2))
    cap = cap.union(lug).union(root)
    for s in (-1, 1):
        cap = cap.cut(ycyl(xs, s * (yw + 2), s * (yw - INSERT_H - 1), TAIL_LUG_Z, INSERT_D))
    # Слив воды в нижней точке хвоста
    cap = cap.cut(cyls([(X_TAIL - 8, 0)], 5.0, -90, 60))
    return main_solid(shell), main_solid(cap)


# ---------------------------------------------------------------------------
# Мотогондола
# ---------------------------------------------------------------------------
def nacelle_holes(shape):
    pod = polar_pts((MOTOR_R, 0), POD_SCREW_R, (45, 135, 225, 315))
    return shape.cut(cyls(pod + SLEEVE_BOLTS + [(SLEEVE_PIN_X, 0)], M3_CLEAR, -60, 100)), pod


def sleeve():
    """Рукав вокруг трубки: у края уже, к мотору шире."""
    return tube([(SLEEVE_X0, SLEEVE_HW), (MOTOR_R - 4, SLEEVE_HW)], TUBE_Z, SLEEVE_HH, 3.0)


def make_motor_top():
    """Верх гондолы: мотор, верхняя половина рукава. Печатать разъёмом вниз."""
    h, r, rt = POD_H, POD_R, POD_TOP_R
    z0 = TUBE_Z + SPLIT_GAP
    pod = (cq.Workplane("XZ").moveTo(0, z0).lineTo(r, z0).lineTo(r, 3)
           .spline([(r - 1.0, h * 0.6), (rt, h)], tangents=[(0, 1), (-0.5, 1)], includeCurrent=True)
           .lineTo(0, h).close().revolve(360, (0, 0, 0), (0, 1, 0)).translate((MOTOR_R, 0, 0)))
    pod = pod.union(sleeve().intersect(slab(z0, 50)))
    pod = pod.cut(bar(0, MOTOR_R - 8, TUBE_D))
    pod = pod.cut(cyls([(MOTOR_R, 0)], 2 * POD_CAVITY_R, -50, 50 + h - POD_TOP_T))
    holes = [(MOTOR_R + dx, dy) for dx, dy in
             ((-MOTOR_HOLES[0] / 2, 0), (MOTOR_HOLES[0] / 2, 0),
              (0, -MOTOR_HOLES[1] / 2), (0, MOTOR_HOLES[1] / 2))]
    pod = pod.cut(cyls(holes, M3_CLEAR, 0, 50)).cut(cyls([(MOTOR_R, 0)], MOTOR_SHAFT_D, 0, 50))
    # Прорезь под провода мотора со стороны корпуса
    pod = pod.cut(zbox(MOTOR_R - r - 1, MOTOR_R - 9, -4, 4, h - 6, h + 1))
    pts = polar_pts((MOTOR_R, 0), POD_SCREW_R, (45, 135, 225, 315)) + SLEEVE_BOLTS
    pod = pod.cut(cyls(pts, INSERT_D, z0, INSERT_H + 1)).cut(cyls(pts, M3_CLEAR, z0, 9))
    return pod.cut(cyls([(SLEEVE_PIN_X, 0)], M3_CLEAR, -50, 60))


def make_motor_leg():
    """Низ гондолы: нижняя половина рукава и опора. Печатать разъёмом вниз."""
    z0, zg = TUBE_Z - SPLIT_GAP, GROUND_Z

    def cone(off, za, zb, zflat):
        r0, r1 = POD_R - off, LEG_FOOT_R - off
        return (cq.Workplane("XZ").moveTo(0, za).lineTo(r0, za).lineTo(r0, zflat)
                .spline([(r0 - 2.5, zflat - 8), (r1 + 3.0, (zflat + zg) / 2), (r1, zb)],
                        tangents=[(0, -1), (0, -1)], includeCurrent=True)
                .lineTo(0, zb).close().revolve(360, (0, 0, 0), (0, 1, 0)).translate((MOTOR_R, 0, 0)))

    leg = cone(0, z0, zg, -21.0).faces("<Z").edges().fillet(4.0)
    leg = leg.union(sleeve().intersect(slab(-60, z0)))
    leg = leg.cut(cone(LEG_WALL, LEG_FLANGE_Z, zg + 4, LEG_FLANGE_Z - 1))
    leg = leg.cut(bar(0, MOTOR_R - 8, TUBE_D))
    leg = leg.cut(cyls([(MOTOR_R, 0)], 2 * POD_CAVITY_R, -19.0, 50))
    leg, pod = nacelle_holes(leg)
    # Головки винтов снизу
    leg = leg.cut(cyls(pod, M3_HEAD_D, zg, -zg - 18.0))
    return leg.cut(cyls(SLEEVE_BOLTS, M3_HEAD_D, -60, 60 - 17.0))


def make_flow_bracket():
    """Кронштейн MTF-02P: седло на трубку снизу, держится двумя стяжками."""
    il, iw = FLOW[0] + 2 * FIT, FLOW[1] + 2 * FIT
    zt = TUBE_Z - 3.0
    zb = TUBE_Z - TUBE_D / 2 - 3.0
    b = zbox(-18, 18, -10, 10, zb, zt)
    b = b.union(zbox(-il / 2 - 2, il / 2 + 2, -iw / 2 - 2, iw / 2 + 2, zb - FLOW[2], zb))
    b = b.translate((FLOW_X, 0, 0)).cut(bar(0, 300, TUBE_D + 0.2))
    # Датчик вклеивается снизу в карман, смотрит вниз; провод выходит сбоку
    b = b.cut(zbox(FLOW_X - il / 2, FLOW_X + il / 2, -iw / 2, iw / 2, zb - FLOW[2] - 1, zb))
    b = b.cut(zbox(FLOW_X - il / 2 - 3, FLOW_X, -3, 3, zb - 3, zb))
    for x in (FLOW_X - 15, FLOW_X + 15):          # пазы под стяжки
        b = b.cut(zbox(x - 1.5, x + 1.5, -11, 11, zb, zb + 1.2))
    return b


# ---------------------------------------------------------------------------
# Проверки, экспорт, сборка
# ---------------------------------------------------------------------------
def prop_gap(parts):
    """Наименьшее расстояние от дисков винтов до корпуса."""
    z = POD_H + MOTOR_H + PROP_HUB_H
    disc = cyls([MOTOR_XY[0]], PROP_D, z, 2).val()
    front = parts["canopy_front"].val().distance(disc)
    disc = cyls([MOTOR_XY[1]], PROP_D, z, 2).val()
    return min(front, parts["canopy_rear"].val().distance(disc))


def check_fits_bed(name, shape):
    bb = shape.val().BoundingBox()
    dims = sorted((bb.xlen, bb.ylen, bb.zlen))
    bed = sorted((BED_X, BED_Y, BED_Z))
    ok = all(d <= b for d, b in zip(dims, bed))
    status = "OK" if ok else "НЕ ВЛЕЗАЕТ НА СТОЛ"
    print(f"{name:14s} {bb.xlen:6.1f} x {bb.ylen:6.1f} x {bb.zlen:5.1f} мм  {status}")
    return ok


def export_stl(shape, path):
    """Пишет STL и проверяет: сетка закрыта, объём как у CAD-тела. Иначе — другая точность."""
    volume = shape.val().Volume()
    for tol, ang in ((0.05, 0.15), (0.05, 0.12), (0.04, 0.1), (0.05, 0.2), (0.03, 0.08)):
        shape.val().copy(mesh=False).exportStl(str(path), tolerance=tol, angularTolerance=ang)
        mesh = trimesh.load(str(path))
        if mesh.is_watertight and abs(mesh.volume / volume - 1) < 0.01:
            return True
    return False


def ghost_box(size, center_xy, z0):
    return (cq.Workplane("XY").box(*size, centered=(True, True, False))
            .translate((*center_xy, z0)))


def placed_parts(parts):
    """Все детали на своих местах: [(имя, тело, группа цвета)]."""
    out = [(n, parts[n], g) for n, g in (("deck", "light"), ("canopy_front", "body"),
           ("canopy_rear", "body"), ("lower_shell", "body"), ("tail_cap", "body"),
           ("hub", "light"))]
    tube_part = make_tube()
    for i, a in enumerate(ARM_ANGLES):
        out += [(f"{n}_{i}", place_on_arm(q, a), g) for n, q, g in (
            ("tube", tube_part, "arm"), ("tube_clamp", parts["tube_clamp"], "light"),
            ("motor_top", parts["motor_top"], "light"), ("motor_leg", parts["motor_leg"], "dark"))]
    out.append(("flow_bracket", place_on_arm(parts["flow_bracket"], ARM_ANGLES[2]), "dark"))
    return out


def ghost_parts():
    """Макеты компонентов."""
    top = DECK_T
    stack = top + PIXHAWK_STACK_H - PIXHAWK[2]
    g = {
        "pixhawk": ghost_box(PIXHAWK, PIXHAWK_POS, stack),
        "damper": ghost_box((*DAMPER_PLATE[:2], stack - top - DAMPER_BOSS_H), PIXHAWK_POS,
                            top + DAMPER_BOSS_H),
        "orange_pi": ghost_box((OPI[1], OPI[0], OPI[2] + OPI_TOP_H), OPI_POS, top + OPI_STANDOFF_H),
        "receiver": ghost_box(RX, RX_POS, top),
        "pdb": ghost_box((*PDB, 5.0), PDB_POS, top + PDB_STANDOFF_H),
        "power_module": ghost_box(PM, PM_POS, top),
        "battery": ghost_box(BATTERY, (BATT_FRONT - BATTERY[0] / 2, 0), BATT_Z0),
        "gimbal": ghost_box(GIMBAL, (GIMBAL_X, 0), -GIMBAL_SPACER - GIMBAL[2]),
    }
    for i, a in enumerate(ARM_ANGLES):
        g[f"motor_{i}"] = cyls([MOTOR_XY[i]], MOTOR_D, POD_H, MOTOR_H)
        g[f"prop_{i}"] = cyls([MOTOR_XY[i]], PROP_D, POD_H + MOTOR_H + PROP_HUB_H, 2)
        y = ESC_Y[i % 2] * (1 if i < 2 else -1)
        g[f"esc_{i}"] = ghost_box((ESC[0], ESC[2], ESC[1]), (ESC_X, y), ESC_TOP - ESC[1])
    return g


COLORS = {"body": (0.95, 0.35, 0.05), "arm": (0.12, 0.12, 0.13),
          "light": (0.92, 0.92, 0.92), "dark": (0.08, 0.08, 0.08)}


def build_assembly(parts):
    """Сборка: повторяющиеся детали — ссылки на одно тело, файл меньше."""
    asm = cq.Assembly(name="drone_frame")
    shapes = dict(parts, tube=make_tube())
    for name, shape, group in placed_parts(parts):
        base, _, i = name.rpartition("_")
        loc = cq.Location()
        if i.isdigit():
            shape = shapes[base]
            loc = cq.Location(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), ARM_ANGLES[int(i)])
        asm.add(shape, name=name, loc=loc, color=cq.Color(*COLORS[group]))
    for name, shape in ghost_parts().items():
        asm.add(shape, name=f"ref_{name}", color=cq.Color(0.2, 0.6, 0.9, 0.6))
    return asm


def collisions(parts, limit=5.0):
    """Пересечения деталей и макетов объёмом больше limit мм3."""
    items = [(n, s.val()) for n, s, _ in placed_parts(parts)]
    items += [("ref_" + n, s.val()) for n, s in ghost_parts().items()]
    items = [(n, s, s.BoundingBox()) for n, s in items]
    found = []
    for (n1, s1, a), (n2, s2, b) in combinations(items, 2):
        if (a.xmin < b.xmax and b.xmin < a.xmax and a.ymin < b.ymax and b.ymin < a.ymax
                and a.zmin < b.zmax and b.zmin < a.zmax):
            v = s1.intersect(s2).Volume()
            if v > limit:
                found.append((n1, n2, v))
    return found


def make_parts():
    parts = {"deck": make_deck()}
    parts["canopy_front"], parts["canopy_rear"] = make_canopy()
    parts["lower_shell"], parts["tail_cap"] = make_lower()
    parts["hub"] = make_hub()
    parts["tube_clamp"] = make_tube_clamp()
    parts["motor_top"] = make_motor_top()
    parts["motor_leg"] = make_motor_leg()
    parts["flow_bracket"] = make_flow_bracket()
    return parts


def main():
    OUT_DIR.mkdir(exist_ok=True)
    parts = make_parts()
    ok = True
    for name, shape in parts.items():
        ok &= check_fits_bed(name, shape)
        solids = shape.solids().vals()
        if len(solids) != 1 or not all(s.isValid() for s in solids):
            print(f"  ВНИМАНИЕ: {name}: тел {len(solids)}, корректность {[s.isValid() for s in solids]}")
            ok = False
        cq.exporters.export(shape, str(OUT_DIR / f"{name}.step"),
                            opt={"write_pcurves": False})
        if not export_stl(shape, OUT_DIR / f"{name}.stl"):
            print(f"  ВНИМАНИЕ: {name}: STL не герметичный")
            ok = False
    gap = prop_gap(parts)
    print(f"Зазор винт — корпус: {gap:.1f} мм")
    if gap < PROP_CLEAR:
        ok = False
    grams = sum(s.val().Volume() * (4 if n in ("tube_clamp", "motor_top", "motor_leg") else 1)
                for n, s in parts.items()) / 1000 * PETG_DENSITY
    print(f"Масса печати при 100% заполнении: {grams:.0f} г")
    if "--check" in sys.argv:
        for a, b, v in collisions(parts):
            print(f"ПЕРЕСЕЧЕНИЕ: {a} и {b}, {v:.0f} мм3")
            ok = False
    build_assembly(parts).export(str(OUT_DIR / "assembly.step"), write_pcurves=False)
    if not ok:
        raise SystemExit("Есть ошибки, см. выше")


if __name__ == "__main__":
    main()
