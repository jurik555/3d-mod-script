"""Параметрическая рама-корпус спасательного дрона, версия 3 (CadQuery).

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
  deck          палуба: сверху электроника, снизу лучи, нижний корпус, гимбал
  lower_shell   нижний корпус: батарея, точки крепления контейнера
  chin          подбородок: обводка вокруг гимбала под носом
  tail_cap      хвостовой люк: батарея вставляется сзади, 2 винта M3 по бокам
  arm x4, arm_cover x4, motor_pod x4, leg x4, flow_bracket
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
BELLY = dict(front=57.0, rear=-172.0, end_p=(6.0, 2.2), n=2.7, sections=[
    (57, 62, 10, 55, 0),
    (0, 66, 10, 55, 0),
    (-60, 65, 10, 55, 0),
    (-110, 58, 10, 55, 0),
    (-172, 44, 10, 44, 0),
])

DECK_T = 5.0
DECK_X = (-104.0, 118.0)
X_JOINT = 0.0                      # стык передней и задней половины обтекателя
X_CHIN = 57.5                      # стык нижнего корпуса и подбородка
X_NOSE = 122.0                     # дальше вперёд нос целиком в обтекателе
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
LOWER_SCREWS = [(0.0, 48.0), (0.0, -48.0), (-75.5, 41.0), (-75.5, -41.0), (48.5, 0.0)]
CHIN_SCREWS = [(107.0, 37.5), (107.0, -37.5)]

# Гимбал
GIMBAL_X = 86.0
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
BELLY_BOTTOM = -55.0
BATT_Z0 = BELLY_BOTTOM + SKIN + FIT + BATT_RAISE
CONTAINER_HOLES = (100.0, 32.0)    # точки крепления будущего контейнера
CONTAINER_X = -28.0
CONTAINER_H = 0.0                  # высота контейнера: прибавится к высоте шасси
TAIL_LUG_Z, TAIL_LUG_H, TAIL_LUG_L, TAIL_LUG_T = -33.0, 14.0, 11.0, 8.0

# Лучи: гладкое сечение, снизу съёмная крышка
ARM_ANGLES = (45.0, 135.0, 225.0, 315.0)
MOTOR_R = MOTOR_DIAG / 2
ARM_ROOT_R = 56.0
ARM_H = 20.0
ARM_SPLIT_Z = -14.0                # плоскость разъёма луча и крышки
ARM_WALL = 2.2
ARM_N = 3.5
MOTOR_X = MOTOR_R - ARM_ROOT_R
ARM_SECTIONS = [(0, 20.5), (60, 20.5), (118, 20.5), (MOTOR_X, 16.5)]
ARM_ROOT_L, ARM_ROOT_W = 34.0, 31.0   # плоская площадка под палубу
ARM_TIP_R = 22.0
CHANNEL_TIP_R = 19.0
PILLAR_D = 8.0
DECK_BOLTS = [(8.0, -11.0), (8.0, 11.0), (20.0, 0.0)]   # дальше нельзя: край палубы
COVER_TIP_X = MOTOR_X - 36.0
PILLAR_Y = 10.0
COVER_PTS = [(8.0, -11.0), (8.0, 11.0), (COVER_TIP_X, -PILLAR_Y), (COVER_TIP_X, PILLAR_Y)]
ARM_WIRE_X, ARM_WIRE_HOLE = 8.5, (9.0, 12.0)
COLLAR_R, COLLAR_HW, COLLAR_HH = (62.0, 118.0), 26.0, 16.0   # гнездо луча на корпусе

# Стойка мотора и опора
POD_H = 12.0                       # винты идут рядом с корпусом, а не над ним
POD_WALL = 3.0
POD_TOP_R = 18.0
POD_TOP_T = 4.0
POD_RING_IN_R = 11.0
POD_RING_T = 5.0
POD_SCREW_R = 14.5                 # 4 вставки: 2 крепят стойку, 2 — опору (длинные винты)
ARM_TOP_HOLE_R = 10.5              # доступ к винтам мотора снизу
LEG_WALL = 2.6
LEG_FLANGE_T = 4.0
LEG_FOOT_R = 9.0

# Кронштейн MTF-02P
FLOW_BRACKET_T = 2.0
FLOW_WINDOW = (14.0, 10.0)   # окно под оптику и лидар (ИЗМЕРИТЬ)

# Высота шасси: гимбал и будущий контейнер на 15 мм выше земли
GROUND_Z = min(-(GIMBAL_SPACER + GIMBAL[2]), BELLY_BOTTOM - CONTAINER_H) - 15.0
LEG_H = -GROUND_Z - ARM_H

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
        spec = dict(front=r1, rear=r0 - 40, end_p=(3.2, 3.0), n=3.0,
                    sections=[(r0 - 40, COLLAR_HW, COLLAR_HH, COLLAR_HH, -ARM_H / 2),
                              (r1, COLLAR_HW, COLLAR_HH, COLLAR_HH, -ARM_H / 2)])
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


def arms_clearance():
    """Место под лучи с зазором."""
    if "arms" not in _cache:
        one = tube(ARM_SECTIONS, -ARM_H / 2, ARM_H / 2, ARM_N, -FIT, x0=-1.0)
        one = one.union(zbox(-1, ARM_ROOT_L + 0.5, -ARM_ROOT_W / 2 - FIT, ARM_ROOT_W / 2 + FIT,
                             -ARM_H / 2, 0.0))
        s = None
        for a in ARM_ANGLES:
            p = place_on_arm(one, a)
            s = p if s is None else s.union(p)
        _cache["arms"] = s
    return _cache["arms"]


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
    deck = deck.cut(cyls(LOWER_SCREWS + CHIN_SCREWS, INSERT_D, 0, top))

    for a in ARM_ANGLES:
        deck = deck.cut(cyls([arm_point(a, x, y) for x, y in DECK_BOLTS], M3_CLEAR, 0, top))
        wx, wy = arm_point(a, ARM_WIRE_X)
        deck = deck.cut(cq.Workplane("XY").rect(*ARM_WIRE_HOLE).extrude(top + 5)
                        .rotate((0, 0, 0), (0, 0, 1), a).translate((wx, wy, 0)))
    return deck


# ---------------------------------------------------------------------------
# Обтекатель
# ---------------------------------------------------------------------------
def make_canopy():
    skin, inner = outer_skin(), hull(SKIN)
    zone = slab(0, 300).union(zbox(X_NOSE, 500, -300, 300, -300, 1))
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

    canopy = canopy.cut(arms_clearance())
    front = canopy.intersect(zbox(X_JOINT, 500, -300, 300, -300, 300))
    rear = canopy.intersect(zbox(-500, X_JOINT, -300, 300, -300, 300))
    return front, rear


# ---------------------------------------------------------------------------
# Нижний корпус и хвостовой люк
# ---------------------------------------------------------------------------
def main_solid(shape):
    """Самое большое тело: отбрасывает крошки после вычитаний."""
    return cq.Workplane().add(max(shape.solids().vals(), key=lambda v: v.Volume()))


def wedge(x0):
    """Клин впереди передних лучей: x > x0 и x - |y| > 25."""
    pts = [(x0, 0), (x0, x0 - 25), (300, 275), (300, -275), (x0, 25 - x0)]
    return cq.Workplane("XY").workplane(offset=-100).polyline(pts).close().extrude(200)


def make_lower():
    skin, inner = outer_skin(), hull(SKIN)
    zone = zbox(X_TAIL, X_NOSE, -300, 300, -300, 0)
    shell = skin.cut(inner).intersect(zone)
    body = skin.intersect(zone)

    # Колонны под винты в палубу: головка утоплена снизу
    screws = LOWER_SCREWS + CHIN_SCREWS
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

    # Подбородок вокруг гимбала — отдельная деталь, стык проходит под передними лучами
    front = wedge(X_CHIN)
    chin = shell.intersect(front)
    shell = shell.cut(front)

    # Хвостовой люк: два выступа входят внутрь, винты M3 с бортов.
    # Борта позади задних лучей отданы люку, чтобы у корпуса не было тонких зубцов.
    ears = (wedge(X_CHIN).rotate((0, 0, 0), (0, 0, 1), 180)
            .intersect(slab(-ARM_H - 1, 1)).cut(zbox(-300, 0, -47, 47, -99, 99)))
    shell = shell.cut(ears)
    cap = skin.cut(inner).intersect(zbox(-500, X_TAIL, -300, 300, -300, 0).union(ears.intersect(slab(-99, 0))))
    fitz = hull(SKIN + FIT)
    lug = fitz.cut(hull(SKIN + FIT + TAIL_LUG_T)).intersect(
        zbox(X_TAIL - 6, X_TAIL + TAIL_LUG_L, -300, 300,
             TAIL_LUG_Z - TAIL_LUG_H / 2, TAIL_LUG_Z + TAIL_LUG_H / 2))
    root = inner.cut(hull(SKIN + FIT + TAIL_LUG_T)).intersect(
        zbox(X_TAIL - 6, X_TAIL, -300, 300,
             TAIL_LUG_Z - TAIL_LUG_H / 2, TAIL_LUG_Z + TAIL_LUG_H / 2))
    cap = cap.union(lug).union(root)
    xs = X_TAIL + TAIL_LUG_L / 2
    yw = half_width(fitz, xs, TAIL_LUG_Z)
    for s in (-1, 1):
        cap = cap.cut(ycyl(xs, s * (yw + 2), s * (yw - INSERT_H - 1), TAIL_LUG_Z, INSERT_D))
        shell = shell.cut(ycyl(xs, s * (yw - 1), s * (yw + 20), TAIL_LUG_Z, M3_CLEAR))
    # Слив воды в нижней точке хвоста
    cap = cap.cut(cyls([(X_TAIL - 8, 0)], 5.0, -90, 60))
    return tuple(main_solid(p) for p in (shell, chin, cap.cut(arms_clearance())))


# ---------------------------------------------------------------------------
# Луч, крышка луча, стойка мотора, опора
# ---------------------------------------------------------------------------
def arm_outer():
    a = tube(ARM_SECTIONS, -ARM_H / 2, ARM_H / 2, ARM_N)
    return a.union(zbox(0, ARM_ROOT_L, -ARM_ROOT_W / 2, ARM_ROOT_W / 2, -ARM_H / 2, 0))


def arm_inner(extra=0.0):
    return tube(ARM_SECTIONS, -ARM_H / 2, ARM_H / 2, ARM_N, ARM_WALL + extra, x0=2.5)


def tip_disc(r, z0, z1):
    return cyls([(MOTOR_X, 0)], 2 * r, z0, z1 - z0)


def make_arm():
    """Луч в своих координатах: x от корня, верх z = 0. Печатать разъёмом вниз."""
    tip = tip_disc(ARM_TIP_R, -ARM_H, 0).faces(">Z").edges().fillet(1.0)
    arm = arm_outer().intersect(slab(ARM_SPLIT_Z, 0)).union(tip)
    arm = arm.cut(arm_inner())
    arm = arm.cut(tip_disc(CHANNEL_TIP_R, -ARM_H, -WALL))
    pts = DECK_BOLTS + COVER_PTS[2:]
    z0 = ARM_SPLIT_Z
    arm = arm.union(cyls(pts, PILLAR_D, z0, -z0 - 0.8).intersect(arm_outer()))
    arm = arm.cut(cyls(DECK_BOLTS, INSERT_D, -INSERT_H, INSERT_H))
    arm = arm.cut(cyls(COVER_PTS, INSERT_D, z0, INSERT_H))
    arm = arm.cut(cq.Workplane("XY").center(ARM_WIRE_X, 0).rect(*ARM_WIRE_HOLE).extrude(-6))

    arm = arm.cut(tip_disc(ARM_TOP_HOLE_R, -WALL - 0.1, 0.1))
    pod = polar_pts((MOTOR_X, 0), POD_SCREW_R, (45, 135, 225, 315))
    return arm.cut(cyls(pod, M3_CLEAR, -WALL - 0.1, WALL + 0.2))


def make_arm_cover():
    """Нижняя крышка луча. Координаты луча (z от -ARM_H). Печатать разъёмом вниз."""
    outer = tube(ARM_SECTIONS, -ARM_H / 2, ARM_H / 2, ARM_N)
    zone = slab(-ARM_H - 1, ARM_SPLIT_Z)
    cover = outer.cut(arm_inner()).intersect(zone)
    # Бортик, входящий внутрь луча
    lip = (arm_inner().intersect(slab(ARM_SPLIT_Z - 1.0, ARM_SPLIT_Z))
           .union(arm_inner(FIT).intersect(slab(ARM_SPLIT_Z, ARM_SPLIT_Z + 1.5)))
           .cut(arm_inner(1.3)).intersect(zbox(34, COVER_TIP_X - 8, -50, 50, -50, 50)))
    cover = cover.union(lip)
    cover = cover.union(cyls(COVER_PTS, PILLAR_D, -ARM_H, ARM_H + ARM_SPLIT_Z).intersect(outer))
    cover = cover.cut(cyls(COVER_PTS, M3_CLEAR, -ARM_H, ARM_H + ARM_SPLIT_Z))
    cover = cover.cut(tip_disc(ARM_TIP_R + FIT, -ARM_H - 1, 0))
    x0, x1 = ARM_ROOT_L + 14, COVER_TIP_X - 12
    n = int((x1 - x0) // 9)
    slots = [(x0 + 4.5 + i * 9, 0) for i in range(n)]
    cover = cover.cut(cq.Workplane("XY").workplane(offset=-ARM_H - 1).pushPoints(slots)
                      .slot2D(20, 3.0, angle=90).extrude(5))
    return cover.cut(cyls([(COVER_TIP_X - 8, 0)], 6.0, -ARM_H - 1, 5))


def revolve(points):
    """Тело вращения вокруг Z по точкам (r, z)."""
    return cq.Workplane("XZ").polyline(points).close().revolve(360, (0, 0, 0), (0, 1, 0))


def make_motor_pod():
    """Стойка мотора: низ z = 0 (верх луча), ось мотора в (0, 0). Печатать верхом вниз."""
    h, r, rt = POD_H, ARM_TIP_R, POD_TOP_R
    pod = (cq.Workplane("XZ").moveTo(0, 0).lineTo(r, 0).lineTo(r, 2)
           .spline([(r - 1.2, h * 0.6), (rt, h)], tangents=[(0, 1), (-0.5, 1)], includeCurrent=True)
           .lineTo(0, h).close().revolve(360, (0, 0, 0), (0, 1, 0)))
    pod = pod.cut(cyls([(0, 0)], 2 * POD_RING_IN_R, 0, h - POD_TOP_T))
    pod = pod.cut(cyls(polar_pts((0, 0), POD_SCREW_R, (45, 135, 225, 315)), INSERT_D, 0, INSERT_H))
    holes = [(-MOTOR_HOLES[0] / 2, 0), (MOTOR_HOLES[0] / 2, 0),
             (0, -MOTOR_HOLES[1] / 2), (0, MOTOR_HOLES[1] / 2)]
    pod = pod.cut(cyls(holes, M3_CLEAR, h - POD_TOP_T, POD_TOP_T))
    pod = pod.cut(cyls([(0, 0)], MOTOR_SHAFT_D, h - POD_TOP_T, POD_TOP_T))
    # Прорезь под провода мотора (в сторону корпуса)
    return pod.cut(zbox(-r - 1, -9.0, -4.0, 4.0, h - 6, h))


def make_leg():
    """Опора под мотором: верх z = 0 (низ луча). Печатать фланцем вниз."""
    def cone(off, z0, z1):
        r0, r1, h = ARM_TIP_R - off, LEG_FOOT_R - off, LEG_H
        return (cq.Workplane("XZ").moveTo(0, z0).lineTo(r0, z0)
                .spline([(r0 - 1.5, -8), (r1 + 3.5, -h * 0.45), (r1, z1)],
                        tangents=[(0, -1), (0, -1)], includeCurrent=True)
                .lineTo(0, z1).close().revolve(360, (0, 0, 0), (0, 1, 0)))
    leg = cone(0, 0, -LEG_H).faces("<Z").edges().fillet(4.0)
    leg = leg.cut(cone(LEG_WALL, -LEG_FLANGE_T, -LEG_H + 4))
    pts = polar_pts((0, 0), POD_SCREW_R, (45, 225))
    leg = leg.cut(cyls(pts, M3_CLEAR, -LEG_FLANGE_T - 1, LEG_FLANGE_T + 2))
    return leg.cut(cyls(pts, M3_HEAD_D, -LEG_H, LEG_H - LEG_FLANGE_T))


def make_flow_bracket():
    """Кронштейн MTF-02P под стойками у конца крышки луча. Верх z = 0."""
    il, iw = FLOW[0] + 2 * FIT, FLOW[1] + 2 * FIT
    h = FLOW_BRACKET_T + FLOW[2]
    span = 2 * PILLAR_Y + 8
    bracket = cq.Workplane("XY").box(il + 4, span, FLOW_BRACKET_T, centered=(True, True, False))
    bracket = bracket.union(cq.Workplane("XY").box(il + 4, iw + 4, h, centered=(True, True, False)))
    bracket = bracket.cut(cq.Workplane("XY").box(il, iw, FLOW[2], centered=(True, True, False))
                          .translate((0, 0, FLOW_BRACKET_T)))
    bracket = bracket.cut(cq.Workplane("XY").rect(*FLOW_WINDOW).extrude(FLOW_BRACKET_T))
    bracket = bracket.cut(cyls([(0, -PILLAR_Y), (0, PILLAR_Y)], M3_CLEAR, 0, FLOW_BRACKET_T))
    return bracket.mirror("XY")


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
           ("canopy_rear", "body"), ("lower_shell", "body"), ("chin", "body"),
           ("tail_cap", "body"))]
    for i, a in enumerate(ARM_ANGLES):
        out += [
            (f"arm_{i}", place_on_arm(parts["arm"], a), "arm"),
            (f"arm_cover_{i}", place_on_arm(parts["arm_cover"], a), "arm"),
            (f"motor_pod_{i}", place_on_arm(parts["motor_pod"].translate((MOTOR_X, 0, 0)), a), "light"),
            (f"leg_{i}", place_on_arm(parts["leg"].translate((MOTOR_X, 0, -ARM_H)), a), "dark"),
        ]
    out.append(("flow_bracket", place_on_arm(
        parts["flow_bracket"].translate((COVER_TIP_X, 0, -ARM_H)), ARM_ANGLES[2]), "dark"))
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
        ex, ey = arm_point(a, (DECK_BOLTS[2][0] + PILLAR_D / 2 + COVER_TIP_X - PILLAR_D / 2) / 2)
        g[f"esc_{i}"] = (cq.Workplane("XY").box(*ESC).rotate((0, 0, 0), (0, 0, 1), a)
                         .translate((ex, ey, -ARM_H / 2)))
    return g


COLORS = {"body": (0.95, 0.35, 0.05), "arm": (0.12, 0.12, 0.13),
          "light": (0.92, 0.92, 0.92), "dark": (0.08, 0.08, 0.08)}


def build_assembly(parts):
    """Сборка: повторяющиеся детали — ссылки на одно тело, файл меньше."""
    asm = cq.Assembly(name="drone_frame")
    offset = {"motor_pod": (MOTOR_X, 0, 0), "leg": (MOTOR_X, 0, -ARM_H)}
    for name, shape, group in placed_parts(parts):
        base, _, i = name.rpartition("_")
        loc = cq.Location()
        if i.isdigit():
            x, y, z = offset.get(base, (0, 0, 0))
            shape = parts[base]
            loc = (cq.Location(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), ARM_ANGLES[int(i)])
                   * cq.Location(cq.Vector(ARM_ROOT_R + x, y, z)))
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
    parts["lower_shell"], parts["chin"], parts["tail_cap"] = make_lower()
    parts["arm"] = make_arm()
    parts["arm_cover"] = make_arm_cover()
    parts["motor_pod"] = make_motor_pod()
    parts["leg"] = make_leg()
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
    grams = sum(s.val().Volume() * (4 if n in ("arm", "arm_cover", "motor_pod", "leg") else 1)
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
