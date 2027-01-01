"""Параметрическая рама-корпус спасательного дрона, версия 5.4 (CadQuery).

Запуск:  python drone_frame.py [--check]    (--check: поиск пересечений деталей)
Результат: папка out/ с STEP (для Onshape) и STL (для печати) по каждой детали
и общий STEP сборки с макетами компонентов.

Оси: X вперёд (по стрелке Pixhawk), Y влево, Z вверх. Все размеры в мм.
Z = 0 — нижняя плоскость палубы (верх лучей) и линия разъёма корпуса.
Параметры с пометкой "ИЗМЕРИТЬ" взяты из спецификаций или угаданы.

Форма корпуса — гранёная: списки плоскостей UPPER, LOWER и SHOULDER.
Чтобы изменить форму, правьте точки в этих списках.

Детали:
  canopy_front, canopy_rear  обтекатель из двух частей, стык на винтах M3 изнутри
  deck          палуба: сверху электроника, снизу крестовина, нижний корпус, гимбал
  rack          подвес под палубой сзади: видеозахват, антиискровой AS60, LM2596 камеры
  rx_shelf      полка приёмника над платой питания
  hub           крестовина под палубой: делает раму жёсткой, верхняя половина хомутов
  tube_clamp x4 нижняя половина хомута трубки
  lower_shell   нижний корпус: батарея, по 2 ESC с каждой стороны один за другим
  chin          рамка вокруг гимбала под носом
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
from OCP.gp import gp_Dir, gp_Pln, gp_Pnt
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import HalfspaceIntersection, cKDTree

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
PIXHAWK = (82.0, 50.0, 16.0)       # Pixhawk 2.4.8 (по 3D-модели пользователя)
DAMPER_PLATE = (100.0, 70.0, 1.5)  # нижняя пластина виброразвязки (снято с фото на сетке)
DAMPER_HOLES = (45.0, 45.0)        # отверстия M3 пластины; крайние 88 x 57 заняты шарами
DAMPER_BALL_H = 12.0               # высота резиновых шаров (ИЗМЕРИТЬ)
DAMPER_TOP_T = 1.5
DAMPER_BOSS_H = 4.0                # под пластиной торчат шляпки шаров, около 2 мм
PIXHAWK_TAPE = 1.0
PIXHAWK_STACK_H = (DAMPER_BOSS_H + DAMPER_PLATE[2] + DAMPER_BALL_H
                   + DAMPER_TOP_T + PIXHAWK_TAPE + PIXHAWK[2])

OPI = (65.0, 32.0, 1.2)            # Orange Pi Zero 3W (по 3D-модели пользователя)
OPI_PORT = 1.1                     # разъёмы выступают за край платы
OPI_HOLES = (58.0, 23.0)           # шаг отверстий платы (по 3D-модели)
OPI_TOP_H = 14.0                   # высота над платой с радиатором (ИЗМЕРИТЬ)
OPI_STANDOFF_H = 5.0
RX = (47.0, 26.2, 15.0)            # FlySky FS-iA6B, антенны внутри обтекателя
# Видео без кабеля: камера -> адаптер micro-HDMI -> HDMI папа-папа -> видеозахват -> Type-C в Orange Pi.
# Всё соединено напрямую в одну линию (длина, высота, толщина; снято с фото на сетке).
# Порт камеры лежит плашмя и сдвинут к левому борту, поэтому вся линия плоская и идёт со сдвигом.
HDMI_PORT_H = 16.0                 # от наружной пластины камеры до оси порта (измерено)
HDMI_Y = 8.9                       # сдвиг порта от середины камеры влево (снято с фото, +-0.7)
HDMI_ADAPTER = (29.5, 20.2, 10.8)  # длина, ширина (поперёк дрона), толщина
HDMI_MM = (28.0, 19.5, 12.0)       # корпус папа-папа между гнёздами: по фото, масштаб по вилке 13.9 x 4.45 (+-1.5)
CAPTURE = (58.0, 23.0, 11.2)
CAPTURE_TAIL = 14.0                # конус у выхода кабеля
USBC_PLUG = (26.0, 10.5, 6.5)
USBC_CABLE_D, USBC_CABLE_L = 4.2, 103.0
USBC_Y = -9.0                      # Type-C для данных; питание на -21.5 (по 3D-модели)
AS60 = (51.0, 24.0, 13.5)          # антиискровой переходник XT60
AS60_BOARD = 34.0                  # широкая часть (плата в термоусадке)
LM2596 = (43.5, 21.5, 14.0)        # преобразователь 12 В для камеры (снято с фото на сетке, высота по каталогу)
LM2596_HOLES = (30.0, 16.0)        # два отверстия по диагонали, винты M2.5
PDB = (50.5, 50.5)                 # Matek FCHUB-12S V2 (по руководству); на те же стойки встаёт и плата 36 x 36
PDB_TAB = (4.8, 19.5)              # выступ под провода батареи, смотрит назад
PDB_R = 8.0                        # скругление углов платы
PDB_HOLES = 30.5
PDB_STANDOFF_H = 5.0
PM = (25.0, 21.0, 9.0)             # power module 3DR (ИЗМЕРИТЬ)
ESC = (80.0, 28.0, 10.0)           # Emax BLHeli 40A с конденсаторами (снято с фото на сетке)
FLOW = (21.6, 16.0, 6.5)           # MicoAir MTF-02P
GIMBAL = (66.0, 66.0, 92.0)        # SIYI A8 Mini: круг, который камера заметает при поворотах; низ при взгляде вниз
GIMBAL_BASE = (48.0, 60.0, 28.0)   # неподвижное основание с виброразвязкой (снято с фото на сетке)
GIMBAL_HOLES = (40.0, 40.0)        # шаг крепёжных отверстий гимбала (ИЗМЕРИТЬ)
GIMBAL_CABLE_D = 14.0
BATTERY = (136.0, 44.0, 36.0)      # отсек под 6S 2500 (133 x 43 x 34); 4S 2800 (~120 x 34 x 32) — с пеной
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
# Корпус гранёный: тело = пересечение полупространств. Каждая грань задана тремя точками,
# ось симметрии — y = 0 (грани с y != 0 зеркалятся). Стенка — сдвиг граней внутрь.
W, WB = 45.0, 43.5                 # полуширина верха и низа (низ чуть уже — видна ступенька)
TOP, SIDE_Z, TOP_W = 50.0, 17.0, 29.0
UPPER_BOTTOM = -22.0
X_FRONT, X_REAR = 129.0, -142.0
BATT_RAISE = 4.2                   # над полом: под батареей вставки контейнера
GIMBAL_SPACER = 3.0                # шайбы между палубой и камерой: сверху торчат шляпки шаров
HDMI_Z = -GIMBAL_SPACER - HDMI_PORT_H                    # ось видеотракта под крестовиной
ESC_TOP = -24.6                    # ESC под хомутами трубок (их низ на -21.5)
BELLY_BOTTOM = ESC_TOP - 45.5      # ниже скос дна: ESC должны встать над ним
BATT_TOP = BELLY_BOTTOM + SKIN + FIT + BATT_RAISE + BATTERY[2]
assert BATT_TOP < HDMI_Z - CAPTURE[2] / 2 - 1.5, "батарея упирается в видеозахват"
UPPER = [
    [(0, 0, TOP), (1, 0, TOP), (0, 1, TOP)],                                    # крыша
    [(0, 0, UPPER_BOTTOM), (1, 0, UPPER_BOTTOM), (0, 1, UPPER_BOTTOM)],
    [(0, W, 0), (1, W, 0), (0, W, 1)],                                          # борта
    [(0, W, SIDE_Z), (1, W, SIDE_Z), (0, TOP_W, TOP)],                          # скаты
    [(58, 0, TOP), (58, 1, TOP), (104, 0, 33)],                                 # капот
    [(104, 0, 33), (104, 1, 33), (X_FRONT, 0, 16)],
    [(62, W, SIDE_Z), (62, TOP_W, TOP), (X_FRONT, 21, 14)],                     # скулы
    [(66, W, 0), (66, W, 1), (108, 40, 0)],
    [(108, 40, 0), (108, 40, 1), (X_FRONT, 25, 0)],
    [(X_FRONT, 0, 0), (X_FRONT, 1, 0), (X_FRONT, 0, 1)],
    [(55, 0, UPPER_BOTTOM), (55, 1, UPPER_BOTTOM), (116, 0, -5)],               # подбородок
    [(-56, 0, TOP), (-56, 1, TOP), (X_REAR, 0, 27)],                            # спина
    [(-72, W, SIDE_Z), (-72, TOP_W, TOP), (X_REAR, 28, 19)],
    [(-116, W, 0), (-116, W, 1), (X_REAR, 37, 0)],
    [(X_REAR, 0, 0), (X_REAR, 1, 0), (X_REAR, 0, 1)],
]
LOWER = [
    [(0, 0, 0), (1, 0, 0), (0, 1, 0)],
    [(0, 0, BELLY_BOTTOM), (1, 0, BELLY_BOTTOM), (0, 1, BELLY_BOTTOM)],
    [(0, WB, 0), (1, WB, 0), (0, WB, 1)],
    [(0, WB, BELLY_BOTTOM + 16), (1, WB, BELLY_BOTTOM + 16), (0, 32, BELLY_BOTTOM)],                        # скосы дна
    [(55, 0, 0), (55, 1, 0), (55, 0, 1)],
    [(55, 0, BELLY_BOTTOM + 13), (55, 1, BELLY_BOTTOM + 13), (46, 0, BELLY_BOTTOM)],
    [(-118, 0, BELLY_BOTTOM), (-118, 1, BELLY_BOTTOM), (X_REAR + 2, 0, BELLY_BOTTOM + 25)],   # хвост
    [(-118, WB, 0), (-118, WB, 1), (X_REAR + 2, 36, 0)],
    [(X_REAR + 2, 0, 0), (X_REAR + 2, 1, 0), (X_REAR + 2, 0, 1)],
]
# Плечо луча, координаты луча (x — от центра дрона)
SHOULDER_END = 108.0
SHOULDER = [
    [(30, 0, 0), (30, 1, 0), (30, 0, 1)],
    [(SHOULDER_END, 0, 0), (SHOULDER_END, 1, 0), (SHOULDER_END, 0, 1)],
    [(0, 0, 7), (1, 0, 7), (0, 1, 7)],
    [(0, 0, -26.5), (1, 0, -26.5), (0, 1, -26.5)],
    [(0, 20, 0), (1, 20, 0), (0, 20, 1)],
    [(0, 20, 0), (1, 20, 0), (0, 14, 7)],
    [(0, 20, -21), (1, 20, -21), (0, 15, -26.5)],
    [(80, 20, 0), (80, 20, 1), (SHOULDER_END, 12.5, 0)],
    [(80, 0, 7), (80, 1, 7), (SHOULDER_END, 0, -0.4)],
    [(80, 0, -26.5), (80, 1, -26.5), (SHOULDER_END, 0, -20.6)],
]
EDGE_R = 2.0                       # скругление рёбер

DECK_T = 5.0
DECK_X = (-122.0, 123.0)
X_JOINT = 0.0                      # стык передней и задней половины обтекателя
X_CHIN = 55.0                      # дальше вперёд под палубой рамка гимбала chin
X_TAIL = -116.0                    # стык нижнего корпуса и хвостового люка

# Раскладка на палубе (центры)
PIXHAWK_POS = (4.0, 0.0)
OPI_POS = (-64.0, 0.0)              # поперёк, портами Type-C назад
PDB_POS = (85.0, 0.0)
PM_POS = (0.0, -16.5)               # под крестовиной, над батареей, между канавками трубок
PM_WALL = 5.0                      # высота бортиков на крестовине
CABLE_NOTCH = (8.0, -13.0, 13.0)          # вырез у хвоста под провод батареи (разъём у люка)
CANOPY_SCREW_X = (117.0, 16.0, -112.0)   # винты обтекателя по бортам
CANOPY_SCREW_Z = 11.0
TAB_T, TAB_L = 7.5, 9.0
LOWER_SCREWS = [(45.0, -14.0)]     # слева место занято видеотрактом; ещё 4 винта держат низ за хомуты трубок (SHELL_SCREW)
CHIN_SCREWS = [(70.0, 37.0), (70.0, -37.0), (90.0, 36.5), (90.0, -36.5)]
CABLE_SLOTS = [(54.0, 13.5), (54.0, -13.5), (-55.0, 13.5), (-55.0, -13.5)]   # провода вниз к ESC
CABLE_SLOT = (7.0, 15.0)

# Подвес rack под палубой: винты M3 снизу в палубу
RACK_SCREWS = [(-44.0, 13.5), (-44.0, -13.5), (-65.0, 22.0), (-93.0, -22.0)]
RACK_FOAM = 1.5                    # пена вокруг захвата: камера висит на резинках
RACK_T = 2.4
AS60_C = (-79.0, -12.9, -15.5)     # центр антиискрового переходника

LM2596_POS = (-91.0, 23.0)         # лежит под палубой слева, деталями вниз, выходом вперёд
LM2596_BOSS_H = 3.0

# Полка приёмника стоит на плате питания, на тех же винтах
RX_POS = (70.0, 1.0)
RX_LEG_H = 8.0                     # от платы питания до полки
RX_SHELF_T = 3.0

# Гимбал
GIMBAL_X = 91.0
CAPTURE_END = GIMBAL_X - GIMBAL_BASE[0] / 2 - HDMI_ADAPTER[0] - HDMI_MM[0] - CAPTURE[0]   # зад захвата, x
RACK_CLIP = (CAPTURE_END - 10.5, CAPTURE_END + 7.5)   # скоба видеозахвата, x
RACK_TIE_X = CAPTURE_END - 6.5     # стяжка вокруг конуса захвата
GIMBAL_OPENING = (53.0, 64.0)
GIMBAL_CABLE_DX = 22.0

# Обтекатель
JOINT_T, JOINT_W, JOINT_Z = 4.0, 8.0, 12.0
JOINT_PTS = [(0.0, 44.3), (32.0, 31.0), (-32.0, 31.0), (39.2, 17.0), (-39.2, 17.0)]   # y, z
GPS_HOLDER_HOLES = (27.0, 27.0)    # шаг отверстий основания стойки GPS (ИЗМЕРИТЬ)
GPS_HOLDER_POS = (-88.0, 0.0)
GPS_PAD_D = 52.0
GPS_PAD_Z = 47.0
GPS_CABLE_D = 8.0
SAFETY_D = 12.0                    # корпус кнопки safety (ИЗМЕРИТЬ)
SAFETY_POS = (-129.0, 0.0)
GILL_X, GILL_L, GILL_W = (-46.0, -57.0, -68.0, -79.0), 14.0, 4.0    # щели в скатах, z центра GILL_Z
GILL_Z = 27.0
VENT_X, VENT_Z = (33.0, 24.0, 15.0, 6.0, -88.0, -97.0, -106.0), BELLY_BOTTOM + 31.0
VENT_L = 16.0
STRIPE_X, STRIPE_Y, STRIPE_W, STRIPE_DEPTH = (-52.0, 50.0), 24.0, 3.0, 0.6   # канавки под цветную плёнку
VISOR = (40.0, 10.0, 0.8)          # ниша «визора» на носу: ширина, высота, глубина
VISOR_Z = 6.5

# Батарея и контейнер
BATT_FRONT = 40.0
BATT_Z0 = BELLY_BOTTOM + SKIN + FIT + BATT_RAISE
CONTAINER_HOLES = (100.0, 32.0)    # точки крепления будущего контейнера
CONTAINER_X = -28.0
CONTAINER_H = 0.0                  # высота контейнера: прибавится к высоте шасси
TAIL_LUG_Z, TAIL_LUG_H, TAIL_LUG_L, TAIL_LUG_T = -17.2, 9.0, 11.0, 8.0

# ESC стоят на ребре у бортов, по два с каждой стороны, один за другим.
# Каждый вставляется сверху между двумя столбиками и стенкой.
ESC_X = (10.0, -78.0)              # между ними 8 мм под провода
ESC_Y = WB - SKIN - 0.6 - ESC[2] / 2
ESC_POST_DX = (-25.0, 25.0)
ESC_POST = (6.0, 2.8)              # столбик: вдоль борта, поперёк

# Лучи: карбоновая трубка. Местные координаты: x — расстояние от центра дрона
ARM_ANGLES = (45.0, 135.0, 225.0, 315.0)
MOTOR_R = MOTOR_DIAG / 2
ARM_ROOT_R = 0.0
TUBE_D, TUBE_ID = 16.0, 14.0       # ИЗМЕРИТЬ свою трубку
TUBE_Z = -10.5                     # ось трубки
TUBE_X = (38.0, MOTOR_R - 12.0)
TUBE_L = TUBE_X[1] - TUBE_X[0]
SPLIT_GAP = 0.2                    # недожим каждой половины хомута
PM_TOP = TUBE_Z + SPLIT_GAP - 0.3  # верх power module

# Крестовина и хомуты
HUB_X, HUB_W = 74.0, 31.0
CLAMP_X0, CLAMP_H = 38.0, 11.0
CLAMP_CORNER_Y = 21.6              # внутренние углы хомутов срезаны: между ними видеотракт и XT60
CLAMP_BOLTS = [(47.0, -11.6), (47.0, 11.6), (60.5, -11.6), (60.5, 11.6)]
SHELL_SCREW = [(69.5, -11.6), (69.5, 11.6)]   # винты нижнего корпуса снизу в хомут
CLAMP_PIN_X = 52.0                 # винт насквозь через трубку: держит от проворота
HEAD_SINK = 1.7                    # утопить головки в палубу (винты с низкой головкой)

# Мотогондола
POD_R = 20.5                       # до грани восьмигранника
POD_H = 12.0                       # винты идут рядом с корпусом, а не над ним
POD_TOP_R = 18.0
POD_TOP_T = 4.0
POD_CAVITY_R = 10.8                # полость под провода и винты мотора
POD_SCREW_R = 15.5
SLEEVE_X0, SLEEVE_HW, SLEEVE_HH = 174.0, 17.0, 12.5
SLEEVE_BOLTS = [(181.0, -12.5), (181.0, 12.5)]
SLEEVE_PIN_X = 193.0
LEG_WALL = 2.6
LEG_FLANGE_Z = -23.0               # низ гондолы
LEG_R, LEG_FOOT_R, LEG_RAKE = 11.5, 6.0, 10.0   # до грани; наклон наружу, мм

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
# Гранёные тела
# ---------------------------------------------------------------------------
def faceted(planes, inset=0.0, inside=(0, 0, 0)):
    """Выпуклое тело из граней [три точки]; стенка: каждая грань сдвигается внутрь на inset."""
    o = np.array(inside, float)
    half = []
    for tri in planes:
        a, b, c = (np.array(q, float) for q in tri)
        n = np.cross(b - a, c - a)
        n /= np.linalg.norm(n)
        if n @ (o - a) > 0:
            n = -n
        for m in ((1, -1) if abs(n[1]) > 1e-9 else (1,)):
            nn, aa = n * (1, m, 1), a * (1, m, 1)
            half.append((*nn, -(nn @ aa) + inset))
    half = np.unique(np.round(half, 9), axis=0)
    pts = []
    for q in HalfspaceIntersection(half, o).intersections:
        if all(np.linalg.norm(q - e) > 1e-4 for e in pts):
            pts.append(q)
    pts = np.array(pts)
    faces = []
    for h in half:
        q = pts[np.abs(pts @ h[:3] + h[3]) < 1e-4]
        if len(q) < 3:
            continue
        c = q.mean(0)
        u = q[0] - c
        u /= np.linalg.norm(u)
        v = np.cross(h[:3], u)
        q = q[np.argsort(np.arctan2((q - c) @ v, (q - c) @ u))]
        keep = [i for i in range(len(q)) if np.linalg.norm(q[i] - q[i - 1]) > 1e-3]
        if len(keep) > 2:
            wire = cq.Wire.makePolygon([cq.Vector(*q[i]) for i in keep], close=True)
            plane = gp_Pln(gp_Pnt(*map(float, c)), gp_Dir(*map(float, h[:3])))
            faces.append(cq.Face(BRepBuilderAPI_MakeFace(plane, wire.wrapped, True).Face()))
    return cq.Workplane().add(cq.Solid.makeSolid(cq.Shell.makeShell(faces)).fix())


def soften(shape, radius=EDGE_R):
    """Скругляет все рёбра; если не выходит — радиус меньше."""
    v = shape.val().Volume()
    for k in (1.0, 0.8, 0.6, 0.45, 0.3):
        try:
            out = shape.edges().fillet(radius * k)
            if out.val().isValid() and 0.95 * v < out.val().Volume() < v:
                return out
        except Exception:      # OCC бросает разные исключения
            pass
    print("  рёбра не скруглены")
    return shape


def octagon(cx, r0, z0, r1, z1, shift=0.0, inset=0.0):
    """Восьмигранный конус вокруг (cx, 0), r — до грани."""
    planes = [[(cx, 0, z), (cx + 1, 0, z), (cx, 1, z)] for z in (z0, z1)]
    for i in range(5):
        a = math.radians(45 * i)
        n, t = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
        p0, p1 = np.array([cx, 0]) + n * r0, np.array([cx + shift, 0]) + n * r1
        planes.append([(*p0, z0), (*(p0 + t), z0), (*p1, z1)])
    return faceted(planes, inset, (cx + shift / 2, 0, (z0 + z1) / 2))


_cache = {}


def hull(inset=0.0):
    """Корпус без плеч, стенки сдвинуты внутрь на inset."""
    if inset not in _cache:
        u, lo = faceted(UPPER, inset), faceted(LOWER, inset, (0, 0, -30))
        if inset == 0:
            u, lo = soften(u), soften(lo)
        _cache[inset] = u.union(lo)
    return _cache[inset]


def body(inset=0.0):
    """Корпус вместе с плечами лучей."""
    key = ("body", inset)
    if key not in _cache:
        sh = faceted(SHOULDER, inset, (60, 0, TUBE_Z))
        _cache[key] = hull(inset).union(on_arms(soften(sh) if inset == 0 else sh))
    return _cache[key]


def outer_skin():
    return body()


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
    """Плита по внутреннему контуру обтекателя."""
    return faceted(UPPER, SKIN + FIT).intersect(zbox(*DECK_X, -100, 100, 0, DECK_T))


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
    deck = deck.union(cyls(opi, 5.0, top, OPI_STANDOFF_H))
    deck = deck.cut(cyls(opi, 2.2, 0, top + OPI_STANDOFF_H))

    # Крепление гимбала снизу, над ним плата питания
    gimbal = square_pts((GIMBAL_X, 0), *GIMBAL_HOLES)
    deck = deck.cut(cyls(RACK_SCREWS, INSERT_D, 0, top))
    deck = deck.union(cyls(gimbal, BOSS_D - 2, top, 2.0))
    deck = deck.cut(cyls(gimbal, INSERT_D, 0, INSERT_H))
    deck = deck.cut(cyls([(GIMBAL_X + GIMBAL_CABLE_DX, 0)], GIMBAL_CABLE_D, 0, top))
    pdb = square_pts(PDB_POS, PDB_HOLES, PDB_HOLES)
    deck = deck.union(cyls(pdb, 7.0, top, PDB_STANDOFF_H))
    deck = deck.cut(cyls(pdb, INSERT_D, top + PDB_STANDOFF_H - INSERT_H, INSERT_H))

    # Провод батареи: вырез у хвоста, разъём доступен через люк
    deck = deck.cut(zbox(DECK_X[0] - 1, DECK_X[0] + CABLE_NOTCH[0],
                         CABLE_NOTCH[1], CABLE_NOTCH[2], -1, top + 1))
    deck = deck.cut(cyls(LOWER_SCREWS + CHIN_SCREWS, INSERT_D, 0, top))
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
    return zbox(x0, HUB_X, -HUB_W / 2, HUB_W / 2, z0, z1)


def make_hub():
    """Крестовина под палубой: z от TUBE_Z до 0. Печатать верхом (к палубе) на стол."""
    hub = on_arms(clamp_outline(0, TUBE_Z + SPLIT_GAP, 0))
    # Канавка под трубку; ближе к центру она открыта вниз, там выходят провода мотора
    hub = hub.cut(on_arms(bar(24, 200, TUBE_D)))
    hub = hub.cut(cyls([(0, 0)], 20.0, -50, 60))
    hub = hub.cut(cyls(LOWER_SCREWS + CHIN_SCREWS, 11.0, -50, 60))
    for x, y in CABLE_SLOTS:
        hub = hub.cut(zbox(x - CABLE_SLOT[0] / 2, x + CABLE_SLOT[0] / 2,
                           y - CABLE_SLOT[1] / 2, y + CABLE_SLOT[1] / 2, -50, 1))
    gimbal = square_pts((GIMBAL_X, 0), *GIMBAL_HOLES)
    hub = hub.cut(cyls(gimbal, 8.0, -50, 60))
    pts = [arm_point(a, x, y) for a in ARM_ANGLES for x, y in CLAMP_BOLTS + [(CLAMP_PIN_X, 0)]]
    hub = hub.cut(cyls(pts, M3_CLEAR, -50, 60))
    # Power module снизу: два бортика, стяжка проходит сквозь них и по канавке над модулем
    (x, y), zb = PM_POS, TUBE_Z + SPLIT_GAP
    for s in (-1, 1):
        y0, y1 = sorted((y + s * (PM[1] / 2 + FIT), y + s * (PM[1] / 2 + FIT + 1.6)))
        hub = hub.union(zbox(x - 12.5, x + 12.5, y0, y1, zb - PM_WALL, zb + 1.5))    # внутренний — мостом над отверстием
    return hub.cut(zbox(x - 2.5, x + 2.5, y - 16, y + 16, zb - 0.01, zb + 1.8)).cut(
        zbox(x - 2.5, x + 2.5, y - 16, y + 16, zb - 1.0, zb))


def make_tube_clamp():
    """Нижняя половина хомута, координаты луча. Вставки M3 запрессовать снизу."""
    z0 = TUBE_Z - CLAMP_H
    c = clamp_outline(CLAMP_X0, z0, TUBE_Z - SPLIT_GAP).edges("|X and <Z").fillet(2.5)
    c = c.cut(bar(0, 200, TUBE_D))
    c = c.cut(cyls(CLAMP_BOLTS, M3_CLEAR, -50, 60))
    k = CLAMP_CORNER_Y * math.sqrt(2)              # граница |y| в координатах луча
    for v in (-1, 1):
        c = c.cut(cq.Workplane("XY").workplane(offset=z0 - 1)
                  .polyline([(0, 0), (k, 0), (k + 20, v * 20), (0, v * 20)]).close().extrude(CLAMP_H + 2))
    c = c.cut(cyls(CLAMP_BOLTS + SHELL_SCREW, INSERT_D, z0, INSERT_H))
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
def chin_zone(grow=0.0):
    """Область рамки гимбала: перед нижним корпусом, под палубой, между плечами."""
    x0 = X_CHIN - grow
    return (cq.Workplane("XY").workplane(offset=-60)
            .polyline([(x0, x0 - 13), (W + 13.5, W + 0.5), (200, W + 0.5),
                       (200, -W - 0.5), (W + 13.5, -W - 0.5), (x0, 13 - x0)]).close().extrude(60 + grow))


def make_canopy():
    skin = outer_skin()
    canopy = skin.cut(body(SKIN)).intersect(slab(TUBE_Z, 300))

    # Площадка GPS
    gx, gy = GPS_HOLDER_POS
    pad = cyls([GPS_HOLDER_POS], GPS_PAD_D, 20, GPS_PAD_Z - 20).edges(">Z").chamfer(1.5)
    canopy = canopy.union(pad.cut(hull(SKIN)))

    # Стык половин: внутренний фланец с винтами вдоль X
    band = (hull(SKIN).cut(hull(SKIN + JOINT_W))
            .intersect(zbox(X_JOINT - JOINT_T, X_JOINT + JOINT_T, -200, 200, JOINT_Z, 200)))
    stack = DECK_T + PIXHAWK_STACK_H
    dy, py = DAMPER_PLATE[1] / 2 + 1, PIXHAWK[1] / 2 + 1
    band = band.cut(zbox(-50, 50, -dy, dy, 0, stack - PIXHAWK[2] + 1)).cut(zbox(-50, 50, -py, py, 0, stack + 0.6))
    canopy = canopy.union(band)
    canopy = canopy.cut(cq.Workplane("YZ").workplane(offset=X_JOINT - 10).pushPoints(JOINT_PTS)
                        .circle(M3_CLEAR / 2).extrude(20))

    canopy = canopy.cut(cyls(square_pts(GPS_HOLDER_POS, *GPS_HOLDER_HOLES), M3_CLEAR, 20, 80))
    canopy = canopy.cut(cyls([(gx, gy)], GPS_CABLE_D, 20, 80))
    canopy = canopy.cut(cyls([SAFETY_POS], SAFETY_D, 15, 300))

    # Винты по бортам
    for x in CANOPY_SCREW_X:
        yo = half_width(hull(), x, CANOPY_SCREW_Z)
        for s in (-1, 1):
            canopy = canopy.cut(ycyl(x, s * (yo - 8), s * (yo + 5), CANOPY_SCREW_Z, M3_CLEAR))
            canopy = canopy.cut(ycyl(x, s * (yo - 0.8), s * (yo + 5), CANOPY_SCREW_Z, M3_HEAD_D))

    canopy = canopy.cut(slots(GILL_X, GILL_Z, GILL_L))

    # Канавки под цветную плёнку и ниша «визора»
    shallow = skin.cut(hull(STRIPE_DEPTH))
    for s in (-1, 1):
        y = s * STRIPE_Y
        canopy = canopy.cut(zbox(*STRIPE_X, y - STRIPE_W / 2, y + STRIPE_W / 2, 40, 90).intersect(shallow))
    w, h, dep = VISOR
    canopy = canopy.cut(zbox(X_FRONT - dep, X_FRONT + 5, -w / 2, w / 2, VISOR_Z - h / 2, VISOR_Z + h / 2))

    canopy = canopy.cut(on_arms(bar(60, 200, TUBE_D + 2 * FIT))).cut(chin_zone(0.2))
    front = canopy.intersect(zbox(X_JOINT, 500, -300, 300, -300, 300))
    rear = canopy.intersect(zbox(-500, X_JOINT, -300, 300, -300, 300))
    return main_solid(front), main_solid(rear)


def slots(xs, z, length):
    """Наклонные щели в обоих бортах; внутрь поднимаются на 25 градусов, вода стекает наружу."""
    out = None
    for x in xs:
        yo = half_width(hull(), x, z)
        for s in (-1, 1):
            q = (cq.Workplane("XY").box(length, 26, GILL_W).edges("|Y").fillet(GILL_W / 2 - 0.3)
                 .rotate((0, 0, 0), (0, 1, 0), -58).rotate((0, 0, 0), (1, 0, 0), -25 * s)
                 .translate((x, s * (yo - 1), z)))
            out = q if out is None else out.union(q)
    return out


# ---------------------------------------------------------------------------
# Нижний корпус и хвостовой люк
# ---------------------------------------------------------------------------
def main_solid(shape):
    """Самое большое тело: отбрасывает крошки после вычитаний."""
    return cq.Workplane().add(max(shape.solids().vals(), key=lambda v: v.Volume()))


def make_lower():
    skin, inner = outer_skin(), body(SKIN)
    low = slab(-300, TUBE_Z).cut(chin_zone())
    shell = skin.cut(inner).intersect(low).intersect(zbox(X_TAIL, 300, -300, 300, -300, 0))
    solid = hull(SKIN / 2)          # рёбра кончаются внутри обшивки: без совпадающих граней
    inside = solid.intersect(zbox(X_TAIL + 0.5, 300, -300, 300, -300, 0))

    # Передняя колонна в палубу и четыре площадки под винты в хомуты
    shell = shell.union(cyls(LOWER_SCREWS, 9.0, -90, 90).intersect(inside))
    # (по одному на луч, у борта: второе отверстие хомута свободно, деталь симметричная)
    points = [arm_point(a, SHELL_SCREW[0][0], (1 if a in (45.0, 225.0) else -1) * SHELL_SCREW[1][1])
              for a in ARM_ANGLES]
    pads = cyls(points, 9.5, -60, 60 + TUBE_Z - CLAMP_H - 0.2)
    pads = pads.intersect(on_arms(faceted(SHOULDER, SKIN / 2, (60, 0, TUBE_Z))))
    shell = shell.union(pads)
    shell = shell.cut(cyls(points + LOWER_SCREWS, M3_CLEAR, -90, 91))
    shell = shell.cut(cyls(points, M3_HEAD_D, -90, 90 - 24.3)).cut(cyls(LOWER_SCREWS, M3_HEAD_D, -90, 82))

    # Проход видеотракта от камеры, открыт вверх: корпус снимается, ничего не отключая
    shell = shell.cut(hdmi_gate())

    # Ложе батареи: две полозья, боковые направляющие, упор спереди
    y_out = BATTERY[1] / 2 + FIT + 0.4
    for s in (-1, 1):
        a, b = sorted((s * 5.0, s * 7.5))
        shell = shell.union(zbox(X_TAIL + 1, BATT_FRONT, a, b, -90, BATT_Z0).intersect(inside))
        a, b = sorted((s * y_out, s * (y_out + 1.8)))
        shell = shell.union(zbox(X_TAIL + 1, BATT_FRONT, a, b, -90, BATT_Z0 + 10).intersect(inside))
    shell = shell.union(zbox(BATT_FRONT + 0.4, BATT_FRONT + 2.6, -14, 14, -90, BATT_Z0 + 16)
                        .intersect(inside))

    # Вставки под сбрасываемый контейнер
    cont = square_pts((CONTAINER_X, 0), *CONTAINER_HOLES)
    shell = shell.union(cyls(cont, BOSS_D, -90, 90 + BATT_Z0 - 0.4).intersect(inside))
    shell = shell.cut(cyls(cont, INSERT_D, -90, 90 + BATT_Z0 - 1.2))

    # ESC: два столбика у каждого, под ESC полочка; сверху столбик со скосом и зацепом
    zb = ESC_TOP - ESC[1]
    yi = ESC_Y - ESC[2] / 2 - 0.3                 # внутренняя грань ESC с зазором
    px, py = ESC_POST
    for ex in ESC_X:
        for dx in ESC_POST_DX:
            x0, x1 = ex + dx - px / 2, ex + dx + px / 2
            post = zbox(x0, x1, yi - py, yi, -90, ESC_TOP + 2.6)
            nib = (cq.Workplane("YZ").workplane(offset=x0)
                   .polyline([(yi - 0.5, ESC_TOP + 0.3), (yi + 0.9, ESC_TOP + 0.5), (yi, ESC_TOP + 2.6),
                              (yi - 0.5, ESC_TOP + 2.6)]).close().extrude(px))
            foot = zbox(x0 + 2, x1 - 2, y_out + 1, 60, -90, zb - 0.2)      # полочка до борта
            brace = (cq.Workplane("YZ").workplane(offset=x0 + 2)            # косынка к ложу батареи
                     .polyline([(y_out + 1, -90), (yi - 1, -90), (yi - 1, zb + 14), (y_out + 1, zb - 4)])
                     .close().extrude(px - 4))
            post = post.union(nib).union(foot).union(brace).intersect(inside)
            shell = shell.union(post).union(post.mirror("XZ"))

    shell = shell.cut(slots(VENT_X, VENT_Z, VENT_L)).cut(on_arms(bar(60, 200, TUBE_D + 2 * FIT)))

    # Хвостовой люк: сверху два выступа с винтами M3 в бортах, снизу язычок под батарею
    fitz = hull(SKIN + FIT)
    xs = X_TAIL + TAIL_LUG_L / 2
    yw = half_width(fitz, xs, TAIL_LUG_Z)
    z0, z1 = TAIL_LUG_Z - TAIL_LUG_H / 2, TAIL_LUG_Z + TAIL_LUG_H / 2
    for s in (-1, 1):
        shell = shell.cut(ycyl(xs, s * (yw - 1), s * (yw + 20), TAIL_LUG_Z, M3_CLEAR))
    cap = skin.cut(inner).intersect(low).intersect(zbox(-500, X_TAIL, -300, 300, -300, 0))
    core = hull(SKIN + FIT + TAIL_LUG_T)
    cap = cap.union(fitz.cut(core).intersect(zbox(X_TAIL - 6, X_TAIL + TAIL_LUG_L, -300, 300, z0, z1)))
    cap = cap.union(solid.cut(core).intersect(zbox(X_TAIL - 8, X_TAIL, -300, 300, z0, z1)))
    tz = BELLY_BOTTOM + SKIN + FIT
    cap = cap.union(zbox(X_TAIL - 8, X_TAIL + 10, -4, 4, tz, tz + 2.4)
                    .union(zbox(X_TAIL - 8, X_TAIL, -4, 4, -90, tz + 1)).intersect(solid))
    for s in (-1, 1):
        cap = cap.cut(ycyl(xs, s * (yw + 2), s * (yw - INSERT_H - 1), TAIL_LUG_Z, INSERT_D))
    # Слив воды в нижней точке хвоста
    cap = cap.cut(cyls([(X_TAIL - 6, 12)], 4.0, -90, 40))
    return main_solid(shell), main_solid(cap)


def hdmi_gate():
    w, h = HDMI_ADAPTER[1] / 2 + 1.5, HDMI_ADAPTER[2] / 2 + 1.5
    return zbox(40, 71, HDMI_Y - w, HDMI_Y + w, HDMI_Z - h, 1)


def lm2596_holes():
    (x, y), (a, b) = LM2596_POS, LM2596_HOLES
    return [(x + a / 2, y + b / 2), (x - a / 2, y - b / 2)]


def make_rack():
    """Подвес под палубой: скоба захвата, карман AS60, бобышки LM2596. Печатать плитой на стол.

    Детали вставляются снизу и держатся стяжкой через пазы.
    """
    t = RACK_T
    ax, ay, az = AS60_C
    c0, c1 = RACK_CLIP
    a, b = ax - AS60_BOARD / 2 - FIT, ax + AS60_BOARD / 2 + FIT
    yl, yh = ay - AS60[1] / 2 - FIT, ay + AS60[1] / 2 + FIT
    ctop = HDMI_Z + CAPTURE[2] / 2 + RACK_FOAM             # потолок над захватом

    # Плита к палубе
    r = zbox(a - t, b + t, yl - t, 26.5, -t, 0).union(zbox(b + t - 1, c1, -19, 19, -t, 0))
    # Скоба захвата: потолок, две стенки у конуса, паз под стяжку
    y0, y1 = HDMI_Y - 11.0, HDMI_Y + 11.0
    r = r.union(zbox(c0, c1, y0 - 2, y1 + 2, ctop, 0).cut(zbox(c0 + 2, c1 + 1, y0, y1, ctop + 2, -t)))
    for u0, u1 in ((y0 - 2, y0), (y1, y1 + 2)):
        r = r.union(zbox(c0, CAPTURE_END - 2.5, u0, u1, HDMI_Z - 3.0, 0))
        r = r.cut(zbox(RACK_TIE_X - 2, RACK_TIE_X + 2, u0 - 1, u1 + 1, HDMI_Z - 1.5, HDMI_Z + 0.5))
    # Карман AS60: потолок, стенки и уголки, чтобы деталь не ездила вдоль
    top, low = az + AS60[2] / 2 + 0.3, az - 2.0
    r = r.union(zbox(a - t, b + t, yl - t, yh + t, top, top + 2))
    for v0, v1 in ((yl - t, yl), (yh, yh + t)):
        for u0, u1 in ((a - t, a + 7), (b - 7, b + t)):
            r = r.union(zbox(u0, u1, v0, v1, low, 0))
    for u0, u1 in ((a - t, a), (b, b + t)):
        for v0, v1 in ((yl - t, yl + 3), (yh - 3, yh + t)):
            r = r.union(zbox(u0, u1, v0, v1, low, 0))
    r = r.cut(zbox(ax - 3, ax + 3, yl - t - 1, yh + t + 1, top - 0.01, top + 1.2))
    # Преобразователь камеры: две бобышки под винты M2.5x6, плата деталями вниз
    lm = lm2596_holes()
    r = r.union(zbox(lm[1][0] - 4, b + t, lm[1][1] - 4, lm[0][1] + 4, -t, 0))
    r = r.union(cyls(lm, 6.0, -t - LM2596_BOSS_H, LM2596_BOSS_H + 0.5)).cut(cyls(lm, 2.2, -t - LM2596_BOSS_H - 1, 20))
    # Доступ отвёрткой, проходы проводов, место под крестовину и хомуты
    r = r.cut(cyls(RACK_SCREWS, M3_CLEAR, -60, 61)).cut(cyls(RACK_SCREWS, 7.0, -60, 60 - t))
    for x, y in CABLE_SLOTS:
        r = r.cut(zbox(x - 4.5, x + 4.5, y - 8.5, y + 8.5, -t - 0.01, 1))
    r = r.cut(on_arms(clamp_outline(0, TUBE_Z - CLAMP_H - 0.4, 1).union(
        zbox(0, HUB_X + 0.5, -HUB_W / 2 - 0.4, HUB_W / 2 + 0.4, TUBE_Z - CLAMP_H - 0.4, 1))))
    return main_solid(r)


def make_rx_shelf():
    """Полка приёмника: ножки стоят на плате питания, винты M3 насквозь. Печатать вверх ногами."""
    z0 = DECK_T + PDB_STANDOFF_H + 1.7
    z1 = z0 + RX_LEG_H
    holes = square_pts(PDB_POS, PDB_HOLES, PDB_HOLES)
    (rx, ry), (px, py) = RX_POS, PDB_POS
    h = PDB_HOLES / 2 + 3.5
    lx, ly = RX[1] / 2 + FIT, RX[0] / 2 + FIT              # приёмник стоит поперёк
    plate = zbox(px - h, px + h, py - h, py + h, z1, z1 + RX_SHELF_T)
    plate = plate.union(zbox(rx - lx - 1.6, rx + lx + 1.6, ry - ly - 1.6, ry + ly + 1.6, z1, z1 + RX_SHELF_T))
    shelf = plate.union(cyls(holes, 7.0, z0, RX_LEG_H))
    lip = rect_ring(RX_POS, (2 * lx, 2 * ly), 1.6, z1 + RX_SHELF_T, 3.0)
    lip = lip.cut(zbox(rx - 7, rx + 7, -100, 100, z1, z1 + 20))    # разъёмы и антенны
    shelf = shelf.union(lip)
    shelf = shelf.intersect(hull(SKIN + 1.0))
    # Окно: меньше веса, видно плату; пазы под стяжку
    shelf = shelf.cut(zbox(px - 9, px + 9, py - 9, py + 9, z1 - 1, z1 + 10))
    for s in (-1, 1):
        shelf = shelf.cut(zbox(rx + s * (lx - 1.5) - 1.0, rx + s * (lx - 1.5) + 1.0, ry - 14.5, ry - 10, z1 - 1, z1 + 9))
    return main_solid(shelf.cut(cyls(holes, M3_CLEAR, 0, 80)).cut(cyls(holes, M3_HEAD_D, z1 + RX_SHELF_T - 2.0, 20)))


def make_chin():
    """Рамка вокруг гимбала, 4 винта M3 снизу в палубу."""
    chin = outer_skin().cut(body(SKIN)).intersect(chin_zone()).intersect(slab(-300, 0))
    solid = hull(SKIN / 2).intersect(chin_zone()).intersect(slab(-300, 0))
    lx, ly = GIMBAL_OPENING
    # Бортик вокруг выреза и колонны
    rim = (rounded_cut(GIMBAL_X - lx / 2 - 1.6, GIMBAL_X + lx / 2 + 1.6, ly + 3.2, 5.0, -60, 0)
           .cut(rounded_cut(GIMBAL_X - lx / 2, GIMBAL_X + lx / 2, ly, 4.0, -61, 1)))
    chin = chin.union(rim.intersect(solid)).union(cyls(CHIN_SCREWS, 8.0, -60, 60).intersect(solid))
    chin = chin.cut(rounded_cut(GIMBAL_X - lx / 2, GIMBAL_X + lx / 2, ly, 4.0, -61, 1))
    chin = chin.cut(hdmi_gate())
    chin = chin.cut(cyls(CHIN_SCREWS, M3_CLEAR, -60, 61)).cut(cyls(CHIN_SCREWS, M3_HEAD_D, -60, 56.5))
    return main_solid(chin.cut(on_arms(bar(36, 200, TUBE_D + 2 * FIT))))


# ---------------------------------------------------------------------------
# Мотогондола
# ---------------------------------------------------------------------------
def nacelle_holes(shape):
    pod = polar_pts((MOTOR_R, 0), POD_SCREW_R, (45, 135, 225, 315))
    return shape.cut(cyls(pod + SLEEVE_BOLTS + [(SLEEVE_PIN_X, 0)], M3_CLEAR, -60, 100)), pod


def nacelle(z0, z1):
    """Наружная форма гондолы между z0 и z1: восьмигранник под мотором и рукав трубки."""
    pod = soften(octagon(MOTOR_R, POD_R + 2, LEG_FLANGE_Z, POD_TOP_R, POD_H), 1.5)
    x0, x1, w, h = SLEEVE_X0, MOTOR_R + 2, SLEEVE_HW, SLEEVE_HH
    zt, zb = TUBE_Z + h, TUBE_Z - h
    arm = soften(faceted([
        [(x0, 0, 0), (x0, 1, 0), (x0, 0, 1)], [(x1, 0, 0), (x1, 1, 0), (x1, 0, 1)],
        [(0, 0, zt), (1, 0, zt), (0, 1, zt)], [(0, 0, zb), (1, 0, zb), (0, 1, zb)],
        [(0, w, 0), (1, w, 0), (0, w, 1)],
        [(0, w, zt - 5), (1, w, zt - 5), (0, w - 5, zt)],
        [(0, w, zb + 5), (1, w, zb + 5), (0, w - 5, zb)],
        [(x0, 0, zt - 2.5), (x0, 1, zt - 2.5), (x0 + 12, 0, zt)],
    ], 0.0, (MOTOR_R - 20, 0, TUBE_Z)), 1.5)
    return pod.union(arm).intersect(slab(z0, z1))


def make_motor_top():
    """Верх гондолы: мотор, верхняя половина рукава. Печатать разъёмом вниз."""
    h, z0 = POD_H, TUBE_Z + SPLIT_GAP
    pod = nacelle(z0, 60)
    pod = pod.cut(bar(0, MOTOR_R - 8, TUBE_D))
    pod = pod.cut(cyls([(MOTOR_R, 0)], 2 * POD_CAVITY_R, -50, 50 + h - POD_TOP_T))
    holes = [(MOTOR_R + dx, dy) for dx, dy in
             ((-MOTOR_HOLES[0] / 2, 0), (MOTOR_HOLES[0] / 2, 0),
              (0, -MOTOR_HOLES[1] / 2), (0, MOTOR_HOLES[1] / 2))]
    pod = pod.cut(cyls(holes, M3_CLEAR, 0, 50)).cut(cyls([(MOTOR_R, 0)], MOTOR_SHAFT_D, 0, 50))
    # Прорезь под провода мотора со стороны корпуса
    pod = pod.cut(zbox(MOTOR_R - POD_R - 3, MOTOR_R - 9, -4, 4, h - 6, h + 1))
    pts = polar_pts((MOTOR_R, 0), POD_SCREW_R, (45, 135, 225, 315)) + SLEEVE_BOLTS
    pod = pod.cut(cyls(pts, INSERT_D, z0 - 1, INSERT_H + 2)).cut(cyls(pts, M3_CLEAR, z0, 9))
    return pod.cut(cyls([(SLEEVE_PIN_X, 0)], M3_CLEAR, -50, 60))


def make_motor_leg():
    """Низ гондолы: нижняя половина рукава и опора. Печатать разъёмом вниз."""
    leg = nacelle(-60, TUBE_Z - SPLIT_GAP)
    spec = (MOTOR_R, LEG_R, LEG_FLANGE_Z + 2.0, LEG_FOOT_R, GROUND_Z, LEG_RAKE)
    leg = leg.union(soften(octagon(*spec), 1.5))
    leg = leg.cut(octagon(*spec, inset=LEG_WALL).intersect(slab(GROUND_Z + 6, LEG_FLANGE_Z - 2)))
    leg = leg.cut(bar(0, MOTOR_R - 8, TUBE_D))
    leg = leg.cut(cyls([(MOTOR_R, 0)], 2 * POD_CAVITY_R, -19.0, 50))
    leg, pod = nacelle_holes(leg)
    return leg.cut(cyls(pod + SLEEVE_BOLTS, M3_HEAD_D, -60, 60 - 18.0))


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
    """Влезает ли деталь на стол: плашмя с поворотом или стоя на торце."""
    v = np.array([q.toTuple() for q in shape.val().tessellate(0.5, 0.5)[0]])
    size = v.max(0) - v.min(0)
    ok = False
    for up in range(3):
        flat = np.delete(v, up, 1)
        for deg in range(0, 90, 5):
            a = math.radians(deg)
            q = flat @ np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
            w = q.max(0) - q.min(0)
            ok |= bool(w[0] <= BED_X - 3 and w[1] <= BED_Y - 3 and size[up] <= BED_Z)
    print(f"{name:14s} {size[0]:6.1f} x {size[1]:6.1f} x {size[2]:5.1f} мм  "
          f"{'OK' if ok else 'НЕ ВЛЕЗАЕТ НА СТОЛ'}")
    return ok


def weld(mesh, dist=0.004):
    """Склеивает почти совпадающие вершины (их даёт сетка в углах скруглений)."""
    pairs = cKDTree(mesh.vertices).query_pairs(dist, output_type="ndarray")
    n = len(mesh.vertices)
    graph = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(n, n))
    label = connected_components(graph, directed=False)[1]
    first = np.unique(label, return_index=True)[1]
    f = label[mesh.faces]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0])]
    return trimesh.Trimesh(mesh.vertices[first], f, process=False)


def export_stl(shape, path):
    """Пишет STL и проверяет: сетка закрыта, объём как у CAD-тела. Иначе — другая точность."""
    volume = shape.val().Volume()
    for tol, ang in ((0.04, 0.15), (0.03, 0.12), (0.02, 0.1), (0.05, 0.2), (0.01, 0.08)):
        shape.val().copy(mesh=False).exportStl(str(path), tolerance=tol, angularTolerance=ang)
        weld(trimesh.load(str(path))).export(str(path))
        mesh = trimesh.load(str(path))        # проверяем то, что лежит в файле
        if mesh.is_watertight and abs(mesh.volume / volume - 1) < 0.01:
            return True
    return False


def ghost_box(size, center_xy, z0):
    return (cq.Workplane("XY").box(*size, centered=(True, True, False))
            .translate((*center_xy, z0)))


def cable(points, d, t0=(-1, 0, 0), t1=(1, 0, 0)):
    """Кабель по сплайну. Возвращает тело и длину."""
    path = cq.Workplane("XY").spline([cq.Vector(*q) for q in points],
                                     tangents=[cq.Vector(*t0), cq.Vector(*t1)])
    prof = cq.Workplane(cq.Plane(origin=points[0], normal=t0)).circle(d / 2)
    return prof.sweep(path), path.val().Length()


def video_line():
    """Макеты видеотракта и силовой линии; возвращает и длину кабеля Type-C."""
    def side(x0, x1, w, h, y, z):
        return zbox(x0, x1, y - w / 2, y + w / 2, z - h / 2, z + h / 2)

    x = GIMBAL_X - GIMBAL_BASE[0] / 2
    g = {}
    for name, (ln, w, h) in (("hdmi_adapter", HDMI_ADAPTER), ("hdmi_mm", HDMI_MM), ("capture", CAPTURE),
                             ("capture_tail", (CAPTURE_TAIL, 11.0, 9.0))):
        g[name] = side(x - ln, x, w, h, HDMI_Y, HDMI_Z)
        x -= ln
    xo, zo = OPI_POS[0] - OPI[1] / 2 - OPI_PORT, DECK_T + OPI_STANDOFF_H + OPI[2] + 1.45
    xt = xo - USBC_PLUG[0]
    g["usbc_plug"] = side(xt, xo, USBC_PLUG[1], USBC_PLUG[2], USBC_Y, zo)
    xb = xt - 13.0
    g["usbc_cable"], length = cable([(x, HDMI_Y, HDMI_Z), (xb, USBC_Y * 0.6, (HDMI_Z + zo) / 2), (xt, USBC_Y, zo)],
                                    USBC_CABLE_D)
    ax, ay, az = AS60_C
    g["as60"] = side(ax - AS60_BOARD / 2, ax + AS60_BOARD / 2, AS60[1], AS60[2], ay, az).union(
        side(ax - AS60[0] / 2, ax + AS60[0] / 2, 16.0, 8.5, ay, az))
    g["xt60_battery"] = side(ax - AS60[0] / 2 - 17, ax - AS60[0] / 2, 16.0, 8.5, ay, az)
    g["xt60_main"] = side(ax + AS60[0] / 2, ax + AS60[0] / 2 + 17, 16.0, 8.5, ay, az)
    # Power module в разрыве силовой линии; дальше провод вверх через вырез к выступу платы питания
    xs, ys = CABLE_SLOTS[1]
    px, py, pz = *PM_POS, PM_TOP - PM[2] / 2
    g["pm_in"], ln_in = cable([(ax + AS60[0] / 2 + 17, ay, az), (px - PM[0] / 2, py, pz)], 6.0, (1, 0, 0))
    g["power_main"], ln_out = cable([(px + PM[0] / 2, py, pz), (30, -9.0, -17), (42, -5.3, -17), (xs - 0.5, -9, -8),
                                     (xs + 0.5, -9, 6)], 6.0, (1, 0, 0), (0.2, 0, 1))
    return g, length, (ln_in, ln_out)


def placed_parts(parts):
    """Все детали на своих местах: [(имя, тело, группа цвета)]."""
    out = [(n, parts[n], g) for n, g in (("deck", "light"), ("canopy_front", "body"),
           ("canopy_rear", "body"), ("lower_shell", "dark"), ("tail_cap", "dark"), ("chin", "body"),
           ("hub", "light"), ("rack", "light"), ("rx_shelf", "light"))]
    tube_part = make_tube()
    for i, a in enumerate(ARM_ANGLES):
        out += [(f"{n}_{i}", place_on_arm(q, a), g) for n, q, g in (
            ("tube", tube_part, "arm"), ("tube_clamp", parts["tube_clamp"], "light"),
            ("motor_top", parts["motor_top"], "body"), ("motor_leg", parts["motor_leg"], "dark"))]
    out.append(("flow_bracket", place_on_arm(parts["flow_bracket"], ARM_ANGLES[2]), "dark"))
    return out


def ghost_pixhawk(z):
    """Корпус Pixhawk: прямоугольник с талией, фаска сверху."""
    (ln, w, h), (x, y) = PIXHAWK, PIXHAWK_POS
    a, b, q = ln / 2, w / 2, w / 2 - 2.0
    pts = [(-a, -b), (-26.5, -b), (-20.5, -q), (20.5, -q), (26.5, -b), (a, -b)]
    pts += [(px, -py) for px, py in reversed(pts)]
    return (cq.Workplane("XY").workplane(offset=z).polyline(pts).close().extrude(h)
            .faces(">Z").chamfer(1.9).translate((x, y, 0)))


def ghost_orange_pi(z):
    """Orange Pi Zero 3W: плата, порты назад, гребёнка вперёд, радиатор высотой OPI_TOP_H."""
    x0, t = OPI_POS[0] - OPI[1] / 2, z + OPI[2]
    b = zbox(x0, x0 + OPI[1], -OPI[0] / 2, OPI[0] / 2, z, t)
    for y, w, h in ((USBC_Y, 9.0, 2.9), (-21.5, 9.0, 2.9), (20.1, 11.4, 3.3)):     # данные, питание, mini HDMI
        b = b.union(zbox(x0 - OPI_PORT, x0 + 7, y - w / 2, y + w / 2, t - 0.1, t + h))
    b = b.union(zbox(x0 + 24.2, x0 + 31.4, -25.4, 25.4, t - 0.1, t + 8.9))         # гребёнка GPIO
    b = b.union(zbox(x0 + 5, x0 + 20, -1.8, 13.3, t - 0.1, t + OPI_TOP_H))         # процессор с радиатором
    for v0, v1, u0, u1 in ((21.0, 32.5, 7.8, 19.8), (-32.8, -26.3, 7.1, 21.2),     # снизу: карта памяти, шлейфы
                           (-9.7, 4.4, 25.7, 32.2), (5.9, 20.0, 25.7, 32.2)):
        b = b.union(zbox(x0 + u0, x0 + u1, v0, v1, z - 2.1, z + 0.1))
    return b


def ghost_pdb(z):
    """Matek FCHUB-12S V2: плата с выступом назад и детали между отверстиями."""
    x, y = PDB_POS
    b = ghost_box((*PDB, 1.6), PDB_POS, z).edges("|Z").fillet(PDB_R)
    b = b.union(zbox(x - PDB[0] / 2 - PDB_TAB[0], x, y - PDB_TAB[1] / 2, y + PDB_TAB[1] / 2, z, z + 1.6))
    return (b.union(ghost_box((38.0, 20.0, 6.0), PDB_POS, z)).union(ghost_box((22.0, 46.0, 6.0), PDB_POS, z))
            .cut(cyls(square_pts(PDB_POS, PDB_HOLES, PDB_HOLES), 3.0, z - 1, 10)))


def ghost_parts():
    """Макеты компонентов."""
    top = DECK_T
    stack = top + PIXHAWK_STACK_H - PIXHAWK[2]
    g = {
        "pixhawk": ghost_pixhawk(stack),
        "damper": ghost_box((*DAMPER_PLATE[:2], stack - top - DAMPER_BOSS_H), PIXHAWK_POS,
                            top + DAMPER_BOSS_H),
        "orange_pi": ghost_orange_pi(top + OPI_STANDOFF_H),
        "receiver": ghost_box((RX[1], RX[0], RX[2]), RX_POS,
                              top + PDB_STANDOFF_H + 1.7 + RX_LEG_H + RX_SHELF_T),
        "pdb": ghost_pdb(top + PDB_STANDOFF_H),
        "power_module": ghost_box(PM, PM_POS, PM_TOP - PM[2]),
        "battery": ghost_box(BATTERY, (BATT_FRONT - BATTERY[0] / 2, 0), BATT_Z0),
        "gimbal": ghost_box(GIMBAL_BASE, (GIMBAL_X, 0), -GIMBAL_SPACER - GIMBAL_BASE[2]).union(
            cyls([(GIMBAL_X, 0)], GIMBAL[0], -GIMBAL_SPACER - GIMBAL[2], GIMBAL[2] - GIMBAL_BASE[2] - 6))
        .union(cyls([(GIMBAL_X, 0)], 30, -GIMBAL_SPACER - GIMBAL_BASE[2] - 7, 8)),
    }
    g.update(video_line()[0])
    zb = -RACK_T - LM2596_BOSS_H
    g["lm2596"] = ghost_box((*LM2596[:2], 1.6), LM2596_POS, zb - 1.6).union(
        ghost_box((LM2596[0], 10.0, LM2596[2] - 1.5), LM2596_POS, zb - LM2596[2])).cut(cyls(lm2596_holes(), 3.0, zb - 20, 30))
    for i, a in enumerate(ARM_ANGLES):
        g[f"motor_{i}"] = cyls([MOTOR_XY[i]], MOTOR_D, POD_H, MOTOR_H)
        g[f"prop_{i}"] = cyls([MOTOR_XY[i]], PROP_D, POD_H + MOTOR_H + PROP_HUB_H, 2)
        g[f"esc_{i}"] = ghost_box((ESC[0], ESC[2], ESC[1]),
                                  (ESC_X[i % 2], ESC_Y * (1 if i < 2 else -1)), ESC_TOP - ESC[1])
    return g


COLORS = {"body": (0.3, 0.32, 0.35), "arm": (0.12, 0.12, 0.13),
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
    parts["chin"] = make_chin()
    parts["rack"] = make_rack()
    parts["rx_shelf"] = make_rx_shelf()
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
    need = video_line()[1]
    print(f"Кабель Type-C: нужно {need:.0f} мм, есть {USBC_CABLE_L:.0f} мм")
    ok &= need <= USBC_CABLE_L
    b = hull().val().BoundingBox()
    print(f"Корпус без плеч: {b.xlen:.0f} x {b.ylen:.0f} x {b.zlen:.0f} мм, земля z = {GROUND_Z:.0f}")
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
