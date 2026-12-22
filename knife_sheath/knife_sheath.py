"""Ножны для ножа (параметрическая модель, CadQuery).

Запуск:  python knife_sheath/knife_sheath.py
Результат: knife_sheath/out/*.stl, *.step

Сечение ножен — овал (две полуокружности + плоские стороны), внутри
прямоугольный канал под клинок. Вместо петли — канавки между двумя
буртиками: вокруг них наматывается верёвка или проволока.

Печать: стоя, устьем вверх, PETG, без поддержек (лучше с каймой/brim).
"""
from pathlib import Path

import cadquery as cq

# ---------------- Клинок (замеры) ----------------
BLADE_W = 18.0        # ширина щели по ширине клинка, мм (клинок чуть уже — запас уже внутри)
BLADE_L = 95.0        # длина клинка, мм
BLADE_T = 2.0         # толщина клинка (обух), мм

# ---------------- Канал под клинок ----------------
SLOT_T = 2.5          # толщина щели (2.0 — слишком туго, держит фиксатор ниже)
SLOT_W_GAP = 0.0      # доп. зазор по ширине на сторону (запас уже учтён в BLADE_W)
SLOT_EXTRA_L = 3.0    # запас по длине (кончик не упирается в дно)
MOUTH_CHAMFER = 0.6   # фаска по краю входа
MOUTH_STEP = 1.0      # уступ на входе: на сколько вход шире щели на сторону, мм
MOUTH_DEPTH = 4.0     # глубина широкой части входа, мм (дальше скос 45° к щели)
MOUTH_COLLAR = 1.5    # утолщение корпуса у входа, чтобы стенка не стала тонкой

# ---------------- Корпус ----------------
WALL = 2.5            # стенка по бокам (по ширине клинка)
FACE_WALL = 2.5       # стенка по плоским сторонам (по толщине клинка)
BOTTOM = 3.0          # толщина дна
DRAIN_D = 2.0         # дренажное отверстие в дне (0 — без него)

# ---------------- Канавки под верёвку/проволоку ----------------
GROOVE_POS = [15.0, 70.0]  # расстояние от устья до центра канавки, мм
GROOVE_W = 4.0             # ширина канавки (под верёвку ~3 мм)
RIB_W = 2.0                # ширина буртика по краям канавки
RIB_H = 1.5                # высота буртика над корпусом

# ---------------- Фиксатор клинка ----------------
# Полоска на одной плоской стенке щели: в этом месте щель сужается до SLOT_T - CLIP_H.
CLIP_W = 2.0          # ширина полоски (поперёк клинка), мм
CLIP_L = 5.0          # длина вдоль клинка, мм (вместе со скосами)
CLIP_H = 0.5          # высота полоски, мм (насколько поджимает)
CLIP_RAMP = 1.5       # длина скосов на концах, чтобы клинок не цеплялся
CLIP_POS = 10.0       # от устья до центра полоски, мм
CLIP_X = 0.0          # смещение поперёк щели от центра, мм

# ---------------- Тестовый срез с фиксатором ----------------
TEST_H = CLIP_POS + CLIP_L / 2 + 3.0

OUT = Path(__file__).resolve().parent / "out"

# ---------------- Производные ----------------
SLOT_W = BLADE_W + 2 * SLOT_W_GAP
SLOT_L = BLADE_L + SLOT_EXTRA_L


def outer_dims(slot_t):
    width = SLOT_W + 2 * WALL
    thick = slot_t + 2 * FACE_WALL
    return width, thick


def stadium(width, thick, height, offset=0.0):
    """Овал: прямоугольник с полукруглыми торцами, вытянутый по Z."""
    return cq.Workplane("XY").slot2D(width + 2 * offset, thick + 2 * offset).extrude(height)


def slot_cut(slot_t, z0, height):
    return (cq.Workplane("XY").workplane(offset=z0)
            .rect(SLOT_W, slot_t).extrude(height))


def clip(slot_t, zc):
    """Полоска-фиксатор: трапеция в сечении YZ, выдавленная по X на CLIP_W."""
    y0 = slot_t / 2 + 0.3          # заходит в стенку, чтобы слиться с ней
    y1 = slot_t / 2 - CLIP_H
    pts = [(y0, zc - CLIP_L / 2), (slot_t / 2, zc - CLIP_L / 2),
           (y1, zc - CLIP_L / 2 + CLIP_RAMP), (y1, zc + CLIP_L / 2 - CLIP_RAMP),
           (slot_t / 2, zc + CLIP_L / 2), (y0, zc + CLIP_L / 2)]
    return (cq.Workplane("YZ").workplane(offset=CLIP_X - CLIP_W / 2)
            .polyline(pts).close().extrude(CLIP_W))


def collar(width, thick, top):
    """Утолщение корпуса у входа под уступ."""
    hc = MOUTH_DEPTH + MOUTH_STEP + 2.0
    c = stadium(width, thick, hc, offset=MOUTH_COLLAR).translate((0, 0, top - hc))
    c = c.faces(">Z").edges().fillet(0.8)
    return c.faces("<Z").chamfer(MOUTH_COLLAR * 0.9)


def mouth_cut(body, slot_t, top):
    """Вход: широкая часть (уступ) глубиной MOUTH_DEPTH, скос 45° к щели, фаска по краю."""
    w2, t2 = SLOT_W + 2 * MOUTH_STEP, slot_t + 2 * MOUTH_STEP
    z_pocket = top - MOUTH_DEPTH
    pocket = cq.Workplane("XY").workplane(offset=z_pocket).rect(w2, t2).extrude(MOUTH_DEPTH + 1)
    ramp = (cq.Workplane("XY").workplane(offset=z_pocket - MOUTH_STEP)
            .rect(SLOT_W, slot_t).workplane(offset=MOUTH_STEP + 0.01).rect(w2, t2).loft())
    edge = (cq.Workplane("XY").workplane(offset=top - MOUTH_CHAMFER)
            .rect(w2, t2).workplane(offset=MOUTH_CHAMFER + 0.01)
            .rect(w2 + 2 * MOUTH_CHAMFER, t2 + 2 * MOUTH_CHAMFER).loft())
    return body.cut(pocket).cut(ramp).cut(edge)


def sheath(slot_t=SLOT_T):
    width, thick = outer_dims(slot_t)
    h = BOTTOM + SLOT_L
    body = stadium(width, thick, h)
    body = body.faces("<Z").edges().fillet(min(thick / 2 - 0.3, 3.0))

    for pos in GROOVE_POS:
        zc = h - pos
        for z in (zc - GROOVE_W / 2 - RIB_W, zc + GROOVE_W / 2):
            rib = stadium(width, thick, RIB_W, offset=RIB_H).translate((0, 0, z))
            rib = rib.edges().fillet(0.6)
            body = body.union(rib)

    body = body.union(collar(width, thick, h))
    body = body.cut(slot_cut(slot_t, BOTTOM, SLOT_L + 1))
    body = mouth_cut(body, slot_t, h)
    body = body.union(clip(slot_t, h - CLIP_POS))
    if DRAIN_D > 0:
        body = body.cut(cq.Workplane("XY").circle(DRAIN_D / 2).extrude(BOTTOM + 1).translate((0, 0, -0.5)))
    return body


def test_slice(slot_t=SLOT_T):
    """Верх ножен высотой TEST_H с фиксатором — проверить, как держит."""
    width, thick = outer_dims(slot_t)
    ring = stadium(width, thick, TEST_H).union(collar(width, thick, TEST_H)).cut(slot_cut(slot_t, -1, TEST_H + 2))
    ring = mouth_cut(ring, slot_t, TEST_H)
    return ring.union(clip(slot_t, TEST_H - CLIP_POS))


def export(shape, name):
    OUT.mkdir(exist_ok=True)
    cq.exporters.export(shape, str(OUT / f"{name}.stl"), tolerance=0.02, angularTolerance=0.1)
    cq.exporters.export(shape, str(OUT / f"{name}.step"))
    bb = shape.val().BoundingBox()
    print(f"{name:22s} {bb.xlen:6.1f} x {bb.ylen:5.1f} x {bb.zlen:6.1f} мм")


if __name__ == "__main__":
    export(sheath(), "sheath")
    export(test_slice(), "test_clip")
