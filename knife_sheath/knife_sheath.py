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
SLOT_T = 2.0          # толщина щели. Выбрать по тестовому срезу (2.0 / 2.5 / 3.0)
SLOT_W_GAP = 0.0      # доп. зазор по ширине на сторону (запас уже учтён в BLADE_W)
SLOT_EXTRA_L = 3.0    # запас по длине (кончик не упирается в дно)
MOUTH_CHAMFER = 1.0   # фаска на входе, чтобы клинок легко заходил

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

# ---------------- Тестовые срезы устья ----------------
TEST_H = 5.0
TEST_SLOTS = [2.0, 2.5, 3.0]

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

    body = body.cut(slot_cut(slot_t, BOTTOM, SLOT_L + 1))
    # фаска на входе
    mouth = (cq.Workplane("XY").workplane(offset=h - MOUTH_CHAMFER)
             .rect(SLOT_W, slot_t)
             .workplane(offset=MOUTH_CHAMFER + 0.01)
             .rect(SLOT_W + 2 * MOUTH_CHAMFER, slot_t + 2 * MOUTH_CHAMFER)
             .loft())
    body = body.cut(mouth)
    if DRAIN_D > 0:
        body = body.cut(cq.Workplane("XY").circle(DRAIN_D / 2).extrude(BOTTOM + 1).translate((0, 0, -0.5)))
    return body


def test_slice(slot_t, marks):
    """Срез устья высотой TEST_H. Метки-насечки на торце: 1 = первый вариант и т.д."""
    width, thick = outer_dims(slot_t)
    ring = stadium(width, thick, TEST_H).cut(slot_cut(slot_t, -1, TEST_H + 2))
    mouth = (cq.Workplane("XY").workplane(offset=TEST_H - MOUTH_CHAMFER)
             .rect(SLOT_W, slot_t)
             .workplane(offset=MOUTH_CHAMFER + 0.01)
             .rect(SLOT_W + 2 * MOUTH_CHAMFER, slot_t + 2 * MOUTH_CHAMFER)
             .loft())
    ring = ring.cut(mouth)
    for i in range(marks):
        x = -width / 2 + 4 + i * 2.5
        notch = cq.Workplane("XY").box(1.0, 1.2, TEST_H + 2).translate((x, thick / 2, TEST_H / 2))
        ring = ring.cut(notch)
    return ring


def export(shape, name):
    OUT.mkdir(exist_ok=True)
    cq.exporters.export(shape, str(OUT / f"{name}.stl"), tolerance=0.02, angularTolerance=0.1)
    cq.exporters.export(shape, str(OUT / f"{name}.step"))
    bb = shape.val().BoundingBox()
    print(f"{name:22s} {bb.xlen:6.1f} x {bb.ylen:5.1f} x {bb.zlen:6.1f} мм")


if __name__ == "__main__":
    export(sheath(), "sheath")
    for i, t in enumerate(TEST_SLOTS, 1):
        export(test_slice(t, i), f"test_slot_{t:.1f}mm")
