"""Файл FreeCAD из готовых STEP (папка out/).

Запуск внутри FreeCAD (с окном, иначе не сохранятся цвета):  freecad freecad_build.py
Файла freecad/drone.FCStd нет — создаёт новый. Файл есть — меняет только исходные формы
в группе «Исходники», правки в телах остаются.

Устройство файла:
  Корпус, Рама, Лучи — тела PartDesign, их и правят.
  Повторы на лучах 2–4 — ссылки: меняется тело на луче 1, меняются все.
  Макеты — электроника и винты, не печатать.
"""

import os
import sys
import traceback
from pathlib import Path

import FreeCAD as App
import Import
import Part

ROOT = Path(os.environ.get("DRONE_ROOT", Path(__file__).resolve().parent))
OUT = ROOT / "out"
TARGET = Path(os.environ.get("DRONE_FCSTD", ROOT / "freecad" / "drone.FCStd"))
ANGLES = (45, 135, 225, 315)
DARK, BLACK, WHITE = (0.30, 0.32, 0.35), (0.09, 0.09, 0.10), (0.85, 0.85, 0.85)

# имя файла: (название, группа, цвет, на каких лучах стоит)
PARTS = {
    "canopy_front": ("Обтекатель передний", "Корпус", DARK, None),
    "canopy_rear": ("Обтекатель задний", "Корпус", DARK, None),
    "lower_shell": ("Нижний корпус", "Корпус", BLACK, None),
    "tail_cap": ("Хвостовой люк", "Корпус", BLACK, None),
    "chin": ("Рамка гимбала", "Корпус", DARK, None),
    "deck": ("Палуба", "Рама", WHITE, None),
    "hub": ("Крестовина", "Рама", WHITE, None),
    "tube_clamp": ("Хомут трубки", "Лучи", WHITE, ANGLES),
    "tube": ("Трубка карбон (покупная)", "Лучи", (0.05, 0.05, 0.06), ANGLES),
    "motor_top": ("Мотогондола верх", "Лучи", DARK, ANGLES),
    "motor_leg": ("Опора", "Лучи", BLACK, ANGLES),
    "flow_bracket": ("Кронштейн MTF-02P", "Лучи", BLACK, (225,)),
}
REF_NAMES = {"battery": "Батарея", "pixhawk": "Pixhawk", "damper": "Виброразвязка", "orange_pi": "Orange Pi",
             "receiver": "Приёмник", "pdb": "PDB", "power_module": "Power module", "gimbal": "Гимбал",
             "esc": "ESC", "motor": "Мотор", "prop": "Диск винта"}


def rot(angle):
    return App.Placement(App.Vector(), App.Rotation(App.Vector(0, 0, 1), angle))


def load_shapes():
    """Формы деталей из отдельных STEP, трубка и макеты — из сборки."""
    shapes = {}
    for name in PARTS:
        if name != "tube":
            shapes[name] = Part.read(str(OUT / f"{name}.step"))
    tmp = App.newDocument("tmp", hidden=True, temp=True)
    Import.insert(str(OUT / "assembly.step"), tmp.Name)
    refs = {}
    for ob in tmp.Objects:
        if ob.Label != "tube_0" and not ob.Label.startswith("ref_"):
            continue
        shape = Part.getShape(ob)
        if not shape.Solids or ob.Label in refs:
            continue
        if ob.Label == "tube_0":
            shape = shape.copy()
            shape.Placement = rot(-ANGLES[0]).multiply(shape.Placement)
            shapes["tube"] = Part.makeCompound([shape]).Solids[0]
        else:
            refs[ob.Label[4:]] = shape.copy()
    App.closeDocument(tmp.Name)
    for name, s in shapes.items():
        if len(s.Solids) != 1 or not s.isValid():
            raise RuntimeError(f"{name}: тел {len(s.Solids)}, корректность {s.isValid()}")
        shapes[name] = s.Solids[0]
    if "tube" not in shapes or len(refs) < 15:
        raise RuntimeError(f"сборка прочитана не полностью: {sorted(refs)}")
    return shapes, refs


def paint(ob, color, transparency=0):
    if App.GuiUp:
        ob.ViewObject.ShapeAppearance = (App.Material(DiffuseColor=color, Transparency=transparency / 100),)
        ob.ViewObject.Transparency = transparency


def ref_label(name):
    base, _, i = name.rpartition("_")
    return f"{REF_NAMES[base]} {int(i) + 1}" if i.isdigit() else REF_NAMES[name]


def create(shapes, refs):
    doc = App.newDocument("drone")
    groups = {}
    for g in ("Корпус", "Рама", "Лучи", "Макеты", "Исходники"):
        groups[g] = doc.addObject("App::DocumentObjectGroup", "Group")
        groups[g].Label = g
    for name, (label, group, color, arms) in PARTS.items():
        src = doc.addObject("Part::Feature", f"src_{name}")
        src.Label = f"{label} (исходник)"
        src.Shape = shapes[name]
        groups["Исходники"].addObject(src)
        body = doc.addObject("PartDesign::Body", f"body_{name}")
        body.Label = label
        body.BaseFeature = src
        groups[group].addObject(body)
        if arms:
            body.Placement = rot(arms[0])
            for i, a in enumerate(arms[1:], 2):
                ln = doc.addObject("App::Link", f"link_{name}_{i}")
                ln.LinkedObject = body
                ln.LinkTransform = False
                ln.Placement = rot(a)
                ln.Label = f"{label} — луч {i}"
                groups[group].addObject(ln)
        doc.recompute()
        paint(body, color)
        for ob in body.Group:
            paint(ob, color)
        src.Visibility = False
    for name, shape in refs.items():
        ob = doc.addObject("Part::Feature", f"ref_{name}")
        ob.Label = ref_label(name)
        ob.Shape = shape
        groups["Макеты"].addObject(ob)
        paint(ob, (0.2, 0.5, 0.9), 85 if name.startswith("prop") else 40)
    doc.recompute()
    return doc


def update(doc, shapes, refs):
    """Новые формы из скрипта подставляются под уже сделанные правки."""
    for name, s in shapes.items():
        doc.getObject(f"src_{name}").Shape = s
    for name, s in refs.items():
        ob = doc.getObject(f"ref_{name}")
        if ob:
            ob.Shape = s
    doc.recompute()
    bad = [ob.Label for ob in doc.Objects if not ob.isValid()]
    if bad:
        print("ПРАВКИ НЕ ПЕРЕСЧИТАЛИСЬ, поправить вручную:", ", ".join(bad))
    return doc


def main():
    shapes, refs = load_shapes()
    if TARGET.exists():
        doc = update(App.openDocument(str(TARGET)), shapes, refs)
    else:
        TARGET.parent.mkdir(exist_ok=True)
        doc = create(shapes, refs)
    if App.GuiUp:
        import FreeCADGui as Gui
        Gui.activeDocument().activeView().viewIsometric()
        Gui.SendMsgToActiveView("ViewFit")
    doc.saveAs(str(TARGET))
    print("Сохранено:", TARGET, "объектов", len(doc.Objects))


try:
    main()
except Exception:
    traceback.print_exc()
    if os.environ.get("DRONE_BATCH"):
        os._exit(1)
if os.environ.get("DRONE_BATCH"):      # запуск без человека: закрыть программу
    sys.stdout.flush()
    os._exit(0)
