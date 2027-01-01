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
    "rack": ("Подвес захвата, AS60 и LM2596", "Рама", WHITE, None),
    "rx_shelf": ("Полка приёмника", "Рама", WHITE, None),
    "hub": ("Крестовина", "Рама", WHITE, None),
    "tube_clamp": ("Хомут трубки", "Лучи", WHITE, ANGLES),
    "tube": ("Трубка карбон (покупная)", "Лучи", (0.05, 0.05, 0.06), ANGLES),
    "motor_top": ("Мотогондола верх", "Лучи", DARK, ANGLES),
    "motor_leg": ("Опора", "Лучи", BLACK, ANGLES),
    "flow_bracket": ("Кронштейн MTF-02P", "Лучи", BLACK, (225,)),
}
REF_NAMES = {"battery": "Батарея", "pixhawk": "Pixhawk", "damper": "Виброразвязка", "orange_pi": "Orange Pi",
             "receiver": "Приёмник", "pdb": "PDB", "power_module": "Power module", "gimbal": "Гимбал",
             "esc": "ESC", "hdmi_adapter": "Адаптер micro-HDMI", "hdmi_mm": "HDMI папа-папа",
             "capture": "Видеозахват", "as60": "Антиискровой AS60", "lm2596": "LM2596 камеры", "xt60_battery": "XT60 батареи",
             "xt60_main": "XT60 к power module", "pm_in": "Провод к power module", "power_main": "Провод к PDB",
             "capture_tail": "Видеозахват, хвостик", "usbc_plug": "Вилка Type-C", "usbc_cable": "Кабель Type-C",
              "motor": "Мотор", "prop": "Диск винта"}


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
    return f"{REF_NAMES[base]} {int(i) + 1}" if i.isdigit() else REF_NAMES.get(name, name)


def add_part(doc, groups, name, shape):
    label, group, color, arms = PARTS[name]
    src = doc.addObject("Part::Feature", f"src_{name}")
    src.Label = f"{label} (исходник)"
    src.Shape = shape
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


def add_ref(doc, groups, name, shape):
    ob = doc.addObject("Part::Feature", f"ref_{name}")
    ob.Label = ref_label(name)
    ob.Shape = shape
    groups["Макеты"].addObject(ob)
    video = name.startswith(("hdmi", "capture", "usbc"))
    paint(ob, (0.9, 0.35, 0.1) if video else (0.2, 0.5, 0.9), 85 if name.startswith("prop") else 40)


def create(shapes, refs):
    doc = App.newDocument("drone")
    groups = {}
    for g in ("Корпус", "Рама", "Лучи", "Макеты", "Исходники"):
        groups[g] = doc.addObject("App::DocumentObjectGroup", "Group")
        groups[g].Label = g
    for name in PARTS:
        add_part(doc, groups, name, shapes[name])
    for name, shape in refs.items():
        add_ref(doc, groups, name, shape)
    doc.recompute()
    return doc


def update(doc, shapes, refs):
    """Новые формы из скрипта подставляются под уже сделанные правки."""
    groups = {g.Label: g for g in doc.Objects if g.TypeId == "App::DocumentObjectGroup"}
    for name, s in shapes.items():
        src = doc.getObject(f"src_{name}")
        if src:
            src.Shape = s
        else:                       # детали, которых раньше не было
            add_part(doc, groups, name, s)
    for name, s in refs.items():
        ob = doc.getObject(f"ref_{name}")
        if ob:
            ob.Shape = s
        else:
            add_ref(doc, groups, name, s)
    # Детали, которых в скрипте больше нет: убрать, если пользователь их не правил
    for ob in [o for o in doc.Objects if o.Name.startswith(("src_", "ref_"))]:
        kind, name = ob.Name.split("_", 1)
        if name in (shapes if kind == "src" else refs):
            continue
        body = doc.getObject(f"body_{name}") if kind == "src" else None
        if body and len([f for f in body.Group if f.TypeId != "PartDesign::FeatureBase"]):
            print("ДЕТАЛИ БОЛЬШЕ НЕТ В СКРИПТЕ, но в ней есть правки, оставлена:", body.Label)
            continue
        if body:
            body.removeObjectsFromDocument()
            doc.removeObject(body.Name)
        doc.removeObject(ob.Name)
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
