"""Просмотрщик: пишет viewer/parts.json (сетки деталей и порядок разбора) для viewer/index.html.

Запуск из корня: python viewer/build.py. Просмотр: python -m http.server -d viewer
"""
import base64
import json
import sys
from pathlib import Path

import cadquery as cq
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import drone_frame as d  # noqa: E402

BODY, DARK, LIGHT, TUBE = "#555b62", "#2b2e31", "#f4f3ee", "#1c1d1f"
ELEC, VIDEO, POWER, METAL, BATT = "#3a83c6", "#ee6a24", "#e6b422", "#9ba1a6", "#2457a6"
# имя: (название, группа, цвет, шаг разбора, сдвиг мм, по лучу от центра мм)
INFO = {
    "canopy_front": ("Обтекатель передний", "Корпус", BODY, 1, (60, 0, 230), 0),
    "canopy_rear": ("Обтекатель задний", "Корпус", BODY, 1, (-60, 0, 230), 0),
    "tail_cap": ("Хвостовой люк", "Корпус", DARK, 2, (-330, 0, -40), 0),
    "battery": ("Батарея (отсек под 6S)", "Электроника", BATT, 2, (-215, 0, -20), 0),
    "lower_shell": ("Нижний корпус", "Корпус", DARK, 3, (0, 0, -270), 0),
    "esc": ("ESC Emax 40A", "Электроника", POWER, 3, (0, 0, -185), 0),
    "gimbal": ("Камера SIYI A8 Mini", "Электроника", METAL, 4, (110, 0, -200), 0),
    "chin": ("Рамка камеры", "Корпус", BODY, 4, (90, 0, -90), 0),
    "receiver": ("Приёмник FlySky", "Электроника", ELEC, 5, (70, 0, 150), 0),
    "rx_shelf": ("Полка приёмника", "Рама", LIGHT, 5, (70, 0, 115), 0),
    "pdb": ("Плата питания Matek FCHUB-12S V2", "Электроника", POWER, 5, (70, 0, 80), 0),
    "power_module": ("Power module Pixhawk (комплектный)", "Электроника", "#1f9d55", 6, (10, -55, -90), 0),
    "pixhawk": ("Pixhawk", "Электроника", ELEC, 5, (0, 0, 120), 0),
    "damper": ("Виброразвязка Pixhawk", "Электроника", TUBE, 5, (0, 0, 80), 0),
    "orange_pi": ("Orange Pi Zero 3W", "Электроника", ELEC, 5, (-45, 0, 95), 0),
    "usbc_plug": ("Вилка Type-C", "Видео", VIDEO, 6, (-20, 0, -105), 0),
    "usbc_cable": ("Кабель Type-C захвата", "Видео", VIDEO, 6, (-20, 0, -105), 0),
    "capture": ("Видеозахват HDMI", "Видео", VIDEO, 6, (-20, 0, -105), 0),
    "capture_tail": ("Видеозахват HDMI, хвостик", "Видео", VIDEO, 6, (-20, 0, -105), 0),
    "hdmi_mm": ("HDMI папа-папа", "Видео", "#c94f12", 6, (0, 0, -105), 0),
    "hdmi_adapter": ("Адаптер micro-HDMI", "Видео", VIDEO, 6, (20, 0, -105), 0),
    "as60": ("Антиискровой AS60", "Электроника", POWER, 6, (-25, -55, -90), 0),
    "xt60_battery": ("Разъём XT60 батареи", "Электроника", POWER, 6, (-40, -55, -90), 0),
    "xt60_main": ("Разъём XT60 к power module", "Электроника", POWER, 6, (-10, -55, -90), 0),
    "pm_in": ("Провод к power module", "Электроника", "#b3261e", 6, (-5, -55, -90), 0),
    "power_main": ("Провод от power module к PDB", "Электроника", "#b3261e", 6, (-10, -55, -90), 0),
    "lm2596": ("LM2596, питание камеры", "Электроника", ELEC, 6, (-25, 55, -90), 0),
    "rack": ("Подвес захвата, AS60 и LM2596", "Рама", LIGHT, 6, (-30, 0, -55), 0),
    "prop": ("Винт 1045", "Лучи", DARK, 7, (0, 0, 75), 110),
    "motor": ("Мотор 2212", "Лучи", METAL, 7, (0, 0, 45), 110),
    "motor_top": ("Мотогондола, верх", "Лучи", BODY, 7, (0, 0, 15), 110),
    "motor_leg": ("Опора", "Лучи", DARK, 7, (0, 0, -40), 110),
    "tube": ("Карбоновая трубка 16 × 14", "Лучи", TUBE, 7, (0, 0, 0), 55),
    "flow_bracket": ("Кронштейн датчика потока", "Лучи", DARK, 7, (0, 0, -35), 55),
    "tube_clamp": ("Хомут трубки", "Рама", LIGHT, 7, (0, 0, -32), 10),
    "hub": ("Крестовина", "Рама", LIGHT, 7, (0, 0, -18), 0),
    "deck": ("Палуба", "Рама", LIGHT, 7, (0, 0, 18), 0),
}


def camera():
    """Упрощённый A8 Mini: по фото на сетке, только для вида."""
    gx, gz = d.GIMBAL_X, -d.GIMBAL_SPACER
    bx, by, bh = d.GIMBAL_BASE
    m = d.zbox(gx - 24, gx + 24, -30, 30, gz - 1.5, gz).edges("|Z").fillet(8)
    m = m.union(d.zbox(gx - 24, gx + 24, -30, 30, gz - 11.5, gz - 10).edges("|Z").fillet(8))
    m = m.union(d.cyls([(gx + a, b) for a in (-16, 16) for b in (-25, 25)], 9, gz - 11, 10))
    m = m.union(d.zbox(gx - 23, gx + 23, -22, 22, gz - bh, gz - 11).edges("|Z").chamfer(5))
    m = m.union(d.cyls([(gx, 0)], 30, gz - bh - 5, 6)).union(d.cyls([(gx, 0)], 24, gz - bh - 13, 9))
    zc = gz - 62
    m = m.union(d.zbox(gx - 30, gx, -8, 8, gz - bh - 13, gz - bh - 6))
    m = m.union(d.zbox(gx - 32, gx - 25, -8, 8, zc - 5, gz - bh - 6))
    m = m.union(cq.Workplane("YZ").workplane(offset=gx - 33).center(0, zc).circle(12).extrude(9))
    m = m.union(d.zbox(gx - 26, gx - 20, -27, 27, zc - 6, zc + 6))
    for s in (-1, 1):
        m = m.union(d.zbox(gx - 26, gx + 4, *sorted((s * 22, s * 27)), zc - 6, zc + 6))
        m = m.union(d.ycyl(gx + 3, s * 18, s * 27.5, zc, 22))
    m = m.union(d.zbox(gx - 13, gx + 21, -18, 18, zc - 16, zc + 16).edges().fillet(4))
    return m.union(cq.Workplane("YZ").workplane(offset=gx + 20).center(0, zc).circle(10).extrude(3))


def propeller():
    z = d.POD_H + d.MOTOR_H + d.PROP_HUB_H
    blade = (cq.Workplane("XY").moveTo(-8, 0).spline([(-60, 13), (-d.PROP_D / 2, 3)], includeCurrent=True)
             .lineTo(-d.PROP_D / 2, -3).spline([(-60, -10), (-8, 0)], includeCurrent=True).close().extrude(1.6))
    p = blade.union(blade.rotate((0, 0, 0), (0, 0, 1), 180)).union(d.cyls([(0, 0)], 18, -5, 9))
    return p.rotate((0, 0, 0), (0, 0, 1), 60).translate((d.MOTOR_R, 0, z))


def mesh(shape):
    s = cq.Compound.makeCompound(shape.solids().vals()).copy(mesh=False)
    v, f = s.tessellate(0.12, 0.35)
    p = np.array([q.toTuple() for q in v])
    b64 = base64.b64encode
    return {"p": b64(np.round(p * 100).astype("<i2").tobytes()).decode(),
            "i": b64(np.array(f, "<u4").tobytes()).decode()}, len(f)


def main():
    parts, ghosts = d.make_parts(), d.ghost_parts()
    shapes = dict(parts, tube=d.make_tube(), gimbal=camera(), prop=propeller(),
                  motor=d.cyls([(d.MOTOR_R, 0)], d.MOTOR_D, d.POD_H, d.MOTOR_H).edges("|Z or >Z").chamfer(2))
    out, tris = [], 0
    for name, (label, group, color, step, move, radial) in INFO.items():
        if name in ("tube", "tube_clamp", "motor", "motor_top", "motor_leg", "prop"):
            items = [(shapes[name], list(d.ARM_ANGLES))]
        elif name == "flow_bracket":
            items = [(shapes[name], [d.ARM_ANGLES[2]])]
        elif name == "esc":
            items = [(ghosts[f"esc_{i}"], [0]) for i in range(4)]
        else:
            items = [(shapes.get(name, ghosts.get(name)), [0])]
        for shape, angles in items:
            m, n = mesh(shape)
            tris += n * len(angles)
            out.append(dict(m, id=name, name=label, group=group, color=color, step=step, move=move,
                            radial=radial, angles=angles, printed=name in parts))
    missing = set(parts) - set(INFO)
    assert not missing, f"нет в просмотрщике: {missing}"
    target = Path(__file__).with_name("parts.json")
    target.write_text(json.dumps(out, ensure_ascii=False, separators=(",", ":")), encoding="utf-8")
    print(f"{len(out)} деталей, {tris} треугольников, {target.stat().st_size / 1e6:.1f} МБ")


if __name__ == "__main__":
    main()
