"""Сцена Blender: собранный дрон с материалами, файл .blend и картинки.

Нужен Python 3.13:  pip install -r requirements.txt bpy
Запуск:  python blender_scene.py [папка]     (по умолчанию blender/)
В .blend каждая деталь — отдельный объект, масштаб 1 единица = 1 мм.
Оранжевые полосы — цветная плёнка в канавках, «визор» на носу — чёрная.
"""

import math
import sys
from pathlib import Path

import bpy  # сначала bpy: он подключает bmesh и mathutils
import bmesh
from mathutils import Vector

import drone_frame as d

OUT = Path(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).parent / "blender").resolve()
SHOTS = {                      # имя: (положение камеры, точка взгляда, фокус)
    "front": ((760, -520, 260), (0, 0, -22), 58),
    "rear": ((-680, -560, 380), (0, 0, -22), 58),
    "side": ((0, -1050, 40), (0, 0, -10), 62),
    "top": ((1, 0, 1150), (0, 0, 0), 62),
}


def material(name, color, rough=0.3, metal=0.0, coat=0.0, alpha=1.0):
    m = bpy.data.materials.new(name)
    if not m.node_tree:
        m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*color, 1)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    b.inputs["Coat Weight"].default_value = coat
    b.inputs["Alpha"].default_value = alpha
    m.diffuse_color = (*color, alpha)
    return m


def mesh_object(name, shape, mat, collection, tol=0.08):
    verts, tris = shape.val().tessellate(tol, 0.12)
    me = bpy.data.meshes.new(name)
    me.from_pydata([v.toTuple() for v in verts], [], tris)
    bm = bmesh.new()
    bm.from_mesh(me)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-3)
    bm.to_mesh(me)
    bm.free()
    me.shade_smooth()
    me.set_sharp_from_angle(angle=math.radians(28))
    me.materials.append(mat)
    ob = bpy.data.objects.new(name, me)
    collection.objects.link(ob)
    return ob


def collection(name):
    c = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(c)
    return c


def build(parts):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    orange = (0.85, 0.13, 0.01)
    mats = {"body": material("Корпус", (0.075, 0.08, 0.088), 0.5),
            "arm": material("Карбон", (0.02, 0.02, 0.022), 0.3, coat=0.4),
            "light": material("Внутренние детали", (0.7, 0.7, 0.7), 0.4),
            "dark": material("Чёрный", (0.014, 0.015, 0.017), 0.5),
            "accent": material("Оранжевый", orange, 0.4, coat=0.2),
            "metal": material("Металл", (0.3, 0.3, 0.32), 0.35, metal=0.9),
            "ref": material("Электроника", (0.05, 0.25, 0.6), 0.5)}
    printed, refs = collection("Печатные детали"), collection("Макеты (не печатать)")
    for name, shape, group in d.placed_parts(parts):
        ob = mesh_object(name, shape, mats[group], printed)
        if name.startswith("canopy"):    # дно канавок оранжевое, дно «визора» чёрное
            ob.data.materials.append(mats["accent"])
            ob.data.materials.append(mats["dark"])
            for p in ob.data.polygons:
                q = p.center
                if abs(q.z - d.TOP + d.STRIPE_DEPTH) < 0.05 and abs(abs(q.y) - d.STRIPE_Y) < 2:
                    p.material_index = 1
                elif abs(q.x - d.X_FRONT + d.VISOR[2]) < 0.05:
                    p.material_index = 2
    for name, shape in d.ghost_parts().items():
        if name.startswith(("prop", "gimbal")):
            continue
        mesh_object("ref_" + name, shape, mats["metal" if "motor" in name else
                    "accent" if name.startswith(("hdmi", "usbc", "capture")) else "ref"], refs)

    # Винты и гимбал — упрощённые, только для вида
    import cadquery as cq
    zp = d.POD_H + d.MOTOR_H + d.PROP_HUB_H
    blade = (cq.Workplane("XY").moveTo(-8, 0).spline([(-60, 13), (-d.PROP_D / 2, 3)], includeCurrent=True)
             .lineTo(-d.PROP_D / 2, -3).spline([(-60, -10), (-8, 0)], includeCurrent=True)
             .close().extrude(1.6))
    prop = blade.union(blade.rotate((0, 0, 0), (0, 0, 1), 180)).union(d.cyls([(0, 0)], 18, -3, 8))
    tips = prop.intersect(cq.Workplane("XY").circle(300).circle(112).extrude(60, both=True))
    prop = prop.cut(cq.Workplane("XY").circle(300).circle(112).extrude(60, both=True))
    for i, (mx, my) in enumerate(d.MOTOR_XY):
        t = tips.rotate((0, 0, 0), (0, 0, 1), 25 + 75 * i).translate((mx, my, zp))
        mesh_object(f"ref_prop_tip_{i}", cq.Workplane().add(cq.Compound.makeCompound(t.solids().vals())),
                    mats["accent"], refs)
        p = prop.rotate((0, 0, 0), (0, 0, 1), 25 + 75 * i).translate((mx, my, zp))
        mesh_object(f"ref_prop_{i}", p, mats["dark"], refs)
    gx, gz = d.GIMBAL_X, -d.GIMBAL_SPACER
    bx, by, bh = d.GIMBAL_BASE
    zb = gz - bh
    mount = d.zbox(gx - bx / 2, gx + bx / 2, -by / 2, by / 2, zb, gz - 15).edges("|Z").chamfer(5)
    mount = mount.union(d.zbox(gx - bx / 2, gx + bx / 2, -by / 2, by / 2, gz - 14, gz - 12).edges("|Z").chamfer(5))
    mount = mount.union(d.zbox(gx - bx / 2, gx + bx / 2, -by / 2, by / 2, gz - 2, gz).edges("|Z").chamfer(5))
    mount = mount.union(d.cyls([(gx + a, b) for a in (-16, 16) for b in (-16, 16)], 9, gz - 15, 14))
    zc = gz - d.GIMBAL[2] + 22                  # середина камеры
    mount = mount.union(d.cyls([(gx, 0)], 30, zb - 7, 8)).union(d.zbox(gx - 22, gx - 12, -27, -17, zc - 8, zb))
    mount = mount.union(d.zbox(gx - 22, gx - 12, -27, 8, zb - 7, zb - 2))
    mount = mount.union(d.ycyl(gx - 6, -27, -18, zc, 26))
    cam = d.zbox(gx - 24, gx + 25, -17, 19, zc - 21, zc + 20).edges().fillet(8)
    mesh_object("ref_gimbal_mount", mount, mats["metal"], refs)
    mesh_object("ref_gimbal_camera", cam, mats["metal"], refs)
    lens = cq.Workplane("YZ").workplane(offset=gx + 24).center(1, zc).circle(11).extrude(3)
    mesh_object("ref_gimbal_lens", lens, mats["dark"], refs)
    x, y = d.GPS_HOLDER_POS
    z = d.GPS_PAD_Z
    mesh_object("ref_gps", d.cyls([(x, y)], 50, z, 11).edges(">Z").fillet(4), mats["dark"], refs)


def studio():
    sc = bpy.context.scene
    world = bpy.data.worlds.new("World")
    sc.world = world
    if not world.node_tree:
        world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    bg.inputs[0].default_value = (0.75, 0.8, 0.86, 1)
    bg.inputs[1].default_value = 0.6
    col = collection("Свет и камеры")
    for name, loc, size, power in (("key", (500, -700, 900), 600, 6.5e6),
                                   ("fill", (700, 700, 400), 700, 2.2e6),
                                   ("rim", (-900, 200, 700), 500, 5e6)):
        li = bpy.data.lights.new(name, "AREA")
        li.size, li.energy = size, power
        ob = bpy.data.objects.new(name, li)
        ob.location = loc
        ob.rotation_euler = (-Vector(loc)).to_track_quat("-Z", "Y").to_euler()
        col.objects.link(ob)
    for name, (loc, target, lens) in SHOTS.items():
        cam = bpy.data.cameras.new(name)
        cam.lens, cam.clip_end = lens, 10000
        ob = bpy.data.objects.new("cam_" + name, cam)
        ob.location = loc
        ob.rotation_euler = (Vector(target) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
        col.objects.link(ob)
    sc.unit_settings.system = "METRIC"
    sc.unit_settings.scale_length = 0.001
    sc.unit_settings.length_unit = "MILLIMETERS"
    floor = bpy.data.meshes.new("floor")
    e, zf = 6000, d.GROUND_Z - 0.5
    floor.from_pydata([(-e, -e, zf), (e, -e, zf), (e, e, zf), (-e, e, zf)], [], [(0, 1, 2, 3)])
    floor.materials.append(material("Пол", (0.42, 0.44, 0.46), 0.6))
    col.objects.link(bpy.data.objects.new("floor", floor))
    sc.render.engine = "CYCLES"
    sc.cycles.samples = 48
    sc.cycles.use_denoising = True
    sc.view_settings.view_transform = "AgX"
    sc.view_settings.look = "AgX - Medium High Contrast"
    sc.view_settings.exposure = 0.45
    sc.camera = bpy.data.objects["cam_front"]


def render(names, width=1400):
    sc = bpy.context.scene
    sc.render.resolution_x, sc.render.resolution_y = width, int(width * 0.7)
    for n in names:
        sc.camera = bpy.data.objects["cam_" + n]
        sc.render.filepath = str(OUT / f"{n}.png")
        bpy.ops.render.render(write_still=True)
    sc.camera = bpy.data.objects["cam_front"]


EXPLODE = {"canopy_front": (45, 0, 150), "canopy_rear": (-45, 0, 150), "tail_cap": (-90, 0, -170),
           "lower_shell": (0, 0, -170), "chin": (45, 0, -60), "ref_battery": (-60, 0, -95), "ref_gps": (-45, 0, 190),
           "ref_gimbal": (60, 0, -170), "ref_esc": (0, 0, -95), "deck": (0, 0, 50),
           "ref_pixhawk": (0, 0, 50), "ref_damper": (0, 0, 50), "ref_orange": (0, 0, 50),
           "ref_receiver": (0, 0, 80), "rx_shelf": (0, 0, 65), "rack": (0, 0, 20), "ref_capture": (0, 0, -20),
           "ref_usbc": (0, 0, -20), "ref_as60": (0, 0, -20), "ref_lm2596": (0, 0, -20), "ref_xt60": (0, 0, -20), "ref_hdmi": (0, 0, -20), "ref_pdb": (0, 0, 50), "ref_power": (0, 0, 50), "ref_power_main": (0, 0, -20), "ref_power_module": (0, 0, -20), "ref_pm_in": (0, 0, -20),
           "tube_clamp": (0, 0, -30), "motor_leg": (0, 0, -45), "ref_motor": (0, 0, 50),
           "ref_prop": (0, 0, 75), "motor_top": (0, 0, 20)}
OUTWARD = ("ref_motor", "ref_prop", "motor_top", "motor_leg", "tube_0", "tube_1", "tube_2", "tube_3",
           "flow_bracket")


def exploded(width=1600):
    """Вид в разборе; после рендера всё возвращается на место."""
    sc = bpy.context.scene
    moved = []
    for ob in bpy.data.objects:
        if ob.type != "MESH" or ob.name == "floor":
            continue
        shift = Vector((0, 0, 0))
        for key, v in EXPLODE.items():
            if ob.name.startswith(key):
                shift = Vector(v)
        if ob.name.startswith(OUTWARD):
            c = sum((Vector(p) for p in ob.bound_box), Vector()) / 8
            far = 40 if ob.name.startswith(("tube", "flow")) else 80
            shift = shift + Vector((c.x, c.y, 0)).normalized() * far
        ob.location = shift
        moved.append(ob)
    cam = bpy.data.objects["cam_front"]
    keep = cam.location.copy(), cam.rotation_euler.copy()
    bpy.data.objects["floor"].hide_render = True
    cam.location = (1050, -1050, 620)
    cam.rotation_euler = (Vector((-20, 0, -10)) - cam.location).to_track_quat("-Z", "Y").to_euler()
    sc.camera = cam
    sc.render.resolution_x, sc.render.resolution_y = width, int(width * 0.8)
    sc.render.filepath = str(OUT / "exploded.png")
    bpy.ops.render.render(write_still=True)
    bpy.data.objects["floor"].hide_render = False
    cam.location, cam.rotation_euler = keep
    for ob in moved:
        ob.location = (0, 0, 0)


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    build(d.make_parts())
    studio()
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT / "drone.blend"), compress=True)
    render(SHOTS)
    exploded()
