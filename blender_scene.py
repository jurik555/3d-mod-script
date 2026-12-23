"""Сцена Blender: собранный дрон с материалами, файл .blend и картинки.

Нужен Python 3.13:  pip install -r requirements.txt bpy
Запуск:  python blender_scene.py [папка]     (по умолчанию blender/)
В .blend каждая деталь — отдельный объект, масштаб 1 единица = 1 мм.
Белые полосы — только раскраска (плёнка или краска), в STL их нет.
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
    "front": ((780, -620, 190), (0, 0, -5), 62),
    "rear": ((-760, -560, 330), (0, 0, -5), 62),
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


def painted(name, base, white):
    """Оранжевый корпус с белой маской на носу и наклонными полосами."""
    m = material(name, base, 0.28, coat=0.6)
    nt = m.node_tree
    new, link = nt.nodes.new, nt.links.new
    sep = new("ShaderNodeSeparateXYZ")
    link(new("ShaderNodeTexCoord").outputs["Object"], sep.inputs[0])

    def op(kind, a, b):
        n = new("ShaderNodeMath")
        n.operation = kind
        for sock, v in zip(n.inputs, (a, b)):
            if isinstance(v, (int, float)):
                sock.default_value = v
            else:
                link(v, sock)
        return n.outputs[0]

    x, z = sep.outputs[0], sep.outputs[2]

    def band(v, lo, hi):
        return op("MULTIPLY", op("GREATER_THAN", v, lo), op("LESS_THAN", v, hi))

    slant = op("SUBTRACT", x, op("MULTIPLY", z, 0.55))
    mask = op("MULTIPLY", band(z, 1.5, 24.5), op("GREATER_THAN", op("SUBTRACT", x, op("MULTIPLY", z, 0.9)), 96))
    upper = op("GREATER_THAN", z, 0)
    paint = op("MAXIMUM", mask, op("MULTIPLY", upper, op(
        "MAXIMUM", band(slant, -92, -70), band(slant, -66, -62))))
    mix = new("ShaderNodeMix")
    mix.data_type = "RGBA"
    link(paint, mix.inputs["Factor"])
    mix.inputs["A"].default_value = (*base, 1)
    mix.inputs["B"].default_value = (*white, 1)
    link(mix.outputs["Result"], nt.nodes["Principled BSDF"].inputs["Base Color"])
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
    white, orange = (0.85, 0.85, 0.85), (0.9, 0.13, 0.01)
    mats = {"body": painted("Корпус", orange, white),
            "arm": material("Карбон", (0.018, 0.018, 0.02), 0.35, coat=0.3),
            "light": material("Белый", white, 0.3, coat=0.4),
            "dark": material("Чёрный", (0.012, 0.012, 0.012), 0.45),
            "metal": material("Металл", (0.35, 0.35, 0.37), 0.3, metal=0.9),
            "ref": material("Электроника", (0.05, 0.25, 0.6), 0.5)}
    printed, refs = collection("Печатные детали"), collection("Макеты (не печатать)")
    for name, shape, group in d.placed_parts(parts):
        ob = mesh_object(name, shape, mats[group], printed)
        if name == "canopy_front":       # дно «глаз» чёрное
            ob.data.materials.append(mats["dark"])
            a, b = d.EYE_SIZE[0] / 2 + 0.05, d.EYE_SIZE[1] / 2 + 0.05
            for p in ob.data.polygons:
                q = p.center
                s = 1 if q.y > 0 else -1
                t = math.radians(-s * 48)
                u = (q.x - d.EYE_X) * math.cos(t) + (q.y - s * 38) * math.sin(t)
                niche = (q.z > 25 and abs(q.x - d.INTAKE_X) < d.INTAKE_L / 2 + 0.05
                         and abs(q.y) < d.INTAKE_W / 2 + 0.05)
                if niche or q.x > 100 and (u / a) ** 2 + ((q.z - d.EYE_Z) / b) ** 2 < 1:
                    p.material_index = 1
    for name, shape in d.ghost_parts().items():
        if name.startswith(("prop", "gimbal")):
            continue
        mesh_object("ref_" + name, shape, mats["metal" if "motor" in name else "ref"], refs)

    # Винты и гимбал — упрощённые, только для вида
    import cadquery as cq
    zp = d.POD_H + d.MOTOR_H + d.PROP_HUB_H
    blade = (cq.Workplane("XY").moveTo(-8, 0).spline([(-60, 13), (-d.PROP_D / 2, 3)], includeCurrent=True)
             .lineTo(-d.PROP_D / 2, -3).spline([(-60, -10), (-8, 0)], includeCurrent=True)
             .close().extrude(1.6))
    prop = blade.union(blade.rotate((0, 0, 0), (0, 0, 1), 180)).union(d.cyls([(0, 0)], 18, -3, 8))
    for i, (mx, my) in enumerate(d.MOTOR_XY):
        p = prop.rotate((0, 0, 0), (0, 0, 1), 25 + 75 * i).translate((mx, my, zp))
        mesh_object(f"ref_prop_{i}", p, mats["dark"], refs)
    gx, gz = d.GIMBAL_X, -d.GIMBAL_SPACER
    mount = d.cyls([(gx, 0)], 44, gz - 14, 14).union(d.zbox(gx - 22, gx - 12, -27, -17, gz - 50, gz - 8))
    mount = mount.union(d.ycyl(gx - 6, -27, -18, gz - 46, 26))
    cam = d.zbox(gx - 24, gx + 25, -17, 19, gz - 66, gz - 27).edges().fillet(8)
    mesh_object("ref_gimbal_mount", mount, mats["metal"], refs)
    mesh_object("ref_gimbal_camera", cam, mats["metal"], refs)
    lens = cq.Workplane("YZ").workplane(offset=gx + 24).center(1, gz - 47).circle(11).extrude(3)
    mesh_object("ref_gimbal_lens", lens, mats["dark"], refs)
    x, y = d.GPS_HOLDER_POS
    z = 66 + 3
    mesh_object("ref_gps", d.cyls([(x, y)], 50, z, 11).edges(">Z").fillet(4), mats["dark"], refs)


def studio():
    sc = bpy.context.scene
    world = bpy.data.worlds.new("World")
    sc.world = world
    if not world.node_tree:
        world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    bg.inputs[0].default_value = (0.62, 0.66, 0.7, 1)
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
    sc.render.engine = "CYCLES"
    sc.cycles.samples = 48
    sc.cycles.use_denoising = True
    sc.view_settings.view_transform = "Standard"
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
           "lower_shell": (0, 0, -170), "ref_battery": (-60, 0, -95), "ref_gps": (-45, 0, 195),
           "ref_gimbal": (60, 0, -170), "ref_esc": (0, 0, -95), "deck": (0, 0, 50),
           "ref_pixhawk": (0, 0, 50), "ref_damper": (0, 0, 50), "ref_orange": (0, 0, 50),
           "ref_receiver": (0, 0, 50), "ref_pdb": (0, 0, 50), "ref_power": (0, 0, 50),
           "tube_clamp": (0, 0, -30), "motor_leg": (0, 0, -45), "ref_motor": (0, 0, 50),
           "ref_prop": (0, 0, 75), "motor_top": (0, 0, 20)}
OUTWARD = ("ref_motor", "ref_prop", "motor_top", "motor_leg", "tube_0", "tube_1", "tube_2", "tube_3",
           "flow_bracket")


def exploded(width=1600):
    """Вид в разборе; после рендера всё возвращается на место."""
    sc = bpy.context.scene
    moved = []
    for ob in bpy.data.objects:
        if ob.type != "MESH":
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
    cam.location = (1050, -1050, 620)
    cam.rotation_euler = (Vector((-20, 0, -10)) - cam.location).to_track_quat("-Z", "Y").to_euler()
    sc.camera = cam
    sc.render.resolution_x, sc.render.resolution_y = width, int(width * 0.8)
    sc.render.filepath = str(OUT / "exploded.png")
    bpy.ops.render.render(write_still=True)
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
