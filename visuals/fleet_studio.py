"""Build and render an exported KineTape simulation frame in Blender 4.5 LTS, no external assets."""

import argparse, json, math, sys
from pathlib import Path
from math import cos, sin, pi
import bpy
from mathutils import Vector


def arguments():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--pose", type=Path, default=Path(__file__).resolve().parents[1] / "results/probe_scene.json"
    )
    ap.add_argument(
        "--layout-test", action="store_true", help="Synthetic placeholders for composing the cameras only"
    )
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--size", type=int, default=1280)
    ap.add_argument("--samples", type=int, default=12)
    ap.add_argument("--names", nargs="+", default=["Fleet", "Hero"])
    ap.add_argument("--save", action="store_true")
    ap.add_argument("--cpu", action="store_true")
    ap.add_argument("--build-only", action="store_true", help="Leave the generated scene open for another script")
    return ap.parse_args(sys.argv[sys.argv.index("--") + 1 :])


args = arguments()
args.out.mkdir(exist_ok=True, parents=True)
if args.layout_test:
    if args.save or args.size > 1920:
        raise ValueError("A MuJoCo pose export is required for final deliverables.")
    pose = {
        "positions": [[-0.85 * (i % 8), 0.8 * (i // 8), 0.066, 0] for i in range(64)],
        "faults": [19, 36],
        "time_s": 0,
        "speeds": [0.6] * 64,
    }
else:
    pose = json.loads(args.pose.read_text())
positions = pose["positions"]
faults = pose["faults"]
assert len(positions) == 64 and len(faults) in (1, 2) and len(set(faults)) == len(faults)
assert all(len(p) == 4 and all(math.isfinite(x) for x in p) for p in positions)
assert len(pose["speeds"]) == 64 and all(isinstance(i, int) and i in range(64) for i in faults)
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.name = "KineTape  /  Active diagnosis"
scene.unit_settings.system = "METRIC"
scene.render.engine = "CYCLES"
if not args.cpu:
    prefs = bpy.context.preferences.addons["cycles"].preferences
    try:
        prefs.compute_device_type = "METAL"
        prefs.refresh_devices()
        for d in prefs.devices:
            d.use = d.type == "METAL"
        if any(d.use for d in prefs.devices):
            scene.cycles.device = "GPU"
    except TypeError:
        pass
scene.cycles.samples = args.samples
scene.cycles.use_denoising = True
scene.cycles.use_adaptive_sampling = True
scene.cycles.adaptive_threshold = 0.024 if args.size > 1920 else 0.05
scene.cycles.max_bounces = 5
scene.cycles.diffuse_bounces = 2
scene.cycles.glossy_bounces = 3
scene.cycles.transmission_bounces = 2
scene.cycles.sample_clamp_indirect = 5
scene.render.resolution_x = args.size
scene.render.resolution_y = round(args.size * 9 / 16)
scene.render.resolution_percentage = 100
scene.render.image_settings.file_format = "PNG"
scene.render.image_settings.color_mode = "RGB"
scene.render.image_settings.color_depth = "8"
scene.render.film_transparent = False
scene.render.use_stamp_filename = False
scene.render.use_stamp_date = False
scene.view_settings.view_transform = "AgX"
scene.view_settings.look = "AgX - Medium High Contrast"
scene.view_settings.exposure = -0.45
scene.world = bpy.data.worlds.new("Slate cyclorama")
scene.world.use_nodes = True
bg = scene.world.node_tree.nodes.get("Background")
bg.inputs["Color"].default_value = (0.13, 0.19, 0.28, 1)
bg.inputs["Strength"].default_value = 0.28


def layer(name, link=True):
    c = bpy.data.collections.new(name)
    if link:
        scene.collection.children.link(c)
    return c


stage = layer("01 / Test deck")
shell = layer("02 / Architecture")
fleet = layer("03 / MuJoCo carts")
markers = layer("04 / Diagnostic overlays")
lights = layer("05 / Softboxes")
cams = layer("06 / Cameras")
c = stage
xz = (pi / 2, 0, 0)
yz = (pi / 2, 0, pi / 2)


def obj(name, data, pos=(0, 0, 0), rot=(0, 0, 0), group=None):
    o = bpy.data.objects.new(name, data)
    (group if group is not None else c).objects.link(o)
    o.location = pos
    o.rotation_euler = rot
    return o


def material(name, base, rough=0.35, metal=0, em=0, coat=0, micro=None):
    m = bpy.data.materials.new(name)
    m.diffuse_color = (*base, 1)
    m.use_nodes = True
    nodes = m.node_tree.nodes
    bs = nodes.get("Principled BSDF")
    bs.inputs["Base Color"].default_value = (*base, 1)
    bs.inputs["Roughness"].default_value = rough
    bs.inputs["Metallic"].default_value = metal
    bs.inputs["Coat Weight"].default_value = coat
    bs.inputs["Coat Roughness"].default_value = rough * 0.7
    if em:
        bs.inputs["Emission Color"].default_value = (*base, 1)
        bs.inputs["Emission Strength"].default_value = em
        m.cycles.emission_sampling = "NONE"
    if micro:
        n = nodes.new("ShaderNodeTexNoise")
        n.inputs["Scale"].default_value = micro[0]
        n.inputs["Detail"].default_value = 3
        n.location = (-680, 180)
        coords = nodes.new("ShaderNodeTexCoord")
        coords.location = (-960, 160)
        m.node_tree.links.new(coords.outputs["Object"], n.inputs["Vector"])
        bump = nodes.new("ShaderNodeBump")
        bump.inputs["Strength"].default_value = micro[1]
        bump.inputs["Distance"].default_value = micro[2]
        bump.location = (-200, -200)
        m.node_tree.links.new(n.outputs["Fac"], bump.inputs["Height"])
        m.node_tree.links.new(bump.outputs["Normal"], bs.inputs["Normal"])
        mp = nodes.new("ShaderNodeMapRange")
        mp.location = (-360, 180)
        mp.inputs["To Min"].default_value = rough * 0.7
        mp.inputs["To Max"].default_value = rough * 1.3
        m.node_tree.links.new(n.outputs["Fac"], mp.inputs["Value"])
        m.node_tree.links.new(mp.outputs["Result"], bs.inputs["Roughness"])
    return m


porcelain = material("Porcelain / satin ceramic", (0.76, 0.77, 0.778), 0.302, 0.125, coat=0.18)
al = material("Vapor-blasted aluminium", (0.36, 0.42, 0.5), 0.25, 0.74)
steel = material("Titanium highlights", (0.35, 0.43, 0.55), 0.16, 0.95)
gun = material("Gunmetal", (0.055, 0.075, 0.09), 0.32, 0.74)
slate = material("Powder coated graphite", (0.021, 0.031, 0.048), 0.37, 0.36)
visor = material("Midnight optical coating", (0.005, 0.013, 0.024), 0.10, 0.58, coat=0.6)
iris = material("Blue lens interference", (0.021, 0.065, 0.12), 0.12, 0.78, coat=0.7)
rubber = material("Vulcanised rubber", (0.009, 0.012, 0.017), 0.56, 0.06, micro=(1150, 0.15, 0.00025))
black = material("Recesses", (0.003, 0.004, 0.006), 0.48, 0.1)
white = material("Laser etched", (0.79, 0.85, 0.89), 0.36, 0.3)
copper = material("Tangerine anodised", (0.98, 0.135, 0.012), 0.24, 0.32, coat=0.45)
sea = material("Teal anodised", (0.007, 0.245, 0.275), 0.28, 0.39)
cyan = material("Ice cyan light", (0.005, 0.62, 0.86), 0.16, 0.34, em=5.5)
hot = material("Vermilion light", (1, 0.12, 0.005), 0.18, 0.33, em=8)
arc = material("Amber detection rings", (1, 0.17, 0.012), 0.24, 0.18, em=2.25)
rail = material("Ice route light", (0.02, 0.34, 0.47), 0.21, 0.49, em=1.6)
lamp = material("Luminous panel", (0.63, 0.84, 1), 0.18, 0.05, em=3.9)
panel = material("Rig panels", (0.057, 0.083, 0.112), 0.42, 0.54)
tint = material("Observation glass", (0.018, 0.052, 0.08), 0.13, 0.72)
paint = material("Stencilled steel", (0.175, 0.245, 0.315), 0.40, 0.48)
track = material("Resin road marking", (0.048, 0.085, 0.115), 0.35, 0.55)
deck = material("Honed slate", (0.014, 0.022, 0.034), 0.358, 0.675, micro=(43, 0.172, 0.00056))
all_meshes = {}


def mesh(name, verts, faces, mat, pos, rot=(0, 0, 0), smooth=False, signature=None):
    key = (name, signature, mat.name) if signature else None
    if key in all_meshes:
        data = all_meshes[key]
    else:
        data = bpy.data.meshes.new(name)
        data.from_pydata(verts, [], faces)
        data.materials.append(mat)
        if smooth:
            for face in data.polygons:
                face.use_smooth = True
            data.polygons[-1].use_smooth = False
            data.polygons[-2].use_smooth = False
        data.update()
        if key is not None:
            all_meshes[key] = data
    return obj(name, data, pos, rot)


def rings(name, levels, mat, pos, rot=(0, 0, 0), signature=None, smooth=True):
    k = len(levels[0])
    count = len(levels)
    verts = [v for rr in levels for v in rr]
    faces = []
    for z in range(count - 1):
        for i in range(k):
            j = (i + 1) % k
            f = z * k
            faces.append((f + i, f + j, f + k + j, f + k + i))
    faces.extend([tuple(range(k))[::-1], tuple(range((count - 1) * k, count * k))])
    return mesh(name, verts, faces, mat, pos, rot, smooth, signature)


def rectloop(l, w, r, z, res=6):
    a, b = l * 0.5, w * 0.5
    if r <= 0:
        return [(a, b, z), (-a, b, z), (-a, -b, z), (a, -b, z)]
    r = min(r, 0.999 * a, 0.999 * b)
    out = []
    for j, (dx, dy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        for i in range(res + 1):
            theta = (i / res + j) * pi / 2
            out.append(((a - r) * dx + cos(theta) * r, (b - r) * dy + sin(theta) * r, z))
    return out


def hull(name, pos, mat, profile, rot=(0, 0, 0)):
    return rings(name, [rectloop(l, w, r, z, 8) for z, l, w, r in profile], mat, pos, rot)


def box(name, pos, size, mat, r=0, b=0, rot=(0, 0, 0), resolution=4):
    l, w, h = size
    sign = (size, r, b, resolution)
    key = (name, sign, mat.name)
    if key in all_meshes:
        return obj(name, all_meshes[key], pos, rot)
    b = min(b, l * 0.47, w * 0.47, h * 0.47)
    if b:
        r = max(r, b * 1.05)
        rr = []
        for s in (-1, 1):
            for a in (0, 0.32, 0.72, 1.0) if s == -1 else (1.0, 0.72, 0.32, 0):
                x = b * (1 - sin(a * pi / 2))
                rr.append(
                    rectloop(
                        l - 2 * x, w - 2 * x, r - x, s * (h / 2 - b + b * cos(a * pi / 2)), resolution
                    )
                )
            if s == -1 and 2 * b < h * 0.94:
                rr.append(rectloop(l, w, r, -h / 2 + b + 0.01 * b, resolution))
                rr.append(rectloop(l, w, r, h / 2 - b - 0.01 * b, resolution))
    else:
        rr = [rectloop(l, w, r, z, resolution) for z in (-h / 2, h / 2)]
    return rings(name, rr, mat, pos, rot, sign, smooth=b != 0)


def drum(name, pos, profile, mat, rot=(0, 0, 0), segs=48):
    sig = (tuple(profile), segs)
    key = (name, sig, mat.name)
    if key in all_meshes:
        return obj(name, all_meshes[key], pos, rot)
    return rings(
        name,
        [
            [(r * cos(2 * pi * i / segs), r * sin(2 * pi * i / segs), z) for i in range(segs)]
            for z, r in profile
        ],
        mat,
        pos,
        rot,
        sig,
    )


def disc(name, pos, radius, depth, mat, rot=(0, 0, 0), b=0.00025, segs=40):
    b = min(b, radius * 0.4, depth * 0.4)
    d = depth / 2
    return drum(
        name, pos, [(-d, radius - b), (-d + b, radius), (d - b, radius), (d, radius - b)], mat, rot, segs
    )


def line(name, coords, width, mat, close=False):
    data = bpy.data.curves.new(name, "CURVE")
    data.dimensions = "3D"
    data.resolution_u = 1
    data.bevel_depth = width / 2
    data.bevel_resolution = 2
    sp = data.splines.new("POLY")
    sp.points.add(len(coords) - 1)
    sp.points.foreach_set("co", [a for point in coords for a in (*point, 1)])
    sp.use_cyclic_u = close
    data.materials.append(mat)
    return obj(name, data)


def lettering(text, pos, size, mat, rot=(0, 0, 0), space=1, align="CENTER"):
    data = bpy.data.curves.new("Etching / " + text, "FONT")
    data.body = text
    data.size = size
    data.align_x = align
    data.align_y = "CENTER"
    data.space_character = space
    data.resolution_u = 6
    data.materials.append(mat)
    return obj("Etching / " + text, data, pos, rot)


def wheel(s, signal, metal):
    y = 0.106 * s
    ry = (pi / 2 if s == -1 else -pi / 2, 0, 0)
    drum(
        "Tread carcass",
        (0, y, 0),
        [
            (-0.0175, 0.056),
            (-0.016, 0.0605),
            (-0.0135, 0.0627),
            (-0.011, 0.0631),
            (0.011, 0.0631),
            (0.014, 0.0627),
            (0.016, 0.0613),
            (0.0175, 0.056),
        ],
        rubber,
        ry,
        80,
    )
    # Moulded tread blocks with staggered grooves
    verts, faces = [], []
    for i in range(52):
        t = 2 * pi * i / 52
        for side in (-1, 1):
            start = len(verts)
            for r in (0.0621, 0.065):
                for a, b in [(-1, -1), (1, -1), (1, 1), (-1, 1)]:
                    phi = t + a * 0.049 + b * side * 0.012
                    verts.append((r * cos(phi), r * sin(phi), side * 0.0061 + b * 0.0057))
            for inds in [
                (3, 2, 1, 0),
                (4, 5, 6, 7),
                (0, 1, 5, 4),
                (1, 2, 6, 5),
                (2, 3, 7, 6),
                (3, 0, 4, 7),
            ]:
                faces.append(tuple(start + z for z in inds))
    m = mesh("Chevron tread", verts, faces, rubber, (0, y, 0), ry, False, ("tread",))
    bevel = m.modifiers.new("Rounded block ends", "BEVEL")
    bevel.width = 0.00042
    bevel.segments = 2

    def face(name, d, r, h, m, b=0.00023, n=64):
        disc(name, (0, y + s * d, 0), r, h, m, ry, b, n)

    face("Shoulder ring", 0.0168, 0.0545, 0.002, rubber)
    face("Rim lock", 0.0173, 0.0487, 0.0022, steel)
    face("Hub seal", 0.0181, 0.0465, 0.0017, black)
    face("Rotor", 0.0185, 0.044, 0.002, gun)
    face("Milled alloy", 0.0197, 0.0416, 0.002, metal)
    face("Inset", 0.0206, 0.0391, 0.00135, slate)
    face("Ring indicator", 0.0215, 0.0327, 0.001, signal)
    face("Planetary gearbox", 0.0221, 0.031, 0.0012, gun)
    face("Hub", 0.0228, 0.0235, 0.0025, al)
    face("Boss", 0.0240, 0.021, 0.0015, slate)
    face("Axle", 0.0248, 0.0113, 0.002, steel)
    face("Spindle", 0.026, 0.0079, 0.0015, gun)
    face("Bearing", 0.0267, 0.0038, 0.0015, al)
    for i in range(6):
        a = i * pi / 3
        for ty, rad, m, depth, offset in (
            ("Cam bolt", 0.0021, steel, 0.0013, 0.0248),
            ("Hex slot", 0.0011, black, 0.0003, 0.02555),
        ):
            disc(
                ty,
                (0.0165 * cos(a), y + s * offset, 0.0165 * sin(a)),
                rad,
                depth,
                m,
                ry,
                0.0001,
                6 if m == black else 12,
            )
        for j in [0, 1]:
            aa = a + j * 0.164
            box(
                "Cooling aperture",
                (0.0267 * cos(aa), y + s * 0.0228, 0.0267 * sin(aa)),
                (0.005, 0.0024, 0.0008),
                black,
                0.00085,
                0.00015,
                (pi / 2, -aa, 0),
            )


def car(flag):
    stripe = copper if flag else sea
    signal = hot if flag else cyan
    dot = copper if flag else al
    box("Battery enclosure", (-0.001, 0, -0.024), (0.264, 0.151, 0.038), slate, 0.024, 0.003)
    box("Lower bumper", (0, 0, -0.009), (0.299, 0.163, 0.025), gun, 0.031, 0.004)
    box("Impact strip", (0, 0, -0.0018), (0.3, 0.164, 0.011), rubber, 0.031, 0.0018)
    box("Glazed optics", (0, 0, 0.014), (0.298, 0.161, 0.031), visor, 0.029, 0.003)
    box("Translucent rim", (0, 0, 0.028), (0.300, 0.1635, 0.0038), signal, 0.031, 0.0005)
    hull(
        "Main fairing",
        (0, 0, 0),
        porcelain,
        [
            (0.030, 0.295, 0.157, 0.029),
            (0.03025, 0.298, 0.160, 0.030),
            (0.031, 0.299, 0.161, 0.031),
            (0.034, 0.299, 0.161, 0.031),
            (0.043, 0.297, 0.159, 0.031),
            (0.047, 0.293, 0.155, 0.03),
            (0.050, 0.286, 0.149, 0.029),
            (0.052, 0.276, 0.139, 0.027),
            (0.0526, 0.268, 0.132, 0.025),
            (0.05265, 0.264, 0.130, 0.025),
        ],
    )
    box("Deck reveal", (-0.002, 0, 0.0527), (0.249, 0.122, 0.002), gun, 0.023, 0.0005)
    box("Tool-free lid", (-0.002, 0, 0.054), (0.246, 0.119, 0.0038), porcelain, 0.022, 0.001)
    # Recessed spine and flush top range puck.
    box("Puck bed", (-0.068, 0, 0.0563), (0.102, 0.094, 0.0027), slate, 0.017, 0.001)
    box("CNC spine", (-0.068, 0, 0.0576), (0.098, 0.090, 0.0025), gun, 0.015, 0.0007)
    disc("Sensor plinth", (-0.064, 0, 0.061), 0.037, 0.007, al, b=0.0013, segs=64)
    disc("Rubber baffle", (-0.064, 0, 0.065), 0.034, 0.006, black, b=0.0012, segs=64)
    disc("Crown glass", (-0.064, 0, 0.069), 0.0326, 0.010, visor, b=0.0013, segs=64)
    disc("Optical light guide", (-0.064, 0, 0.0737), 0.0329, 0.0025, signal, b=0.0003, segs=64)
    disc("Lidar cap", (-0.064, 0, 0.0765), 0.0337, 0.004, porcelain, b=0.0016, segs=64)
    disc("Cap inset", (-0.064, 0, 0.07845), 0.027, 0.00065, slate, b=0.00018, segs=64)
    # Project logo built from strokes
    line("K / stem", [(-0.072, -0.010, 0.07892), (-0.072, 0.010, 0.07892)], 0.0025, porcelain)
    line(
        "K / upper", [(-0.072, 0, 0.07892), (-0.064, 0, 0.07892), (-0.056, 0.009, 0.07892)], 0.0025, signal
    )
    line("K / lower", [(-0.064, 0, 0.07892), (-0.056, -0.009, 0.07892)], 0.0025, porcelain)
    for s in (-1, 1):
        disc(
            "K / nodes",
            (-0.055, s * 0.010, 0.0794),
            0.0024,
            0.0012,
            signal if s > 0 else porcelain,
            segs=16,
        )
    for i in range(4):
        x = -0.107 if i % 2 == 0 else -0.028
        y = 0.034 if i < 2 else -0.034
        disc("Captive screw", (x, y, 0.0591), 0.0025, 0.0009, steel, segs=16)
        disc("Hex", (x, y, 0.0596), 0.0013, 0.0002, black, segs=6)
    box("Deck accent", (0.089, 0, 0.0560), (0.012, 0.118, 0.0008), stripe, 0.0009, 0.00015)
    box("Deck pinstripe", (0.099, 0, 0.0560), (0.002, 0.115, 0.0007), stripe, 0.0006, 0.0001)
    for i in range(6):
        box(
            "Thermal vent",
            (0.107 + (i // 3) * 0.004, (-0.027 + (i % 3) * 0.027), 0.0561),
            (0.0024, 0.022, 0.0008),
            gun,
            0.001,
            0.00016,
        )
    lettering("KineTape", (0.032, 0.032, 0.0563), 0.0132, black, space=1.05)
    lettering("M O B I L E     U N I T", (0.032, -0.042, 0.0563), 0.0057, gun)
    box("Deck status slit", (0.038, -0.029, 0.0561), (0.069, 0.0021, 0.0008), stripe, 0.0009, 0.00012)
    for s in (-1, 1):
        wheel(s, signal, dot)
        # Black optical bezel and twin blue coated lenses.
        y = s * 0.043
        disc("Lens rim", (0.1495, y, 0.0115), 0.0118, 0.0031, steel, yz, 0.0006)
        disc("Lens hood", (0.151, y, 0.0115), 0.0103, 0.0028, black, yz, 0.0005)
        disc("Aperture", (0.1525, y, 0.0115), 0.0075, 0.0016, iris, yz)
        disc("Optical pupil", (0.1533, y, 0.0115), 0.005, 0.0007, visor, yz)
        disc("Pin light", (0.1537, y + 0.0015, 0.0139), 0.0012, 0.0004, rail, yz, 0.0001, 16)
        box("Side pod", (0.091, s * 0.081, 0.0115), (0.062, 0.003, 0.018), slate, 0.001, 0.0008)
        box(
            "Directional accent",
            (0.098, s * 0.0828, 0.012),
            (0.038, 0.0011, 0.008),
            signal,
            0.0004,
            0.0003,
        )
        box("Machine tag", (0.092, -s * 0.0808, 0.037), (0.041, 0.0018, 0.010), stripe, 0.0007, 0.0002)
        for i in range(5):
            box(
                "Heat vent",
                (-0.086 - 0.0051 * i, s * 0.081, 0.012),
                (0.0025, 0.0015, 0.018),
                al,
                0.0005,
                0.0003,
                (0, -0.22, 0),
            )
        # Cast ball skid
        drum(
            "Ball skid",
            (s * 0.12, 0, -0.045),
            [(0.019 * sin(t), 0.019 * cos(t)) for t in [(-0.5 + i / 12) * pi for i in range(13)]],
            gun,
            segs=24,
        )
        disc("Mount", (s * 0.12, 0, -0.031), 0.022, 0.016, rubber, b=0.003)
    box("Forward optical bar", (0.1496, 0, 0.011), (0.053, 0.006, 0.0018), signal, 0.0028, 0.0004, yz)
    box("Nose skid", (0.149, 0, -0.013), (0.097, 0.004, 0.0011), al, 0.0018, 0.0002, yz)
    box("Backlight", (-0.149, 0, 0.010), (0.073, 0.006, 0.0017), signal, 0.0028, 0.0004, yz)
    for s in (-1, 1):
        box("Impact pad", (-0.15, 0.042 * s, -0.014), (0.018, 0.005, 0.003), rubber, 0.0018, 0.0005, yz)
        for k in (0, 1):
            a = s * (0.017 + k * 0.008)
            disc("Fastener", (0.15, a, -0.010), 0.00185, 0.0007, steel, yz, 0.00012, 12)


normal = layer("Assembly / A", False)
orange = layer("Assembly / B", False)
for flag in (False, True):
    c = orange if flag else normal
    car(flag)


def polar_indicator(center):
    x, y, z = center
    for r, w, frac in [(0.218, 0.0026, 0.86), (0.226, 0.00095, 0.935)]:
        for q in range(4):
            xy = []
            for j in range(51):
                a = ((j / 50 - 0.5) * frac + 0.5 + q) * pi * 0.5
                xy.append((x + r * cos(a), y + r * sin(a), 0.0018))
            line("Diagnostic / quadrant", xy, w, arc)
    for q in range(4):
        a = q * pi / 2
        box(
            "Diagnostic / gate",
            (x + 0.223 * cos(a), y + 0.223 * sin(a), 0.0015),
            (0.025, 0.006, 0.0007),
            arc,
            rot=(0, 0, a),
        )


mid = Vector((sum(v[0] for v in positions) / 64, sum(v[1] for v in positions) / 64, 0))
for i, (x, y, z, phi) in enumerate(positions):
    c = fleet
    base = obj("Fleet / %02d" % i, None, (x, y, z), (0, 0, phi))
    base.empty_display_type = "PLAIN_AXES"
    base.empty_display_size = 0.05
    base.instance_type = "COLLECTION"
    base.instance_collection = orange if i in faults else normal
    base["agent_id"] = i
    base["speed_mps"] = pose["speeds"][i]
    o = lettering(
        "%02d" % i,
        (x + 0.033 * cos(phi) + 0.003 * sin(phi), y + 0.033 * sin(phi) - 0.003 * cos(phi), z + 0.05645),
        0.045,
        black,
        (0, 0, phi),
    )
    if i in faults:
        c = markers
        polar_indicator((x, y, z))
# Optional long-exposure graphics. For the wide shot only, integrate the
# most recent longitudinal velocities with trapezoidal quadrature. Clip
# the graphics where a following vehicle could obscure the trace.
traces = layer("07 / Trailing speed overlays")
c = traces
history = pose.get("history", [])
if history:
    dt = pose["time_s"] / (len(history) - 1)
    assert abs(dt - 0.04) < 1e-7
    assert all(len(row) == 64 and all(map(math.isfinite, row)) for row in history)
    n = min(20, len(history) - 1)
    for faulty in (False, True):
        rgb = (1, 0.135, 0.012) if faulty else (0.014, 0.58, 0.83)
        mats = []
        for k in range(n):
            fade = (1 - k / n) ** 1.35
            mats.append(material("Speed tail / %d" % k, tuple(a * fade for a in rgb), 0.3, 0.25, em=3.65))
        for i, (x, y, z, phi) in enumerate(positions):
            if (i in faults) != faulty:
                continue
            limit = x - positions[i + 1][0] - 0.172 if i % 8 != 7 else math.inf
            for side in (-1, 1):
                length = 0.0
                verts, faces = [], []
                for k in range(n + 1):
                    if k:
                        length += (history[-k][i] + history[-k - 1][i]) * dt * 0.5
                    u = -min(length, limit)
                    for pol in (-1, 1):
                        v = side * 0.094 + pol * (0.010 * (1 - k / n) + 0.001)
                        verts.append((u, v, 0.00103))
                    if k:
                        faces.append((k * 2 - 2, k * 2 - 1, k * 2 + 1, k * 2))
                    if length >= limit:
                        break
                o = mesh("Velocity / %02d" % i, verts, faces, mats[0], (x, y, 0), (0, 0, phi))
                for m in mats[1:]:
                    o.data.materials.append(m)
                for k, poly in enumerate(o.data.polygons):
                    poly.material_index = k
traces.hide_render = True
traces.hide_viewport = True

# The laboratory is an editorial set. Only pose and drivetrain dimensions
# come from the mechanics backend.
cx, cy = mid.x, mid.y
c = stage
box("Foundation", (cx, cy, -0.05), (28, 24, 0.036), black)
for j in range(-5, 13):
    center = cy + (j - 3.5) * 0.8
    for i in range(-7, 7):
        x = cx + (i + 0.5) * 1.60 + 0.48
        box("Resin / slab", (x, center, -0.016), (1.598, 0.798, 0.032), deck, 0.002, 0.0007, resolution=2)
    if j < 0 or j >= 8:
        continue
    for t in range(-27, 28):
        x = cx + t * 0.175
        if t % 5:
            box("Control ticks", (x, center - 0.351, 0.00035), (0.006, 0.017, 0.0004), track)
        else:
            box("Control ticks", (x, center - 0.345, 0.00035), (0.006, 0.029, 0.0004), paint)
        box("Centre line", (x, center, 0.00052), (0.076, 0.0028, 0.00055), paint)
    for side in (-1, 1):
        box("Lane marker", (cx, center + 0.356 * side, 0.00037), (9.7, 0.0022, 0.0005), track)
        x = cx + side * 4.18
        lettering("%02d" % (j + 1), (x, center + 0.12, 0.0011), 0.18, paint, space=1)
        for k in range(3):
            t = x + 0.105 + k * 0.045
            line(
                "Route / offset",
                [
                    (t - 0.025, center - 0.045, 0.0015),
                    (t, center, 0.0015),
                    (t - 0.025, center + 0.045, 0.0015),
                ],
                0.008,
                rail,
            )
    if j < 7:
        for i in range(-4, 4):
            box(
                "Fiducial",
                (cx + (i + 0.5) * 0.88, center + 0.4, 0.00082),
                (0.047, 0.020, 0.00095),
                gun,
                0.005,
                0.0004,
            )
            box("Index", (cx + (i + 0.5) * 0.88, center + 0.4, 0.0019), (0.032, 0.0031, 0.0005), rail)
for sign in (-1, 1):
    for i in range(-5, 5):
        x = cx + (i + 0.5) * 1.15
        y = cy + sign * 3.47
        box("Edge rail", (x, y, 0.005), (1.147, 0.18, 0.01), gun, 0.006, 0.003)
        box("Track marker", (x, y, 0.009), (1.08, 0.016, 0.005), rail, 0.002, 0.001)
        for j in range(8):
            box(
                "Grip",
                (x - 0.48 + 0.042 * j, y + 0.048, 0.011),
                (0.018, 0.048, 0.001),
                black,
                rot=(0, 0, -0.35),
            )
    for i in range(-6, 6):
        x = cx + sign * 5.27
        y = cy + (i + 0.5) * 0.8
        box("Gutter", (x, y, 0.004), (0.11, 0.797, 0.012), gun, 0.003, 0.002)
        box("Safety light", (x, y, 0.010), (0.014, 0.68, 0.004), rail)
    for i in range(-6, 6):
        y = cy + sign * 4.50
        x = cx + (i + 0.50) * 1.78
        box("Galley", (x, y, 0.068), (1.774, 0.34, 0.136), slate, 0.008, 0.003)
        box("Galley rim", (x, y - sign * 0.17, 0.10), (1.714, 0.018, 0.013), lamp, 0.004, 0.002)
        for t in range(9):
            box("Louvre", (x + 0.56 + t * 0.026, y, 0.14), (0.013, 0.24, 0.007), black)
c = shell
for s in (-1, 1):
    y = cy + (5.98 if s > 0 else -7.15)
    box("Glass bay", (cx, y, 2.00), (30, 0.045, 4), tint)
    for j in range(-10, 10):
        x = cx + 1.16 * (j + 0.5)
        box("Bay sill", (x, y - 0.13 * s, 0.324), (1.15, 0.225, 0.65), panel, 0.014, 0.008)
        box("Bay kick", (x, y - 0.25 * s, 0.19), (0.968, 0.028, 0.028), gun, 0.006, 0.004)
        box("Bay slits", (x, y - 0.26 * s, 0.19), (0.87, 0.01, 0.011), rail)
        box("Observation room", (x, y - 0.13 * s, 2.55), (1.15, 0.225, 0.87), panel, 0.014, 0.007)
        box("Upright", (x - 0.57, y - 0.12 * s, 1.5), (0.043, 0.30, 3), slate, 0.006, 0.003)
        box("Overhang", (x, y - 0.265 * s, 2.159), (1.055, 0.03, 0.042), lamp, 0.007, 0.005)
        if j % 4 != 0:
            box("Vertical wash", (x - 0.54, y - 0.284 * s, 1.53), (0.022, 0.018, 1.74), lamp, 0.003, 0.002)
        if j % 2 == 0:
            box("Module", (x, y - 0.27 * s, 0.40), (0.49, 0.081, 0.16), slate, 0.005, 0.003)
            for sk in range(4):
                box(
                    "Module slash",
                    (x - 0.14 + 0.049 * sk, y - 0.315 * s, 0.40),
                    (0.012, 0.006, 0.084),
                    lamp if sk < 2 else rail,
                    rot=(0, 0.4, 0),
                )
    x = cx + 7.95 * s
    box("Portal", (x, cy, 2.15), (0.18, 17, 4.3), slate, 0.03, 0.01)
    for j in range(-7, 7):
        y = cy + (j + 0.5) * 1.4
        box("Door section", (x - s * 0.14, y, 1.05), (0.081, 1.37, 2.1), panel, 0.025, 0.01)
        box("Vision glass", (x - s * 0.19, y, 1.47), (0.042, 1.19, 1.07), visor, 0.014, 0.007)
        box("Belt", (x - s * 0.215, y, 0.82), (0.025, 1.19, 0.018), rail)
        box("Pier", (x - s * 0.21, y + 0.69, 0.96), (0.14, 0.114, 1.92), gun, 0.015, 0.005)
        if j % 2:
            box("Batten", (x - s * 0.29, y + 0.69, 1.09), (0.055, 0.043, 1.68), lamp, 0.009, 0.005)
for i in range(-8, 8):
    x = cx + i * 1.56
    y = cy + 4.92
    box("Soffit", (x, y, 2.98), (1.55, 1.86, 0.21), slate, 0.02, 0.01)
    box("Skylight", (x, y, 2.855), (1.34, 1.71, 0.055), lamp, 0.056, 0.015)

c = lights


def soft(name, offset, look, power, sx, sy, col, shape="RECTANGLE"):
    dat = bpy.data.lights.new(name, "AREA")
    dat.energy = power
    dat.color = col
    dat.shape = shape
    dat.size = sx
    if shape == "RECTANGLE":
        dat.size_y = sy
    o = obj(name, dat, mid + Vector(offset))
    o.rotation_euler = (mid + Vector(look) - o.location).to_track_quat("-Z", "Y").to_euler()
    return o


soft("Northlight", (-3.6, 2.4, 5.8), (-0.5, 0, 0), 680, 6, 4, (0.73, 0.87, 1.0))
soft("Soft key", (3.9, -1.4, 4.8), (0.2, 0, 0), 490, 4.8, 2.5, (1, 0.87, 0.73))
soft("Rim / rear", (-5, 3.65, 1.73), (0.2, 0, 0), 255, 0.52, 7.3, (0.48, 0.76, 1.0))
soft("Rim / right", (1.92, 4.8, 2.04), (-1, 0, 0), 275, 4.3, 0.4, (0.55, 0.83, 1.0))
soft("Strip / side", (-1.4, -4.74, 1.61), (1, 0, 0), 145, 5.2, 0.29, (0.85, 0.94, 1.0))
soft("Warm separation", (4.6, 3.3, 0.97), (1, 0, 0), 130, 3, 0.35, (1.0, 0.68, 0.38))
for n in faults:
    x, y, z, phi = positions[n]
    for d in (0, pi):
        ld = bpy.data.lights.new("Diagnostic accent", "POINT")
        ld.energy = 0.065
        ld.color = (1, 0.115, 0.016)
        ld.shadow_soft_size = 0.034
        obj("Diagnostic accent", ld, (x + 0.155 * cos(d), y + 0.155 * sin(d), 0.054))
# All camera setups remain editable in the source scene.
c = cams


def camera(name, eye, at, focal, fstop, focus=None, shift=(0, 0)):
    data = bpy.data.cameras.new(name)
    data.lens = focal
    data.clip_start = 0.008
    data.clip_end = 150.0
    data.sensor_width = 36.0
    data.shift_x, data.shift_y = shift
    p, q = Vector(eye), Vector(at)
    o = obj(name, data, p)
    o.rotation_euler = (q - p).to_track_quat("-Z", "Y").to_euler()
    if fstop:
        data.dof.use_dof = True
        data.dof.aperture_fstop = fstop
        data.dof.aperture_blades = 8
        data.dof.focus_distance = (p - Vector(focus if focus is not None else at)).length
    return o


fidx = faults[0]
p = Vector(positions[fidx][:3])
lenses = {
    "Fleet": camera("Fleet", mid + Vector((3.04, -7.45, 8.1)), mid, 31, 0, shift=(0, -0.03)),
    "Oblique": camera(
        "Oblique",
        p + Vector((0.61, -0.63, 0.244)),
        p + Vector((0, 0, 0.011)),
        46,
        8.0,
        p + Vector((0.055, -0.035, 0.025)),
        (-0.113, 0.013),
    ),
    "Detail": camera(
        "Detail",
        p + Vector((0.40, -0.49, 0.45)),
        p + Vector((0, 0, 0.013)),
        43,
        10.5,
        p + Vector((0.02, -0.031, 0.041)),
        (-0.14, 0.01),
    ),
    "Portrait": camera(
        "Portrait",
        p + Vector((0.55, -0.68, 0.50)),
        p + Vector((0, 0, 0.01)),
        37,
        6.0,
        p + Vector((0.04, -0.035, 0.025)),
        (0, 0.15),
    ),
    "Hero": camera(
        "Hero",
        p + Vector((0.455, -0.62, 0.214)),
        p + Vector((0, 0, 0.01)),
        38,
        5.7,
        p + Vector((0.052, -0.03, 0.025)),
        (-0.145, 0.008),
    ),
    "Overlook": camera("Overlook", mid + Vector((2.0, -5.47, 2.95)), mid, 19, 0, shift=(0.03, -0.059)),
    "Launch": camera(
        "Launch",
        p + Vector((0.705, -0.463, 0.419)),
        p + Vector((0, 0, 0.02)),
        43,
        5.7,
        p + Vector((0.025, -0.02, 0.018)),
        (0.158, -0.032),
    ),
    "Array": camera(
        "Array", p + Vector((1.24, -1.60, 1.90)), p + Vector((0, 0, 0.03)), 49, 3.4, p, (0, 0.02)
    ),
    "Plan": camera("Plan", mid + Vector((0, -2.15, 8.25)), mid, 24, 0),
}
scene.camera = lenses["Hero"]
scene["provenance"] = (
    "KineTape | Simulated MuJoCo frame %.4f s. Orange marks diagnostic labels. Shell, lighting and set are illustrative."
    % pose["time_s"]
)
scene["data_json"] = json.dumps(pose, ensure_ascii=False)
notes = bpy.data.texts.new("README / KineTape")
notes.write(
    scene["provenance"] + "\n\n"
    "Select a camera and press Ctrl + Numpad 0. Use 2160 x 3840 for Portrait.\n"
    "For the Fleet shot, enable collection 07 in both viewport and render.\n"
    "Trails integrate the previous 0.8 s of simulated longitudinal speeds,\n"
    "clipped at the next car. These and the orange labels are editorial.\n\n"
    + json.dumps(pose, ensure_ascii=False, indent=2)
)
scene.use_nodes = True
nt = scene.node_tree
nt.nodes.clear()
layernode = nt.nodes.new("CompositorNodeRLayers")
layernode.location = (-400, 0)
glow = nt.nodes.new("CompositorNodeGlare")
glow.glare_type = "FOG_GLOW"
glow.quality = "HIGH"
glow.inputs["Threshold"].default_value = 1.1
glow.inputs["Strength"].default_value = 0.28
glow.inputs["Size"].default_value = 0.27
glow.location = (-60, 0)
dst = nt.nodes.new("CompositorNodeComposite")
dst.location = (270, 0)
nt.links.new(layernode.outputs["Image"], glow.inputs["Image"])
nt.links.new(glow.outputs["Image"], dst.inputs["Image"])
bpy.context.preferences.filepaths.save_version = 0
if args.save:
    for screen in bpy.data.screens:
        for a in screen.areas:
            if a.type == "VIEW_3D":
                a.spaces.active.region_3d.view_perspective = "CAMERA"
                a.spaces.active.overlay.show_overlays = False
                a.spaces.active.shading.color_type = "MATERIAL"
    scene.render.filepath = "//KineTape-Hero.png"
    bpy.ops.wm.save_as_mainfile(
        filepath=str((args.out / "KineTape-Studio.blend").resolve()), compress=True
    )
for name in ([] if args.build_only else args.names):
    scene.camera = lenses[name]
    traces.hide_viewport = traces.hide_render = name not in ("Fleet", "Plan", "Overlook")
    dims = (args.size, round(args.size * 9 / 16))
    scene.render.resolution_x, scene.render.resolution_y = dims[::-1] if name == "Portrait" else dims
    scene.render.filepath = str((args.out / ("KineTape-" + name + ".png")).resolve())
    print("Rendering", name, flush=True)
    bpy.ops.render.render(write_still=True)
