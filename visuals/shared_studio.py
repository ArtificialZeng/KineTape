"""Render the shared-control single-fault study in Blender 4.5 LTS."""

import argparse
import json
from math import pi, cos, sin
from pathlib import Path
import runpy
import sys

import bpy
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Vector

script = Path(__file__).resolve()
data = script.parents[1] / "results"
ap = argparse.ArgumentParser()
ap.add_argument("--out", type=Path, required=True)
ap.add_argument("--size", type=int, default=1280)
ap.add_argument("--samples", type=int, default=12)
ap.add_argument("--save", action="store_true")
ap.add_argument("--cpu", action="store_true")
ap.add_argument("--names", nargs="+", default=["Shared", "SharedPortrait"])
args = ap.parse_args(sys.argv[sys.argv.index("--") + 1 :])
argv = sys.argv
try:
    sys.argv = [
        "blender",
        "--",
        "--build-only",
        "--pose",
        str(data / "shared_scene.json"),
        "--out",
        str(args.out),
        "--size",
        str(args.size),
        "--samples",
        str(args.samples),
    ]
    if args.cpu:
        sys.argv.append("--cpu")
    studio = runpy.run_path(str(script.with_name("fleet_studio.py")))
finally:
    sys.argv = argv

scene = studio["scene"]
pose = studio["pose"]
positions = pose["positions"]
fault = pose["faults"][0]
assert pose["faults"] == [19]
book = json.loads((data / "shared_book.json").read_text())
schedule = book["schedule"]
assert len(schedule) == 24 and all(len(row) == 64 and set(row) == {0, 1} for row in schedule)
codes = list(zip(*schedule))
groups = list(dict.fromkeys(codes))
assert len(groups) == 8 and all(codes.count(code) == 8 for code in groups)
selected = [i for i in range(64) if codes[i] == codes[fault]]
scene.name = "KineTape / Shared commands"
scene["schedule_json"] = json.dumps(schedule)
scene["selected_group"] = selected
mid = studio["mid"]
camera = studio["camera"]
material = studio["material"]
stage = studio["layer"]("08 / Command rings")
studio["markers"].hide_render = studio["markers"].hide_viewport = True
studio["traces"].hide_render = studio["traces"].hide_viewport = True
scene.view_settings.exposure = -0.71
for fixture in studio["shell"].objects:
    if fixture.name.startswith("Batten") and fixture.location.x < mid.x - 6.0:
        fixture.visible_camera = False
for mark in studio["stage"].objects:
    if mark.name.startswith("Etching / "):
        mark.hide_render = True
    if mark.name.startswith("Route / offset"):
        mark.hide_render = True


# Four levels per ring. Indices 0 and 1 indicate low and high commands.
def palette(label, color, lamp):
    return [
        material(label + " / " + name, color, 0.23, 0.21, em=k * lamp)
        for name, k in [("low", 0.073), ("high", 1.0), ("edge", 0.72), ("start", 1.55)]
    ]


regular = [studio["track"], studio["paint"], studio["track"], studio["paint"]]
peers = palette("Matching commands", (0.002, 0.62, 0.93), 5.6)
exception = palette("Speed cap", (1, 0.123, 0.003), 11.3)
cars = {o["agent_id"]: o for o in studio["fleet"].objects if "agent_id" in o}
for i, (x, y, z, yaw) in enumerate(positions):
    special = i == fault
    peer = i in selected
    mats = exception if special else peers if peer else regular
    r = 0.246 if special else 0.233 if peer else 0.199
    width = 0.029 if special else 0.019 if peer else 0.009
    verts, faces, indices = [], [], []

    def band(start, end, radius, thickness, k, steps):
        for j in range(steps + 1):
            a = start + (end - start) * j / steps
            m = len(verts)
            for d in (radius - thickness / 2, radius + thickness / 2):
                verts.append((d * cos(a), d * sin(a), 0.0015))
            if j:
                faces.append((m - 2, m, m + 1, m - 1))
                indices.append(k)

    # Zero degrees points in the direction of travel. Time runs clockwise.
    unit = 2 * pi / len(codes[i])
    for j, bit in enumerate(codes[i]):
        band(-(j + 0.088) * unit, -(j + 0.912) * unit, r, width, bit, 6)
    if peer:
        band(-0.052, 0.052 - 2 * pi, r - 0.027, 0.007 if special else 0.0045, 2, 120)
        band(0.018, -0.018, r + 0.005, width + 0.017, 3, 4)
        for j in range(1, 4):
            a = -j * pi / 2
            band(a + 0.015, a - 0.015, r + 0.014, 0.009, 2, 4)
    mesh = bpy.data.meshes.new("Command sequence %02d" % i)
    mesh.from_pydata(verts, [], faces)
    for mat in mats:
        mesh.materials.append(mat)
    for face, k in zip(mesh.polygons, indices):
        face.material_index = k
    mesh.update()
    ring = studio["obj"]("Control / %02d" % i, mesh, (x, y, 0), (0, 0, yaw), stage)
    ring["code"] = "".join(map(str, codes[i]))
    ring["matches_19"] = peer
    cars[i]["command_group"] = groups.index(codes[i])
    if peer:
        for a in range(6):
            angle = a * pi / 3
            ld = bpy.data.lights.new("Reflected signal", "POINT")
            ld.energy = 0.26 if special else 0.072
            ld.color = (1, 0.13, 0.003) if special else (0.004, 0.61, 1)
            ld.shadow_soft_size = 0.055
            studio["obj"](
                "Signal wash", ld, (x + 0.202 * cos(angle), y + 0.202 * sin(angle), 0.042), group=stage
            )

# Native compositor falloff leaves the side of the photograph available for copy.
nt = scene.node_tree
dst = studio["dst"]
glow = studio["glow"]
glow.inputs["Strength"].default_value = 0.46
glow.inputs["Size"].default_value = 0.36
tex = bpy.data.textures.new("Editorial gradient", type="BLEND")
tex.progression = "LINEAR"
t = nt.nodes.new("CompositorNodeTexture")
t.texture = tex
t.location = (-360, -200)
ramp = nt.nodes.new("CompositorNodeValToRGB")
ramp.location = (-75, -170)
cr = ramp.color_ramp
cr.interpolation = "EASE"
cr.elements[0].color = (0.0001, 0.0001, 0.0001, 1)
cr.elements[1].color = (1, 1, 1, 1)
mix = nt.nodes.new("CompositorNodeMixRGB")
mix.location = (285, 0)
mix.inputs[1].default_value = (0.008, 0.016, 0.032, 1)
dst.location = (510, 0)
nt.links.new(t.outputs[0], ramp.inputs[0])
nt.links.new(ramp.outputs[0], mix.inputs[0])
nt.links.new(glow.outputs[0], mix.inputs[2])
nt.links.new(mix.outputs[0], dst.inputs["Image"])
views = {
    "Shared": camera("Shared", mid + Vector((2.65, -7.5, 8.07)), mid, 31, 0, shift=(-0.195, -0.036)),
    "SharedPortrait": camera(
        "SharedPortrait", mid + Vector((0.45, -5.3, 10.5)), mid, 33.7, 0, shift=(-0.018, -0.177)
    ),
}


def set_view(name, scene=scene):
    scene.camera = views[name]
    tex = scene.node_tree.nodes[t.name].texture
    cr = scene.node_tree.nodes[ramp.name].color_ramp
    vert = name.endswith("Portrait")
    dims = args.size, round(args.size * 9 / 16)
    scene.render.resolution_x, scene.render.resolution_y = dims[::-1] if vert else dims
    tex.use_flip_axis = "VERTICAL" if vert else "HORIZONTAL"
    cr.elements[0].position = 0.31 if vert else 0.24
    cr.elements[1].position = 0.418 if vert else 0.388
    bpy.context.view_layer.update()
    p = [
        world_to_camera_view(scene, scene.camera, Vector((x + dx, y + dy, z)))
        for x, y, _, _ in positions
        for dx in (-0.24, 0.24)
        for dy in (-0.24, 0.24)
        for z in (0, 0.15)
    ]
    if not all(0 < q.x < 1 and 0 < q.y < 1 and q.z > 0 for q in p):
        raise ValueError(f"Fleet outside frame in {name}")
    print(name, "extents", [(round(min(a), 4), round(max(a), 4)) for a in zip(*p)][:2], flush=True)


scene["provenance"] = (
    "Simulation tick %d (%.2fs). One speed cap shown in orange. Seven cyan rings show identical command sequences. Identical commands do not imply identical measured speeds."
    % (pose["tick"], pose["time_s"])
)
notes = studio["notes"]
notes.clear()
notes.write(
    scene["provenance"]
    + "\nControl rings run clockwise from the forward radial mark. Bright segments denote high-speed requests.\n\n"
    + json.dumps({"pose": pose, "schedule": schedule}, indent=2)
)
set_view("Shared")
if args.save:
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                area.spaces.active.region_3d.view_perspective = "CAMERA"
                area.spaces.active.overlay.show_overlays = False
                area.spaces.active.shading.color_type = "MATERIAL"
    scene.name = "Shared"
    scene.render.filepath = "//KineTape-Shared.png"
    portrait = scene.copy()
    portrait.name = "SharedPortrait"
    portrait.node_tree.nodes[t.name].texture = tex.copy()
    portrait.node_tree.nodes[studio["layernode"].name].scene = portrait
    portrait.render.filepath = "//KineTape-SharedPortrait.png"
    set_view("SharedPortrait", portrait)
    assert tex.use_flip_axis == "HORIZONTAL"
    assert scene.camera.name == "Shared"
    bpy.ops.wm.save_as_mainfile(
        filepath=str((args.out / "KineTape-Shared.blend").resolve()), compress=True
    )
for name in args.names:
    set_view(name)
    scene.render.filepath = str((args.out / ("KineTape-" + name + ".png")).resolve())
    bpy.ops.render.render(write_still=True)
