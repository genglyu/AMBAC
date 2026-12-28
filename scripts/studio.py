"""Render the static CAD study. Run with Blender in background mode."""

import argparse
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector

ROOT = Path(__file__).resolve().parents[1]
FOLDER = ROOT / "results" / "origin" / "model"
SHOTS = {
    # azimuth, elevation, aim point in Blender coordinates, vertical FOV in m, aspect
    "threequarter": (-26, 9.5, (0, 0, 9.56), 21.65, 0.88),
    "front": (0, 0, (0, 0, 9.57), 20.9, 0.76),
    "overview": (28, 4.5, (0, 0, 9.56), 21.45, 0.84),
    "reverse": (142, 10, (0, 0, 9.64), 21.37, 0.88),
    "head": (-25, 4.8, (0, -0.27, 16.39), 4.7, 1.54),
    "equipment": (33, 3.3, (0.08, -0.42, 12.84), 14.35, 0.983),
    "shoulder": (168, 8, (0, 1, 15.30), 8.68, 1.20),
    "underside": (123, -41, (0, -0.14, 2.47), 7.71, 1.25),
    "shield": (53, 1.6, (0.11, -0.41, 9.52), 21.05, 0.833),
    "leg": (-52, 4.3, (-0.74, -0.09, 4.3), 9.21, 0.84),
}


def aim(obj, where):
    obj.rotation_euler = (Vector(where) - obj.location).to_track_quat("-Z", "Y").to_euler()


def light(name, location, target, watt, size, color):
    lamp = bpy.data.lights.new(name=name, type="AREA")
    lamp.energy = watt
    lamp.shape = "DISK"
    lamp.size = size
    lamp.color = color
    obj = bpy.data.objects.new(name, lamp)
    bpy.context.collection.objects.link(obj)
    obj.location = location
    aim(obj, target)


def main(args):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    base = "RX-78-02-middle" if args.middle else "RX-78-02"
    prefix = "middle-" if args.middle else ""
    bpy.ops.import_scene.gltf(filepath=str(FOLDER / (base + ".glb")), import_shading="NORMALS")
    model = bpy.context.selected_objects[0]
    assert model.type == "MESH" and len(model.data.polygons) > 60_000
    model.name = "RX-78-02   /   Static design study"
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.samples = args.samples
    scene.cycles.max_bounces = 4
    scene.cycles.use_denoising = True
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.adaptive_threshold = 0.024
    scene.cycles.device = "CPU"
    if args.optix:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        prefs.compute_device_type = "OPTIX"
        prefs.get_devices()
        for device in prefs.devices:
            device.use = device.type == "OPTIX"
        if any(d.use for d in prefs.devices):
            scene.cycles.device = "GPU"
    scene.world = bpy.data.worlds.new("Diffusion")
    scene.world.use_nodes = True
    scene.world.node_tree.nodes.get("Background").inputs[0].default_value = (0.264, 0.355, 0.509, 1)
    scene.world.node_tree.nodes.get("Background").inputs[1].default_value = 0.46
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    scene.view_settings.exposure = -0.27
    bpy.ops.mesh.primitive_plane_add(size=2000, location=(0, 0, -0.016))
    floor = bpy.context.object
    floor.name = "Seamless floor"
    mat = bpy.data.materials.new("Slate")
    mat.use_nodes = True
    mat.node_tree.nodes.get("Principled BSDF").inputs["Base Color"].default_value = (
        0.049,
        0.069,
        0.102,
        1,
    )
    mat.node_tree.nodes.get("Principled BSDF").inputs["Roughness"].default_value = 0.68
    floor.data.materials.append(mat)
    light("Key", (-8, -13, 24), (0, 0, 11), 6034, 9, (1, 0.933, 0.846))
    light("Bounce", (12, -9, 14), (0, 0, 10), 1790, 10, (0.773, 0.889, 1))
    light("Strip", (2, 9, 19), (0, 0, 12), 5294, 8, (0.791, 0.892, 1))
    light("Rim", (-14, 5, 12), (0, 0, 9), 2450, 8, (0.85, 0.935, 1))
    light("Boots", (3, -6, 5), (0, 0, 3), 529, 9, (0.865, 0.933, 1))
    bpy.ops.object.camera_add()
    cam = bpy.context.object
    scene.camera = cam
    cam.data.type = "ORTHO"
    scene.render.image_settings.file_format = "PNG"
    scene.render.resolution_percentage = 100
    bpy.context.preferences.filepaths.save_version = 0
    dest = Path(args.out).resolve()
    dest.mkdir(parents=True, exist_ok=True)
    for shot in args.shots:
        az, el, p, height, ratio = SHOTS[shot]
        az, el = math.radians(az), math.radians(el)
        cam.location = (
            Vector(p)
            + Vector((math.sin(az) * math.cos(el), -math.cos(az) * math.cos(el), math.sin(el))) * 58
        )
        aim(cam, p)
        cam.data.ortho_scale = height * max(1, ratio)
        floor.hide_render = el < 0.03
        scene.render.resolution_y = args.size
        scene.render.resolution_x = round(args.size * ratio)
        scene.render.filepath = str(dest / (prefix + shot + ".png"))
        if args.blend and shot == "overview":
            scene.render.filepath = "//" + prefix + "overview.png"
            bpy.ops.wm.save_as_mainfile(filepath=str(dest / (base + ".blend")), compress=True)
            scene.render.filepath = str(dest / (prefix + shot + ".png"))
        bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default=FOLDER)
    parser.add_argument("--middle", action="store_true")
    parser.add_argument("--blend", action="store_true")
    parser.add_argument("--optix", action="store_true")
    parser.add_argument("--size", type=int, default=1800)
    parser.add_argument("--samples", type=int, default=40)
    parser.add_argument("shots", nargs="+", choices=SHOTS)
    main(parser.parse_args(sys.argv[sys.argv.index("--") + 1 :]))
