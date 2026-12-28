# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

"""studio.py: a small photo studio in Blender: materials, lamps, floor and camera. One unit of the scene is 100 mm."""
import math

import bpy                      # first: it brings bmesh and mathutils along
import bmesh
import numpy as np
from mathutils import Vector

SCALE = 0.01                    # scene units for each millimeter

# What the robot is made of: color, share of metal, roughness. grain: height of a fine structure, bevel: how wide a
# sharp edge catches the light, both in scene units.
SURFACES = {
    "anodized": dict(color=(0.62, 0.635, 0.65), metal=1.0, rough=0.34, grain=0.00006, grain_size=500.0),
    "machined": dict(color=(0.72, 0.725, 0.73), metal=1.0, rough=0.22),
    "drive": dict(color=(0.018, 0.019, 0.021), metal=0.55, rough=0.36, bevel=0.006),
    "hub": dict(color=(0.60, 0.61, 0.62), metal=1.0, rough=0.26),
    "nylon": dict(color=(0.020, 0.021, 0.023), rough=0.62, grain=0.0009, grain_size=260.0, bevel=0.004),
    "tpu": dict(color=(0.030, 0.031, 0.034), rough=0.55, grain=0.0009, grain_size=260.0, bevel=0.004),
    "sole": dict(color=(0.012, 0.012, 0.013), rough=0.48, bevel=0.006),
    "steel": dict(color=(0.55, 0.55, 0.56), metal=1.0, rough=0.14),
    "spring": dict(color=(0.42, 0.42, 0.43), metal=1.0, rough=0.25),
    "screw": dict(color=(0.035, 0.035, 0.038), metal=0.9, rough=0.34),
    "bronze": dict(color=(0.32, 0.22, 0.13), metal=0.9, rough=0.42),
    "urethane": dict(color=(0.72, 0.13, 0.015), rough=0.30, soft=0.25),
    "plastic": dict(color=(0.55, 0.53, 0.47), rough=0.45),
    "plug": dict(color=(0.83, 0.47, 0.012), rough=0.42),
    "clamp": dict(color=(0.60, 0.60, 0.58), rough=0.25),
    "board": dict(color=(0.012, 0.075, 0.035), rough=0.35),
    "cable black": dict(color=(0.013, 0.013, 0.014), rough=0.42, bevel=0),
    "cable blue": dict(color=(0.045, 0.13, 0.30), rough=0.42, bevel=0),
    "cable red": dict(color=(0.42, 0.018, 0.014), rough=0.42, bevel=0),
    "eye": dict(color=(0.06, 0.018, 0.006), rough=0.05, coat=1.0, bevel=0),
    "iris": dict(color=(0.85, 0.27, 0.02), rough=0.05, coat=1.0, bevel=0),
    "pupil": dict(color=(0.004, 0.003, 0.003), rough=0.04, coat=1.0, bevel=0),
    "highlight": dict(color=(1.0, 1.0, 1.0), rough=0.1, bevel=0),
    "black": dict(color=(0.022, 0.023, 0.025), rough=0.42, bevel=0.006),          # painted
    "red": dict(color=(0.55, 0.012, 0.008), rough=0.28, coat=0.3, bevel=0.02),
    "yellow": dict(color=(0.80, 0.42, 0.004), rough=0.5, bevel=0.01),
    "insulator": dict(color=(0.23, 0.028, 0.012), rough=0.35, bevel=0.01),
    "frosted": dict(color=(0.75, 0.80, 0.80), rough=0.6, soft=0.2, bevel=0),
    "cell": dict(color=(0.50, 0.50, 0.51), metal=1.0, rough=0.24, bevel=0.004),
    "inside": dict(color=(0.012, 0.012, 0.013), rough=0.7, bevel=0),            # behind the opened skin
}


def fresh(size, samples, threads=0, clear=False):
    """An empty scene. clear: the picture has no background."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    s = bpy.context.scene
    s.render.engine, s.cycles.device, s.cycles.samples = "CYCLES", "CPU", samples
    s.cycles.use_adaptive_sampling, s.cycles.adaptive_threshold = True, 0.02
    s.cycles.use_denoising, s.cycles.denoiser = True, "OPENIMAGEDENOISE"
    s.cycles.max_bounces, s.cycles.diffuse_bounces, s.cycles.glossy_bounces = 6, 2, 4
    s.cycles.caustics_reflective = s.cycles.caustics_refractive = False
    s.render.resolution_x, s.render.resolution_y = size
    s.render.film_transparent = clear
    s.view_settings.view_transform, s.view_settings.look = "AgX", "AgX - Medium High Contrast"
    if threads:
        s.render.threads_mode, s.render.threads = "FIXED", threads
    s.world = bpy.data.worlds.new("world")
    s.world.use_nodes = True
    return s


def surface(name, color=None, metal=0.0, rough=0.5, grain=0.0, grain_size=900.0, bevel=0.0025, coat=0.0, soft=0.0):
    """A material by its name in SURFACES, or a new one."""
    m = bpy.data.materials.get(name)
    if m:
        return m
    if color is None and name.startswith("#"):                          # a color as boards.py names it, "#d2d1c7 metal"
        parts = [int(name[k:k + 2], 16) / 255 for k in (1, 3, 5)]
        color = [c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4 for c in parts]
        metal, rough, bevel = (1.0, 0.3, 0) if name.endswith("metal") else (0.0, 0.42, 0)
    elif color is None:
        return surface(name, **SURFACES[name])
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nodes, links = m.node_tree.nodes, m.node_tree.links
    p = nodes["Principled BSDF"]
    p.inputs["Base Color"].default_value = (*color, 1.0)
    p.inputs["Metallic"].default_value = metal
    p.inputs["Roughness"].default_value = rough
    p.inputs["Coat Weight"].default_value = coat
    if soft:
        p.inputs["Subsurface Weight"].default_value = soft
        p.inputs["Subsurface Radius"].default_value = (0.05, 0.02, 0.01)
    normal = None
    if bevel:
        edge = nodes.new("ShaderNodeBevel")
        edge.samples = 4
        edge.inputs["Radius"].default_value = bevel
        normal = edge.outputs["Normal"]
    if grain:
        where, noise, bump = (nodes.new(f"ShaderNode{n}") for n in ("TexCoord", "TexNoise", "Bump"))
        noise.inputs["Scale"].default_value, noise.inputs["Detail"].default_value = grain_size, 2.0
        bump.inputs["Strength"].default_value, bump.inputs["Distance"].default_value = 1.0, grain
        links.new(where.outputs["Object"], noise.inputs["Vector"])
        links.new(noise.outputs["Fac"], bump.inputs["Height"])
        if normal:
            links.new(normal, bump.inputs["Normal"])
        normal = bump.outputs["Normal"]
    if normal:
        links.new(normal, p.inputs["Normal"])
    return m


def wood(name="wood", light=(0.52, 0.34, 0.19), dark=(0.36, 0.21, 0.10)):
    """Birch plywood, its grain along y."""
    m = surface(name, light, rough=0.55, bevel=0.01)
    nodes, links = m.node_tree.nodes, m.node_tree.links
    where, stretch, noise, ramp = (nodes.new(f"ShaderNode{n}") for n in ("TexCoord", "Mapping", "TexNoise", "ValToRGB"))
    stretch.inputs["Scale"].default_value = 3.0, 0.16, 3.0
    noise.inputs["Scale"].default_value, noise.inputs["Detail"].default_value = 1.6, 6.0
    ramp.color_ramp.elements[0].color, ramp.color_ramp.elements[1].color = (*dark, 1.0), (*light, 1.0)
    ramp.color_ramp.elements[0].position, ramp.color_ramp.elements[1].position = 0.32, 0.62
    links.new(where.outputs["Object"], stretch.inputs["Vector"])
    links.new(stretch.outputs["Vector"], noise.inputs["Vector"])
    links.new(noise.outputs["Fac"], ramp.inputs["Fac"])
    links.new(ramp.outputs["Color"], nodes["Principled BSDF"].inputs["Base Color"])
    return m


def sheet(name="sheet"):
    """Thin clear plastic: light goes straight through, only its surface mirrors."""
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nodes, links = m.node_tree.nodes, m.node_tree.links
    through, mirror, both, share = (nodes.new(f"ShaderNode{n}") for n in ("BsdfTransparent", "BsdfAnisotropic",
                                                                         "MixShader", "Fresnel"))
    through.inputs["Color"].default_value = 0.93, 0.95, 0.95, 1.0
    mirror.inputs["Roughness"].default_value, share.inputs["IOR"].default_value = 0.03, 1.45
    links.new(share.outputs["Fac"], both.inputs["Fac"])
    links.new(through.outputs["BSDF"], both.inputs[1])
    links.new(mirror.outputs["BSDF"], both.inputs[2])
    links.new(both.outputs["Shader"], nodes["Material Output"].inputs["Surface"])
    return m


def painted(name, picture, rough=0.62, bump=0.012, specular=0.35):
    """A material from a picture, dark on its back. bump: how deep the dark places are, in scene units."""
    m = bpy.data.materials.get(name)
    if m:
        return m
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nodes, links = m.node_tree.nodes, m.node_tree.links
    p = nodes["Principled BSDF"]
    p.inputs["Roughness"].default_value = rough
    p.inputs["Specular IOR Level"].default_value = specular
    image = nodes.new("ShaderNodeTexImage")
    image.image = bpy.data.images.load(str(picture), check_existing=True)
    image.interpolation = "Cubic"
    links.new(image.outputs["Color"], p.inputs["Base Color"])
    side, dark, both = (nodes.new(f"ShaderNode{n}") for n in ("NewGeometry", "BsdfDiffuse", "MixShader"))
    dark.inputs["Color"].default_value = (*SURFACES["inside"]["color"], 1.0)
    links.new(side.outputs["Backfacing"], both.inputs["Fac"])
    links.new(p.outputs["BSDF"], both.inputs[1])
    links.new(dark.outputs["BSDF"], both.inputs[2])
    links.new(both.outputs["Shader"], nodes["Material Output"].inputs["Surface"])
    if bump:
        gray, relief = nodes.new("ShaderNodeRGBToBW"), nodes.new("ShaderNodeBump")
        relief.inputs["Strength"].default_value, relief.inputs["Distance"].default_value = 1.0, bump
        links.new(image.outputs["Color"], gray.inputs["Color"])
        links.new(gray.outputs["Val"], relief.inputs["Height"])
        links.new(relief.outputs["Normal"], p.inputs["Normal"])
    return m


def put(name, points, triangles, materials, which=None, uv=None, degrees=26.0):
    """A net in the scene. points in scene units, which: the material of each triangle, uv: a corner in the picture for
    each point, degrees: from which angle on an edge stays sharp."""
    points, triangles = np.asarray(points, np.float32), np.asarray(triangles, np.int32)
    mesh = bpy.data.meshes.new(name)
    mesh.vertices.add(len(points))
    mesh.vertices.foreach_set("co", points.ravel())
    mesh.loops.add(3 * len(triangles))
    mesh.loops.foreach_set("vertex_index", triangles.ravel())
    mesh.polygons.add(len(triangles))
    mesh.polygons.foreach_set("loop_start", np.arange(0, 3 * len(triangles), 3, dtype=np.int32))
    if uv is not None:
        corners = np.asarray(uv, np.float32)[triangles.ravel()].copy()
        corners[:, 1] = 1 - corners[:, 1]                               # MuJoCo counts from above, Blender from below
        mesh.uv_layers.new(name="uv").data.foreach_set("uv", corners.ravel())
    for m in materials:
        mesh.materials.append(m if isinstance(m, bpy.types.Material) else surface(m))
    if which is not None:
        mesh.polygons.foreach_set("material_index", np.asarray(which, np.int32))
    mesh.update(calc_edges=True)
    mesh.validate()
    net = bmesh.new()
    net.from_mesh(mesh)
    bmesh.ops.remove_doubles(net, verts=net.verts, dist=1e-5)
    net.to_mesh(mesh)
    net.free()
    mesh.polygons.foreach_set("use_smooth", np.ones(len(mesh.polygons), bool))
    mesh.set_sharp_from_angle(angle=math.radians(degrees))
    return shown(name, mesh)


def shown(name, data):
    thing = bpy.data.objects.new(name, data)
    bpy.context.scene.collection.objects.link(thing)
    return thing


def aim(thing, at, to):
    thing.location = at
    thing.rotation_euler = (Vector(to) - Vector(at)).to_track_quat("-Z", "Y").to_euler()
    return thing


def area(at, to, size, watts, color=(1, 1, 1), fade=None):
    """A square lamp. fade (dark, bright): brighter from one side to the other, so that flat metal shows a gradient."""
    data = bpy.data.lights.new("area", "AREA")
    data.energy, data.color, data.size = watts, color, size
    if fade:
        data.use_nodes = True
        nodes, links = data.node_tree.nodes, data.node_tree.links
        where, split, spread = (nodes.new(f"ShaderNode{n}") for n in ("NewGeometry", "SeparateXYZ", "MapRange"))
        spread.inputs["To Min"].default_value, spread.inputs["To Max"].default_value = fade
        links.new(where.outputs["Parametric"], split.inputs["Vector"])
        links.new(split.outputs[0], spread.inputs["Value"])
        links.new(spread.outputs["Result"], nodes["Emission"].inputs["Strength"])
    return aim(shown("area", data), at, to)


def spot(at, to, degrees, watts, color=(1, 1, 1), size=2.0):
    data = bpy.data.lights.new("spot", "SPOT")
    data.energy, data.color, data.spot_size, data.spot_blend = watts, color, math.radians(degrees), 1.0
    data.shadow_soft_size = size
    return aim(shown("spot", data), at, to)


def camera(at, to, lens):
    data = bpy.data.cameras.new("camera")
    data.lens, data.sensor_width, data.clip_end = lens, 36.0, 1000.0
    bpy.context.scene.camera = aim(shown("camera", data), at, to)


def world(top, bottom=None, strength=1.0):
    """Light from all around. top and bottom: its colors above and below."""
    nodes, links = bpy.context.scene.world.node_tree.nodes, bpy.context.scene.world.node_tree.links
    back = nodes["Background"]
    back.inputs["Strength"].default_value = strength
    back.inputs["Color"].default_value = (*top, 1.0)
    if bottom is None:
        return
    kinds = "TexCoord", "SeparateXYZ", "MapRange", "ValToRGB"
    where, split, move, ramp = (nodes.new(f"ShaderNode{n}") for n in kinds)
    move.inputs["From Min"].default_value, move.inputs["From Max"].default_value = -1.0, 1.0
    ramp.color_ramp.elements[0].color, ramp.color_ramp.elements[1].color = (*bottom, 1.0), (*top, 1.0)
    links.new(where.outputs["Generated"], split.inputs["Vector"])
    links.new(split.outputs["Z"], move.inputs["Value"])
    links.new(move.outputs["Result"], ramp.inputs["Fac"])
    links.new(ramp.outputs["Color"], back.inputs["Color"])


def floor(z=0.0, color=(0.8, 0.8, 0.8), rough=0.6, catcher=True):
    """A flat floor. catcher: only the shadows on it are in the picture."""
    s = 200.0
    thing = put("floor", [(-s, -s, z), (s, -s, z), (s, s, z), (-s, s, z)], [(0, 1, 2), (0, 2, 3)],
                [surface("floor", color, rough=rough, bevel=0)])
    thing.is_shadow_catcher = catcher
    return thing


def bowl(color, z=0.0, flat=26.0, curve=26.0, height=60.0, around=96):
    """A dark floor that rises to a wall in a wide curve all around: the picture has no horizon."""
    arc = [(flat + curve * math.sin(a), curve * (1 - math.cos(a))) for a in np.linspace(0, math.pi / 2, 24)]
    profile = [(r, 0.0) for r in np.linspace(0.0, flat, 8)[:-1]] + arc + [(flat + curve, height)]
    turns = np.linspace(0, 2 * math.pi, around, endpoint=False)
    points = np.array([(r * math.cos(a), r * math.sin(a), h + z) for r, h in profile for a in turns], np.float32)

    def n(i, j):
        return i * around + j % around

    faces = [f for i in range(len(profile) - 1) for j in range(around)
             for f in ((n(i, j), n(i + 1, j), n(i + 1, j + 1)), (n(i, j), n(i + 1, j + 1), n(i, j + 1)))]
    mesh = bpy.data.meshes.new("bowl")
    mesh.from_pydata(points.tolist(), [], faces)
    mesh.polygons.foreach_set("use_smooth", np.ones(len(faces), bool))
    mesh.materials.append(surface("bowl", color, rough=0.8, bevel=0))
    return shown("bowl", mesh)


def group(lamp):
    """The lamp lights nothing but what is put into the group that comes back."""
    lamp.light_linking.receiver_collection = bpy.data.collections.new("lit")
    return lamp.light_linking.receiver_collection


def shoot(path):
    """Takes the picture as a PNG."""
    r = bpy.context.scene.render
    r.image_settings.file_format = "PNG"
    r.image_settings.color_mode = "RGBA" if r.film_transparent else "RGB"
    r.filepath = str(path)
    bpy.ops.render.render(write_still=True)
