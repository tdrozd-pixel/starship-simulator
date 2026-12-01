"""Exports web/assets/models/{ship,booster}.glb from the third-party Blender model.

Source: "SpaceX Starship Block 3" (https://skfb.ly/pL7XY) by Clarence365, CC BY 4.0. The .blend is not in git;
put it at 3d_model/source/. Run from the repo root, with embedded scripts disabled (the file is third party):

  blender --background --factory-startup --disable-autoexec "3d_model/source/Starship Block 3 V4.blend" \
      --python tools/models/export_starship.py

Output frame: Blender axes equal the sim body axes (+x windward/heat shield, +z nose, metres, origin on the
centreline at the lowest point), which the glTF exporter turns into +Y up, body +y = -Z (web/js/frames.js).
The source file is never saved.

The Ship's engine bay (the bay_* nodes) is built by engine_bay.py next to this file. It is a visual estimate,
not SpaceX data.
"""

import math
import os
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector

sys.path.append(os.path.dirname(os.path.abspath(__file__)))
sys.dont_write_bytecode = True
import engine_bay  # noqa: E402

OUT_DIR = os.path.join(os.getcwd(), "web", "assets", "models")

SHIP_HEIGHT = 52.0                 # [m] HopperParams length
AXIS_X, AXIS_Y = 0.042, -0.030     # [model units] vehicle centreline, measured from the hull
SHIP_BASE_Z = 14.5389              # [model units] lowest point of the Ship (vacuum nozzle exits)
SHIP_TOP_Z = 25.14                 # [model units] nose tip
BOOSTER_BASE_Z = 0.0               # [model units]
SCALE = SHIP_HEIGHT / (SHIP_TOP_Z - SHIP_BASE_Z)  # [m per model unit], used for both vehicles

# Sim engine layout (HopperParams.hpp, web/js/engineLayout.js): ring radius [m], first azimuth [deg], step 120 deg.
SIM_RINGS = {"SL": (1.55, 90.0), "RV": (3.6, 150.0)}

SHIP_HULL = ["Starship Block 3 V4", "Cargo Door"]
SHIP_FLAPS = ["Foward Flap.002", "Foward Flap.003", "Aft Flaps.002", "Aft Flaps.003"]
SHIP_SL = ["Raptor 3", "Raptor 3.001", "Raptor 3.002"]
SHIP_RV = ["Raptor 3 Vaccum", "Raptor 3 Vaccum.001", "Raptor 3 Vaccum.002"]
BOOSTER_HULL = "Superheavy Block 3 V4"
BOOSTER_FINS = ["Grid Fin", "Grid Fin.001", "Grid Fin.002"]
BOOSTER_ENGINES = ["Raptor 3.%03d" % i for i in range(3, 16)]  # the outer 20 are part of the hull mesh

# Booster hull materials that make up the outer-ring engines and their plumbing (about 390k of the 455k triangles).
# Only these are decimated: collapsing edges on the skin cuts chords through it and the inner structure shows.
BOOSTER_PLUMBING = ("Material.204", "Material.499", "Material.498", "Material.202")

# Triangle targets.
SHIP_HULL_TRIS = 60000
SHIP_ENGINE_TRIS = 6000
BOOSTER_PLUMBING_TRIS = 120000
BOOSTER_ENGINE_TRIS = 3000

# Plain PBR replacements (linear RGB, metallic, roughness). The source uses procedural nodes that glTF cannot
# carry and its texture links are broken. Metallic is kept low because the viewer has no environment map.
PALETTE = {
    "steel": ((0.60, 0.60, 0.61), 1.0, 0.20),   # reflections come from the viewer's environment map
    "cryo": ((0.55, 0.57, 0.60), 1.0, 0.26),
    "tiles": ((0.014, 0.015, 0.017), 0.0, 0.48),
    "black": ((0.016, 0.016, 0.018), 0.2, 0.70),
    "engine_dark": ((0.040, 0.037, 0.035), 0.35, 0.50),
    "engine_metal": ((0.22, 0.19, 0.17), 0.80, 0.40),
    "light": ((0.62, 0.62, 0.63), 0.80, 0.40),
    **engine_bay.PALETTE,
}


def palette_key(name):
    """Maps a source material name to a palette entry. Decals (logo, serial number) become plain steel."""
    if name in ("Heatshield Tiles",):
        return "tiles"
    if name in ("Booster Heatshield", "Material.055", "Material.023", "Material.462"):
        return "black"
    if name.startswith("Cryo"):
        return "cryo"
    if name in ("Material.463", "Material.506"):
        return "light"
    source = bpy.data.materials.get(name)
    if source is None or source.node_tree is None:
        return "steel"
    if name in ("Material.511",):  # carried a third-party logo texture
        return "engine_dark"
    bsdf = next((n for n in source.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None)
    if bsdf is None:
        return "steel"
    value = sum(bsdf.inputs["Base Color"].default_value[:3]) / 3.0
    if value < 0.07:
        return "engine_dark"
    if value < 0.30:
        return "engine_metal"
    return "steel"


_materials = {}


def material(key):
    if key not in _materials:
        color, metallic, roughness = PALETTE[key]
        m = bpy.data.materials.new("pbr_" + key)
        m.use_nodes = True
        bsdf = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
        bsdf.inputs["Base Color"].default_value = (*color, 1.0)
        bsdf.inputs["Metallic"].default_value = metallic
        bsdf.inputs["Roughness"].default_value = roughness
        m.use_backface_culling = False
        _materials[key] = m
    return _materials[key]


def to_body(base_z):
    """Model world coordinates to sim body coordinates [m]: recentre, turn 180 deg so the heat shield is +x."""
    return Matrix.Scale(SCALE, 4) @ Matrix.Rotation(math.pi, 4, "Z") @ Matrix.Translation((-AXIS_X, -AXIS_Y, -base_z))


def baked_mesh(name, base_z, keep=None):
    """Evaluated (Geometry Nodes applied) copy of a source object, in body coordinates.
    `keep(material_name)` optionally keeps only the faces of some source materials."""
    source = bpy.data.objects[name]
    depsgraph = bpy.context.evaluated_depsgraph_get()
    mesh = bpy.data.meshes.new_from_object(source.evaluated_get(depsgraph), depsgraph=depsgraph)
    transform = to_body(base_z) @ source.matrix_world
    if keep is not None:
        names = [m.name if m else "" for m in mesh.materials]
        edit = bmesh.new()
        edit.from_mesh(mesh)
        drop = [f for f in edit.faces if not keep(names[min(f.material_index, len(names) - 1)])]
        bmesh.ops.delete(edit, geom=drop, context="FACES")
        edit.to_mesh(mesh)
        edit.free()
    mesh.transform(transform)
    if transform.determinant() < 0:
        mesh.flip_normals()
    keys = [palette_key(m.name) if m else "steel" for m in mesh.materials] or ["steel"]
    indices = [p.material_index for p in mesh.polygons]
    unique = sorted(set(keys))
    mesh.materials.clear()
    for key in unique:
        mesh.materials.append(material(key))
    for polygon, index in zip(mesh.polygons, indices):
        polygon.material_index = unique.index(keys[min(index, len(keys) - 1)])
    while mesh.uv_layers:
        mesh.uv_layers.remove(mesh.uv_layers[0])
    while mesh.color_attributes:
        mesh.color_attributes.remove(mesh.color_attributes[0])
    pivot = to_body(base_z) @ source.matrix_world.translation
    return mesh, pivot


def triangles(mesh):
    return sum(len(p.vertices) - 2 for p in mesh.polygons)


def new_object(scene, name, mesh, pivot, target_tris=None):
    """Object with its origin at `pivot`; the mesh is given in body coordinates."""
    mesh.transform(Matrix.Translation(-pivot))
    obj = bpy.data.objects.new(name, mesh)
    obj.location = pivot
    scene.collection.objects.link(obj)
    if target_tris and triangles(mesh) > target_tris:
        # The source's custom normals no longer match after collapsing edges (dark wedges on the hull):
        # drop them and shade smooth with sharp edges by angle.
        if "custom_normal" in mesh.attributes:
            mesh.attributes.remove(mesh.attributes["custom_normal"])
        mesh.shade_smooth()
        mesh.set_sharp_from_angle(angle=math.radians(35.0))
        modifier = obj.modifiers.new("decimate", "DECIMATE")
        modifier.ratio = target_tris / triangles(mesh)
    return obj


def new_empty(scene, name, parent, local):
    empty = bpy.data.objects.new(name, None)
    scene.collection.objects.link(empty)
    empty.parent = parent
    empty.location = local
    return empty


def bounds(mesh):
    lo = Vector([min(v.co[i] for v in mesh.vertices) for i in range(3)])
    hi = Vector([max(v.co[i] for v in mesh.vertices) for i in range(3)])
    return lo, hi


def add_engine(scene, name, source, base_z, target_tris, sim_xy=None):
    """Gimbal node: origin at the top of the engine on its axis, nozzle toward body -z, plume empty at the exit.
    With sim_xy the engine is moved sideways onto the sim's gimbal point."""
    mesh, _ = baked_mesh(source, base_z)
    lo, hi = bounds(mesh)
    # The nozzle exit ring gives the axis better than the whole engine (plumbing is lopsided).
    exit_ring = [v.co for v in mesh.vertices if v.co.z < lo.z + 0.15]
    axis_x = (min(c.x for c in exit_ring) + max(c.x for c in exit_ring)) / 2
    axis_y = (min(c.y for c in exit_ring) + max(c.y for c in exit_ring)) / 2
    pivot = Vector((axis_x, axis_y, hi.z))
    moved = Vector((0.0, 0.0, 0.0))
    if sim_xy is not None:
        moved = Vector((sim_xy[0] - axis_x, sim_xy[1] - axis_y, 0.0))
        mesh.transform(Matrix.Translation(moved))
        pivot += moved
    obj = new_object(scene, name, mesh, pivot, target_tris)
    new_empty(scene, "fx_plume_" + name, obj, Vector((0.0, 0.0, lo.z - hi.z)))
    return obj, math.hypot(moved.x, moved.y)


def assign_engines(sources, ring, base_z):
    """Pairs the three source engines with sim indices by azimuth (smallest total angle)."""
    radius, azimuth0 = SIM_RINGS[ring]
    centres = []
    for source in sources:
        mesh, _ = baked_mesh(source, base_z)
        lo, hi = bounds(mesh)
        centres.append(math.degrees(math.atan2((lo.y + hi.y) / 2, (lo.x + hi.x) / 2)))
    targets = [azimuth0 + 120.0 * i for i in range(3)]
    best = None
    for order in ((0, 1, 2), (0, 2, 1), (1, 0, 2), (1, 2, 0), (2, 0, 1), (2, 1, 0)):
        cost = sum(abs((centres[order[i]] - targets[i] + 180) % 360 - 180) for i in range(3))
        if best is None or cost < best[0]:
            best = (cost, order)
    result = []
    for i in range(3):
        angle = math.radians(targets[i])
        result.append(("engine_%s%d" % (ring, i + 1), sources[best[1][i]],
                       (radius * math.cos(angle), radius * math.sin(angle))))
    return result


SHARP_ANGLE = math.radians(32.0)
HULL_RADIUS = 4.5                  # [m] HopperParams radius
SKIN_BAND = 0.3                    # [m] vertices this close to the hull radius may be cylinder skin
SKIN_ALIGN = math.cos(math.radians(14.0))  # and only if their normal is already nearly radial


def exact_cylinder_normals(obj):
    """Shiny metal shows any error in the normals as stripes, and the long thin triangles of the barrel give
    uneven averages. Where a corner is on the cylindrical skin, use the exact radial normal."""
    mesh = obj.data
    world = obj.matrix_basis
    normals = [Vector(n.vector) for n in mesh.corner_normals]
    changed = 0
    for loop in mesh.loops:
        p = world @ mesh.vertices[loop.vertex_index].co
        r = math.hypot(p.x, p.y)
        if abs(r - HULL_RADIUS) > SKIN_BAND:
            continue
        radial = Vector((p.x / r, p.y / r, 0.0))
        if normals[loop.index].dot(radial) >= SKIN_ALIGN:
            normals[loop.index] = radial
            changed += 1
    mesh.normals_split_custom_set(normals)
    return changed


def clean_normals(obj):
    """glTF has only triangles. Smoothing across the source's long n-gons left dented shading, so triangulate
    first, keep real creases sharp, and weight vertex normals by face area so large skin faces dominate."""
    mesh = obj.data
    edit = bmesh.new()
    edit.from_mesh(mesh)
    bmesh.ops.triangulate(edit, faces=edit.faces[:], quad_method="BEAUTY", ngon_method="BEAUTY")
    edit.to_mesh(mesh)
    edit.free()
    if "custom_normal" in mesh.attributes:
        mesh.attributes.remove(mesh.attributes["custom_normal"])
    mesh.shade_smooth()
    mesh.set_sharp_from_angle(angle=SHARP_ANGLE)
    weighted = obj.modifiers.new("weighted_normals", "WEIGHTED_NORMAL")
    weighted.mode = "FACE_AREA_WITH_ANGLE"
    weighted.weight = 100
    weighted.keep_sharp = True


def apply_modifiers(objects):
    """Applies decimation before parts are joined."""
    for obj in objects:
        bpy.context.view_layer.objects.active = obj
        for modifier in list(obj.modifiers):
            bpy.ops.object.modifier_apply(modifier=modifier.name)


def join(scene, objects, name):
    bpy.ops.object.select_all(action="DESELECT")
    for obj in objects:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = objects[0]
    if len(objects) > 1:
        bpy.ops.object.join()
    objects[0].name = name
    return objects[0]


def export(scene, path):
    """Exports the scene. Meshes named bay_* get baked ambient occlusion as vertex colours."""
    bpy.context.window.scene = scene
    for obj in list(scene.collection.objects):
        if obj.type == "MESH":
            apply_modifiers([obj])  # decimation, before the normals are rebuilt
            clean_normals(obj)
            if obj.name.split(".")[0] == "hull":
                apply_modifiers([obj])
                print("NORMALS %s: %d skin corners made radial" % (obj.name, exact_cylinder_normals(obj)))
    bay = [o for o in scene.collection.objects if o.type == "MESH" and o.name.startswith("bay_")]
    if bay:
        # Static occluders only: the sea-level engines gimbal, so they cast no baked shadow.
        occluders = [o for o in scene.collection.objects
                     if o.type == "MESH" and not o.name.startswith("engine_SL")]
        for obj in occluders:
            apply_modifiers([obj])
        bpy.context.view_layer.update()
        engine_bay.bake_ambient_occlusion(bay, occluders)
    bpy.ops.export_scene.gltf(filepath=path, export_format="GLB", use_active_scene=True, export_yup=True,
                              export_apply=True, export_texcoords=False, export_animations=False,
                              export_vertex_color="ACTIVE" if bay else "MATERIAL",
                              export_cameras=False, export_lights=False, export_extras=False)
    depsgraph = bpy.context.evaluated_depsgraph_get()
    total = 0
    for obj in scene.collection.objects:
        if obj.type == "MESH":
            evaluated = obj.evaluated_get(depsgraph)
            total += triangles(evaluated.to_mesh())
            evaluated.to_mesh_clear()
    print("EXPORTED %s: %d triangles, %.2f MB" % (os.path.basename(path), total, os.path.getsize(path) / 1e6))


def build_ship():
    scene = bpy.data.scenes.new("ship_export")
    bpy.context.window.scene = scene
    parts = []
    for source in SHIP_HULL:
        mesh, _ = baked_mesh(source, SHIP_BASE_Z)
        target = SHIP_HULL_TRIS if source == SHIP_HULL[0] else None
        parts.append(new_object(scene, source + "_part", mesh, Vector((0.0, 0.0, 0.0)), target))
    apply_modifiers(parts)
    hull = join(scene, parts, "hull")
    bay_source = engine_bay.split_source_interior(hull)
    for source in SHIP_FLAPS:
        mesh, pivot = baked_mesh(source, SHIP_BASE_Z)
        lo, hi = bounds(mesh)
        fore = "fwd" if (lo.z + hi.z) / 2 > SHIP_HEIGHT / 2 else "aft"
        # Looking from the leeward side (body -x) toward the nose, L is body +y.
        side = "L" if (lo.y + hi.y) > 0 else "R"
        new_object(scene, "flap_%s_%s" % (fore, side), mesh, pivot)
    pivots = {"SL": [], "RV": []}
    for name, source, xy in assign_engines(SHIP_SL, "SL", SHIP_BASE_Z) + assign_engines(SHIP_RV, "RV", SHIP_BASE_Z):
        engine, moved = add_engine(scene, name, source, SHIP_BASE_Z, SHIP_ENGINE_TRIS, xy)
        pivots["SL" if "_SL" in name else "RV"].append(engine.location.copy())
        print("ENGINE %s from '%s', moved %.2f m onto the sim gimbal point" % (name, source, moved))
    engine_bay.build(scene, bay_source, pivots["SL"], pivots["RV"], material)
    export(scene, os.path.join(OUT_DIR, "ship.glb"))


def build_booster():
    # Both vehicles are built in one session and object names are global: free the ship's names first.
    for obj in list(bpy.data.scenes["ship_export"].collection.objects):
        obj.name = "shipdone_" + obj.name
    scene = bpy.data.scenes.new("booster_export")
    bpy.context.window.scene = scene
    zero = Vector((0.0, 0.0, 0.0))
    skin, _ = baked_mesh(BOOSTER_HULL, BOOSTER_BASE_Z, keep=lambda m: m not in BOOSTER_PLUMBING)
    plumbing, _ = baked_mesh(BOOSTER_HULL, BOOSTER_BASE_Z, keep=lambda m: m in BOOSTER_PLUMBING)
    lo, hi = bounds(skin)
    print("BOOSTER hull height %.2f m" % (hi.z - lo.z))
    parts = [new_object(scene, "skin_part", skin, zero),
             new_object(scene, "plumbing_part", plumbing, zero, BOOSTER_PLUMBING_TRIS)]
    apply_modifiers(parts)
    join(scene, parts, "hull")
    for index, source in enumerate(BOOSTER_FINS):
        fin_mesh, pivot = baked_mesh(source, BOOSTER_BASE_Z)
        new_object(scene, "gridfin_%d" % (index + 1), fin_mesh, pivot)
    for index, source in enumerate(BOOSTER_ENGINES):
        add_engine(scene, "engine_B%02d" % (index + 1), source, BOOSTER_BASE_Z, BOOSTER_ENGINE_TRIS)
    new_empty(scene, "attach_ship_base", None, Vector((0.0, 0.0, (SHIP_BASE_Z - BOOSTER_BASE_Z) * SCALE)))
    export(scene, os.path.join(OUT_DIR, "booster.glb"))


os.makedirs(OUT_DIR, exist_ok=True)
print("SCALE %.4f m per model unit" % SCALE)
build_ship()
build_booster()
