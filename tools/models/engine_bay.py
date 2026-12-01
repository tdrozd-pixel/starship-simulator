"""Ship engine bay for export_starship.py: the geometry inside the aft skirt that the engine bay cameras see.

VISUAL ESTIMATE ONLY. This is not SpaceX data and not a description of the real Starship aft section, which
is not public. Nothing here feeds physics. It exists so that the simulated engine bay views read as an engine
bay.

Where it comes from:
- From the third-party source model: the toroidal ring under the dome and the five skirt stiffener rings
  (moved out of `hull` unchanged), and the dimensions of the aft dome and the inner skirt wall (rebuilt here with
  more vertices so that ambient occlusion can be baked on them).
- Dropped from the source: its inner skirt wall and dome faces (rebuilt as above) and three short stub pipes
  that belonged to the source's engine positions, which the export moves onto the sim's gimbal points.
- Added by this script: skirt stringers and cable runs, thrust puck and beams, gimbal bearing blocks, actuator
  attach lugs, vacuum engine mounts and propellant feed lines.

Every node is named bay_* and is static. Nothing here moves with a gimbaled engine, so there are no thrust
vector actuator rods and the sea-level feed lines end above the gimbal pivots. Keep all geometry near a sea-level
engine above its pivot plane (or well inboard of its bell) and re-check the +/-15 deg gimbal envelope after
changing it. All dimensions are body frame [m]: +z toward the nose, origin on the centreline at the base.
"""

import math

import bmesh
import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree

# (material key: linear RGB, metallic, roughness). Rougher than the outer skin: inside the skirt a mirror finish
# reflects the viewer's open-sky environment and the bay looks see-through.
PALETTE = {
    "bay_wall": ((0.30, 0.29, 0.28), 0.75, 0.58),
    "bay_dome": ((0.36, 0.36, 0.37), 0.80, 0.50),
    "bay_frame": ((0.40, 0.39, 0.38), 0.75, 0.48),
    "bay_structure": ((0.11, 0.11, 0.12), 0.60, 0.55),
    "bay_pipe": ((0.50, 0.48, 0.45), 0.90, 0.36),
    "bay_line_dark": ((0.035, 0.035, 0.038), 0.20, 0.65),
}

# Source shape.
WALL_RADIUS = 4.415                # [m] inner skirt wall
WALL_BOTTOM, WALL_TOP = 0.04, 5.62  # [m] the dome meets the wall below the top
# Aft dome underside, (radius, z) [m]: the source's own profile points. The flat centre boss and its step are
# kept sharp; the dome outboard of the step is smoothed through the source points.
DOME_BOSS = [(0.0, 3.10), (0.85, 3.10), (1.10, 3.19), (1.10, 3.48)]
DOME_CURVE = [(1.10, 3.48), (2.35, 3.81), (3.85, 4.76), (4.23, 5.17), (4.46, 5.58)]
# Lower faces of the source's skirt stiffener rings [m].
RING_HEIGHTS = (0.71, 1.63, 2.54, 3.46, 4.37)

# Added parts (estimates, chosen to fit between the source shapes and the engines).
STRINGER_COUNT = 48
# The sim puts the vacuum engines 3.6 m from the centreline, so their 1.2 m exit radius passes through the 4.5 m
# skirt. Wall details leave these sectors free low down.
RVAC_CLEAR_AZIMUTH = 19.0          # [deg] half width of the sector about each vacuum engine
RVAC_CLEAR_BELOW = 2.75            # [m]
GIMBAL_BLOCK_BOTTOM = 3.20         # [m] about 0.08 m above the sea-level gimbal pivots (3.12 m)

# Ambient occlusion bake.
AO_RAYS = 96
AO_DISTANCE = 4.0                  # [m] farther hits do not occlude
AO_FLOOR = 0.16                    # darkest vertex colour: stands in for bounced light


def dome_z(r):
    """Height of the dome underside at radius r [m]."""
    profile = DOME_BOSS[:3] + _dome_curve()
    for (r0, z0), (r1, z1) in zip(profile, profile[1:]):
        if r <= r1 and r1 > r0:
            return z0 + (z1 - z0) * (r - r0) / (r1 - r0)
    return profile[-1][1]


def _dome_curve(steps=7):
    """Catmull-Rom through DOME_CURVE (radius increases monotonically)."""
    p = [Vector(q) for q in DOME_CURVE]
    p = [p[0] * 2 - p[1]] + p + [p[-1] * 2 - p[-2]]
    out = []
    for i in range(1, len(p) - 2):
        for s in range(steps):
            t = s / steps
            q = 0.5 * ((2 * p[i]) + (-p[i - 1] + p[i + 1]) * t
                       + (2 * p[i - 1] - 5 * p[i] + 4 * p[i + 1] - p[i + 2]) * t * t
                       + (-p[i - 1] + 3 * p[i] - 3 * p[i + 1] + p[i + 2]) * t * t * t)
            out.append((q.x, q.y))
    out.append(DOME_CURVE[-1])
    return out


def polar(r, azimuth_deg, z):
    a = math.radians(azimuth_deg)
    return Vector((r * math.cos(a), r * math.sin(a), z))


class Builder:
    """Collects faces with material keys into one mesh. Faces are wound so that normals point into open space."""

    def __init__(self):
        self.verts, self.faces, self.keys = [], [], []

    def add(self, verts, faces, key):
        base = len(self.verts)
        self.verts.extend(Vector(v) for v in verts)
        self.faces.extend([base + i for i in f] for f in faces)
        self.keys.extend([key] * len(faces))

    def revolve(self, profile, segments, key, inward=False):
        """Surface of revolution about body z from (r, z) points. Normals point down/out for a profile running
        outward from the axis; `inward` flips them (the skirt wall seen from inside)."""
        verts, faces = [], []
        for r, z in profile:
            verts.extend(polar(r, 360.0 * s / segments, z) for s in range(segments))
        for i in range(len(profile) - 1):
            for s in range(segments):
                a, b = i * segments + s, i * segments + (s + 1) % segments
                quad = [a, a + segments, b + segments, b]
                if inward:
                    quad.reverse()
                if profile[i][0] < 1e-6:
                    # Collapsed edge on the axis: drop the duplicate corner.
                    quad = [q for q in quad if q != b]
                faces.append(quad)
        self.add(verts, faces, key)

    def tube(self, points, radius, key, sides=12, caps=True):
        """Round tube along a polyline."""
        pts = [Vector(p) for p in points]
        tangents = []
        for i in range(len(pts)):
            t = (pts[min(i + 1, len(pts) - 1)] - pts[max(i - 1, 0)]).normalized()
            tangents.append(t)
        normal = tangents[0].orthogonal().normalized()
        verts = []
        for i, (p, t) in enumerate(zip(pts, tangents)):
            if i:
                normal = tangents[i - 1].rotation_difference(t) @ normal
            other = t.cross(normal)
            for s in range(sides):
                a = 2.0 * math.pi * s / sides
                verts.append(p + (normal * math.cos(a) + other * math.sin(a)) * radius)
        faces = []
        for i in range(len(pts) - 1):
            for s in range(sides):
                a, b = i * sides + s, i * sides + (s + 1) % sides
                faces.append([a, b, b + sides, a + sides])
        if caps:
            faces.append(list(range(sides))[::-1])
            faces.append([(len(pts) - 1) * sides + s for s in range(sides)])
        self.add(verts, faces, key)

    def flange(self, centre, axis, radius, length, key, sides=16):
        a = Vector(axis).normalized() * (length / 2.0)
        self.tube([Vector(centre) - a, Vector(centre) + a], radius, key, sides)

    def beam(self, start, end, width, height, key, splits=1):
        """Box from start to end; `height` is measured as close to body z as the beam direction allows."""
        start, end = Vector(start), Vector(end)
        forward = (end - start).normalized()
        up = Vector((0.0, 0.0, 1.0))
        if abs(forward.dot(up)) > 0.95:
            up = Vector((-start.x, -start.y, 0.0)).normalized()
        side = forward.cross(up).normalized()
        up = side.cross(forward).normalized()
        ring = [(-1, -1), (1, -1), (1, 1), (-1, 1)]
        verts = []
        for i in range(splits + 1):
            p = start.lerp(end, i / splits)
            verts.extend(p + side * (sx * width / 2) + up * (sz * height / 2) for sx, sz in ring)
        faces = []
        for i in range(splits):
            for s in range(4):
                a, b = i * 4 + s, i * 4 + (s + 1) % 4
                faces.append([a, a + 4, b + 4, b])
        faces.append([0, 1, 2, 3])
        faces.append([splits * 4 + k for k in (3, 2, 1, 0)])
        self.add(verts, faces, key)

    def object(self, scene, name, material):
        mesh = bpy.data.meshes.new(name)
        mesh.from_pydata(self.verts, [], self.faces)
        unique = sorted(set(self.keys))
        for key in unique:
            mesh.materials.append(material(key))
        for polygon, key in zip(mesh.polygons, self.keys):
            polygon.material_index = unique.index(key)
        # Closed solids built above may be wound either way; make each one face outward. Open surfaces
        # (dome, wall) keep the winding they were given.
        edit = bmesh.new()
        edit.from_mesh(mesh)
        for island in _islands(edit):
            if all(e.is_manifold for f in island for e in f.edges):
                bmesh.ops.recalc_face_normals(edit, faces=island)
        edit.to_mesh(mesh)
        edit.free()
        mesh.update()
        obj = bpy.data.objects.new(name, mesh)
        scene.collection.objects.link(obj)
        return obj


def _islands(edit):
    seen, islands = set(), []
    edit.faces.ensure_lookup_table()
    for face in edit.faces:
        if face in seen:
            continue
        seen.add(face)
        stack, island = [face], []
        while stack:
            f = stack.pop()
            island.append(f)
            for edge in f.edges:
                for other in edge.link_faces:
                    if other not in seen:
                        seen.add(other)
                        stack.append(other)
        islands.append(island)
    return islands


def _classify(island):
    """What a loose part of the (decimated) source hull is, if it belongs to the engine bay."""
    verts = {v for f in island for v in f.verts}
    z0, z1 = min(v.co.z for v in verts), max(v.co.z for v in verts)
    radii = [math.hypot(v.co.x, v.co.y) for v in verts]
    r0, r1 = min(radii), max(radii)

    def near(a, b, tolerance=0.12):
        return abs(a - b) <= tolerance

    if near(z0, 3.71) and near(z1, 4.41) and near(r0, 1.73) and near(r1, 3.04):
        return "ring_manifold"
    if near(z0, 3.10) and near(z1, 5.60) and near(r0, 0.85) and near(r1, 4.49):
        return "dome"
    if near(z0, 3.00) and near(z1, 4.65) and r1 < 1.1:
        return "stub"
    if r0 > 4.2 and r1 < 4.56 and z1 - z0 < 0.15 and any(near(z0, h) for h in RING_HEIGHTS):
        return "stiffener"
    return None


def _recess_wall_fittings(edit):
    """Small source fittings are boxes that pass through both skins, so their inboard ends stick out of the bay
    wall as bright blocks. Their inboard vertices are pulled back to just behind the new wall. What shows
    outside the vehicle does not move."""
    fittings, pulled = 0, 0
    for island in _islands(edit):
        verts = {v for f in island for v in f.verts}
        radii = [math.hypot(v.co.x, v.co.y) for v in verts]
        z0, z1 = min(v.co.z for v in verts), max(v.co.z for v in verts)
        if len(island) > 100 or min(radii) < 4.2 or min(radii) >= WALL_RADIUS or max(radii) < 4.47:
            continue
        if z1 - z0 > 1.5 or z1 > WALL_TOP + 0.5:
            continue
        fittings += 1
        for v in verts:
            radius = math.hypot(v.co.x, v.co.y)
            if radius < WALL_RADIUS + 0.01:
                scale = (WALL_RADIUS + 0.01) / radius
                v.co.x *= scale
                v.co.y *= scale
                pulled += 1
    return fittings, pulled


def split_source_interior(hull):
    """Removes the engine bay faces from the joined source hull (origin at the body origin) and returns the
    kept source parts as {kind: (verts, faces)}. The rebuilt dome and wall replace the removed ones."""
    edit = bmesh.new()
    edit.from_mesh(hull.data)
    kept = {"ring_manifold": [], "stiffener": []}
    counts, drop = {}, []
    for island in _islands(edit):
        kind = _classify(island)
        if kind is None:
            continue
        counts[kind] = counts.get(kind, 0) + 1
        drop.extend(island)
        if kind in kept:
            bmesh.ops.recalc_face_normals(edit, faces=island)
            index, verts, faces = {}, [], []
            for f in island:
                corner = []
                for v in f.verts:
                    if v not in index:
                        index[v] = len(verts)
                        verts.append(v.co.copy())
                    corner.append(index[v])
                faces.append(corner)
            kept[kind].append((verts, faces))
    expected = {"ring_manifold": 1, "dome": 1, "stub": 3, "stiffener": len(RING_HEIGHTS)}
    if counts != expected:
        raise RuntimeError("source engine bay parts changed: found %s, expected %s" % (counts, expected))
    dropped = set(drop)
    # Some of the decimated wall triangles run far above the dome. Any that starts inside the bay goes: left in
    # place its glossy skin material lies just inside the new wall. What it covered above the dome is not visible.
    wall = [f for f in edit.faces if f not in dropped
            and all(4.37 < math.hypot(v.co.x, v.co.y) < 4.44 for v in f.verts)
            and min(v.co.z for v in f.verts) < WALL_TOP - 0.5
            and max(v.co.z for v in f.verts) - min(v.co.z for v in f.verts) > 0.5]
    if not wall:
        raise RuntimeError("source inner skirt wall not found")
    bmesh.ops.delete(edit, geom=drop + wall, context="FACES")
    fittings, pulled = _recess_wall_fittings(edit)
    edit.to_mesh(hull.data)
    edit.free()
    print("BAY moved or replaced %d source faces (%d inner wall)" % (len(drop) + len(wall), len(wall)))
    print("BAY recessed %d small source fittings through the skirt (%d vertices)" % (fittings, pulled))
    return kept


def _build_dome(b):
    b.revolve([(0.0, 3.10), (0.30, 3.10), (0.58, 3.10), (0.85, 3.10)], 96, "bay_dome")
    b.revolve(DOME_BOSS[1:3], 96, "bay_dome")
    b.revolve([(1.10, 3.19), (1.10, 3.34), (1.10, 3.48)], 96, "bay_dome")
    b.revolve(_dome_curve(), 96, "bay_dome")
    # Weld lands: slightly proud hoops where the dome's gores and rings would join (estimate).
    for radius in (3.35, 4.02):
        b.tube([polar(radius, 3.0 * s, dome_z(radius) - 0.008) for s in range(121)], 0.022, "bay_frame", 8, False)
    for azimuth in range(0, 360, 30):
        radii = [3.35 + 0.1 * k for k in range(11)]
        b.tube([polar(r, azimuth + 15.0, dome_z(r) - 0.006) for r in radii if r <= 4.30], 0.012, "bay_frame", 6)


def _build_wall(b):
    rows = 28
    b.revolve([(WALL_RADIUS, WALL_BOTTOM + (WALL_TOP - WALL_BOTTOM) * i / rows) for i in range(rows + 1)],
              136, "bay_wall", inward=True)


def _build_stiffeners(b, rvac_azimuths):
    for k in range(STRINGER_COUNT):
        azimuth = 360.0 * (k + 0.5) / STRINGER_COUNT
        bottom = 0.10
        if any(abs((azimuth - a + 180.0) % 360.0 - 180.0) < RVAC_CLEAR_AZIMUTH for a in rvac_azimuths):
            bottom = RVAC_CLEAR_BELOW
        top = 4.95
        splits = max(1, int(round((top - bottom) / 0.30)))
        b.beam(polar(WALL_RADIUS - 0.030, azimuth, bottom), polar(WALL_RADIUS - 0.030, azimuth, top),
               0.055, 0.065, "bay_frame", splits)


def _arc(radius, a0, a1, z, step=3.0):
    count = max(2, int(math.ceil(abs(a1 - a0) / step)))
    return [polar(radius, a0 + (a1 - a0) * i / count, z) for i in range(count + 1)]


def _build_lines(b, rvac_azimuths):
    """Cable and small-bore line runs along the wall, clipped to it. Between the vacuum bells."""
    for a in rvac_azimuths:
        a0, a1 = a + RVAC_CLEAR_AZIMUTH + 2.0, a + 120.0 - RVAC_CLEAR_AZIMUTH - 2.0
        for z, radius, thickness, key in ((2.20, 4.325, 0.030, "bay_line_dark"), (2.29, 4.335, 0.018, "bay_pipe"),
                                          (1.28, 4.335, 0.022, "bay_line_dark")):
            b.tube(_arc(radius, a0, a1, z), thickness, key, 8)
        for azimuth in (a0 + 9.0, (a0 + a1) / 2.0, a1 - 9.0):
            b.beam(polar(4.35, azimuth, 2.245), polar(WALL_RADIUS, azimuth, 2.245), 0.09, 0.17, "bay_structure")
        # One riser from the upper run to the dome corner, with a small equipment box on the wall.
        riser = a + 60.0 + 11.0
        b.tube([polar(4.325, riser, 2.20), polar(4.325, riser, 4.30), polar(4.20, riser, 4.75),
                polar(3.95, riser, dome_z(3.95) - 0.03)], 0.028, "bay_line_dark", 8)
        b.beam(polar(4.31, a + 60.0 - 9.0, 2.75), polar(4.31, a + 60.0 - 9.0, 3.20), 0.34, 0.16, "bay_structure", 2)


def _build_thrust_structure(b, sl_pivots):
    # Centre thrust puck under the dome boss, well inboard of the sea-level engines.
    b.revolve([(0.0, 3.015), (0.26, 3.015), (0.30, 3.04), (0.56, 3.04), (0.62, 3.065), (0.62, 3.102)],
              48, "bay_structure")
    for k in range(16):
        b.flange(polar(0.46, 22.5 * k + 11.25, 3.028), (0, 0, 1), 0.030, 0.030, "bay_pipe", 8)
    azimuths = [math.degrees(math.atan2(p.y, p.x)) for p in sl_pivots]
    for pivot, azimuth in zip(sl_pivots, azimuths):
        radius = math.hypot(pivot.x, pivot.y)
        axis = Vector((pivot.x, pivot.y, 0.0))
        radial = axis.normalized()
        tangent = Vector((-radial.y, radial.x, 0.0))
        # Gimbal bearing block: its neck stops just above the pivot, so the engine can swing under it.
        neck_bottom = pivot.z + 0.055
        top = dome_z(radius) + 0.05
        b.flange(axis + Vector((0, 0, (neck_bottom + GIMBAL_BLOCK_BOTTOM + 0.02) / 2)), (0, 0, 1), 0.075,
                 GIMBAL_BLOCK_BOTTOM + 0.02 - neck_bottom, "bay_pipe")
        b.flange(axis + Vector((0, 0, GIMBAL_BLOCK_BOTTOM + 0.065)), (0, 0, 1), 0.21, 0.13, "bay_structure", 24)
        b.flange(axis + Vector((0, 0, (GIMBAL_BLOCK_BOTTOM + 0.13 + top) / 2)), (0, 0, 1), 0.145,
                 top - GIMBAL_BLOCK_BOTTOM - 0.13, "bay_structure", 24)
        for k in range(8):
            b.flange(axis + polar(0.172, 45.0 * k + 22.5, GIMBAL_BLOCK_BOTTOM - 0.008), (0, 0, 1), 0.020, 0.022,
                     "bay_pipe", 8)
        # Thrust beam from the puck to the block, two flanged chords.
        for offset in (-0.13, 0.13):
            b.beam(radial * 0.55 + tangent * offset + Vector((0, 0, 3.285)),
                   axis - radial * 0.10 + tangent * offset + Vector((0, 0, 3.325)), 0.07, 0.17, "bay_structure", 4)
        for along in (0.78, 1.05, 1.32):
            b.beam(radial * along - tangent * 0.13 + Vector((0, 0, 3.31)),
                   radial * along + tangent * 0.13 + Vector((0, 0, 3.31)), 0.05, 0.11, "bay_structure")
        # Braces outboard, from the block up into the dome.
        for spread in (-22.0, 22.0):
            foot = polar(2.18, azimuth + spread * 0.9, dome_z(2.18) + 0.01)
            head = axis + radial * 0.13 + tangent * (0.09 if spread > 0 else -0.09) + Vector((0, 0, 3.37))
            b.tube([head, foot], 0.055, "bay_structure", 10)
            b.flange(foot - Vector((0, 0, 0.035)), (0, 0, 1), 0.11, 0.04, "bay_frame")
        # Attach lugs for the two thrust vector actuators, inboard and to one side. The actuator rods themselves
        # would have to move with the engine and are not modeled.
        for direction in (-radial, tangent):
            lug = axis + direction * 0.52
            across = Vector((-direction.y, direction.x, 0.0))
            b.beam(axis + direction * 0.17 + Vector((0, 0, 3.325)), lug + Vector((0, 0, 3.325)), 0.09, 0.10,
                   "bay_structure", 2)
            for sign in (-1.0, 1.0):
                b.beam(lug + across * (0.055 * sign) + Vector((0, 0, 3.19)),
                       lug + across * (0.055 * sign) + Vector((0, 0, 3.37)), 0.035, 0.12, "bay_frame")
            b.flange(lug + Vector((0, 0, 3.215)), across, 0.030, 0.19, "bay_pipe", 10)
    # Tie members between neighbouring blocks.
    for i in range(3):
        p, q = sl_pivots[i], sl_pivots[(i + 1) % 3]
        start, end = Vector((p.x, p.y, 3.39)), Vector((q.x, q.y, 3.39))
        along = (end - start).normalized()
        b.tube([start + along * 0.16, end - along * 0.16], 0.05, "bay_structure", 10)


def _bezier(p0, p1, p2, p3, steps=14):
    out = []
    for i in range(steps + 1):
        t = i / steps
        u = 1.0 - t
        out.append(Vector(p0) * (u * u * u) + Vector(p1) * (3 * u * u * t) + Vector(p2) * (3 * u * t * t)
                   + Vector(p3) * (t * t * t))
    return out


def _build_feed_lines(b, sl_pivots, rvac_pivots):
    for pivot in sl_pivots:
        radius = math.hypot(pivot.x, pivot.y)
        azimuth = math.degrees(math.atan2(pivot.y, pivot.x))
        # Two propellant ducts per sea-level engine, one each side of the thrust beam. They leave the dome and end
        # in a static flange above the gimbal plane; the flexible section below it is not modeled.
        for side, duct in ((-1.0, 0.125), (1.0, 0.105)):
            start = polar(0.98, azimuth + side * 36.0, dome_z(0.98) + 0.02)
            end = polar(radius - 0.06, azimuth + side * 21.0, 3.30)
            mid0 = polar(1.18, azimuth + side * 38.0, 3.02 + duct)
            mid1 = polar(radius - 0.08, azimuth + side * 25.0, 3.08 + duct)
            path = _bezier(start, mid0, mid1, end, 18)
            path.append(end + Vector((0, 0, 0.09)))
            b.tube(path, duct, "bay_pipe", 14)
            b.flange(path[5], path[6] - path[4], duct + 0.030, 0.05, "bay_frame")
            b.flange(path[12], path[13] - path[11], duct + 0.030, 0.05, "bay_frame")
            b.flange(end + Vector((0, 0, 0.0)), (0, 0, 1), duct + 0.040, 0.07, "bay_structure")
        # Small-bore line beside the outer duct.
        b.tube(_bezier(polar(0.90, azimuth + 52.0, 3.12), polar(1.45, azimuth + 50.0, 3.22),
                       polar(radius + 0.28, azimuth + 24.0, 3.27), polar(radius + 0.18, azimuth + 9.0, 3.40)),
               0.028, "bay_line_dark", 8)
    for pivot in rvac_pivots:
        radius = math.hypot(pivot.x, pivot.y)
        azimuth = math.degrees(math.atan2(pivot.y, pivot.x))
        # Vacuum engine mount: head block into the dome and two struts to the skirt frames (the engine is fixed).
        axis = Vector((pivot.x, pivot.y, 0.0))
        top = dome_z(radius) + 0.05
        b.flange(axis + Vector((0, 0, (pivot.z - 0.02 + top) / 2)), (0, 0, 1), 0.19, top - pivot.z + 0.02,
                 "bay_structure", 24)
        for spread in (-13.0, 13.0):
            b.tube([axis + Vector((0, 0, pivot.z + 0.03)), polar(4.36, azimuth + spread, 4.40)], 0.065,
                   "bay_structure", 10)
        # Two ducts from the manifold ring to the engine head.
        for side, duct in ((-1.0, 0.13), (1.0, 0.11)):
            path = _bezier(polar(2.80, azimuth + side * 13.0, 3.96), polar(3.10, azimuth + side * 15.0, 3.66),
                           polar(radius - 0.30, azimuth + side * 7.0, 3.66),
                           polar(radius - 0.13, azimuth + side * 2.2, 3.92), 16)
            b.tube(path, duct, "bay_pipe", 14)
            b.flange(path[8], path[9] - path[7], duct + 0.030, 0.05, "bay_frame")


def build(scene, kept, sl_pivots, rvac_pivots, material):
    """Creates the bay_* nodes. Pivots are the engine node origins in body coordinates."""
    rvac_azimuths = sorted(math.degrees(math.atan2(p.y, p.x)) % 360.0 for p in rvac_pivots)

    def node(name, fill):
        builder = Builder()
        fill(builder)
        builder.object(scene, name, material)

    def source_parts(b, kind, key):
        for verts, faces in kept[kind]:
            b.add(verts, faces, key)

    def stiffeners(b):
        source_parts(b, "stiffener", "bay_frame")
        _build_stiffeners(b, rvac_azimuths)

    node("bay_aft_dome", _build_dome)
    node("bay_skirt_wall", _build_wall)
    node("bay_skirt_stiffeners", stiffeners)
    node("bay_manifold_ring", lambda b: source_parts(b, "ring_manifold", "bay_dome"))
    node("bay_thrust_structure", lambda b: _build_thrust_structure(b, sl_pivots))
    node("bay_feed_lines", lambda b: _build_feed_lines(b, sl_pivots, rvac_pivots))
    node("bay_wall_lines", lambda b: _build_lines(b, rvac_azimuths))


def _hemisphere(count):
    """Deterministic cosine-weighted directions about +z (Fibonacci spiral)."""
    golden = math.pi * (3.0 - math.sqrt(5.0))
    out = []
    for i in range(count):
        r = math.sqrt((i + 0.5) / count)
        out.append(Vector((r * math.cos(golden * i), r * math.sin(golden * i), math.sqrt(max(0.0, 1.0 - r * r)))))
    return out


def bake_ambient_occlusion(targets, occluders):
    """Writes a grey vertex colour on each target, which the viewer multiplies into the base colour. The viewer's
    image-based light has no occlusion of its own. Occluders are the static meshes only: gimbaled engines move.
    All objects must have their modifiers applied. Open space below the skirt is unoccluded, so surfaces get
    darker the deeper they sit in the bay."""
    verts, faces = [], []
    for obj in occluders:
        base = len(verts)
        verts.extend(obj.matrix_basis @ v.co for v in obj.data.vertices)
        faces.extend([base + i for i in p.vertices] for p in obj.data.polygons)
    tree = BVHTree.FromPolygons(verts, faces)
    directions = _hemisphere(AO_RAYS)
    for obj in targets:
        mesh = obj.data
        normals = [Vector(n.vector) for n in mesh.corner_normals]
        # One sample per vertex and smoothing group (corners with the same normal), so that shared vertices stay
        # shared in the GLB.
        groups, keys = {}, []
        for polygon in mesh.polygons:
            centre = obj.matrix_basis @ polygon.center
            for index in polygon.loop_indices:
                vertex = mesh.loops[index].vertex_index
                key = (vertex, *(int(round(c * 100.0)) for c in normals[index]))
                group = groups.setdefault(key, [normals[index], Vector((0.0, 0.0, 0.0)), 0])
                group[1] += centre
                group[2] += 1
                keys.append(key)
        values = {}
        for key, (normal, centres, count) in groups.items():
            position = obj.matrix_basis @ mesh.vertices[key[0]].co
            # Pull the origin a little into the faces so that a vertex in a crease does not see only the seam.
            origin = position.lerp(centres / count, 0.08) + normal * 0.012
            rotation = Vector((0.0, 0.0, 1.0)).rotation_difference(normal)
            blocked = 0.0
            for direction in directions:
                hit = tree.ray_cast(origin, rotation @ direction, AO_DISTANCE)
                if hit[0] is not None:
                    blocked += 1.0 - 0.6 * hit[3] / AO_DISTANCE
            values[key] = AO_FLOOR + (1.0 - AO_FLOOR) * max(0.0, 1.0 - blocked / AO_RAYS)
        colors = [values[key] for key in keys]
        attribute = mesh.color_attributes.new("ao", "FLOAT_COLOR", "CORNER")
        for datum, value in zip(attribute.data, colors):
            datum.color = (value, value, value, 1.0)
        mesh.color_attributes.active_color = attribute
        mesh.color_attributes.render_color_index = 0
        print("BAY occlusion %s: %d corners, mean %.2f" % (obj.name, len(colors), sum(colors) / len(colors)))
