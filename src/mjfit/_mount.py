"""Composable spur gears, through bores and mounting shafts.

The hub sectors and 45-degree section offsets adapt younghyopark/mjfit PRs
#5 and #6. Each section stack used here is convex. Keeping one hull per
sector avoids extra contact seams between a chamfer and its straight land.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from numbers import Integral, Real

import numpy as np

from . import _gear, shapes
from . import _mjcf as mj
from . import _polygon as pg

RADIAL_ERROR = 4e-6  # metres; bound for each approximated circular surface


def _real(x) -> bool:
    return isinstance(x, Real) and not isinstance(x, bool) and math.isfinite(x)


def _layered(meshes, name, levels):
    """Store one convex solid with matching CCW polygon vertices at each height."""
    n = len(levels[0][0])
    vertices = np.vstack([np.column_stack((ring, np.full(n, z))) for ring, z in levels])
    faces = None
    if meshes.exporting:
        # Inline point meshes are hulled directly by MuJoCo. OBJ also needs faces.
        last = (len(levels) - 1) * n
        faces = []
        for i in range(1, n - 1):
            faces.extend(((0, i + 1, i), (last, last + i, last + i + 1)))
        for layer in range(len(levels) - 1):
            for i in range(n):
                a, b = layer * n + i, layer * n + (i + 1) % n
                faces.extend(((a, b, b + n), (a, b + n, a + n)))
    return meshes.points(name, vertices, faces)


def _bored_visual(meshes, name, outline, bore, mouth, h, chamfer):
    """Watertight visual mesh of an external gear with a chamfered through-bore."""
    if not chamfer:
        return meshes.solid(f'{name}_visual', [(outline, [bore], -h, h)])
    verts: list[tuple[float, float, float]] = []
    faces: list[tuple[int, int, int]] = []

    def add(xy, z):
        idx = len(verts)
        verts.extend((float(p[0]), float(p[1]), float(z)) for p in xy)
        return idx

    for tri in pg.triangulate(outline, [mouth]):
        top, bot = add(tri, h), add(tri, -h)
        faces.extend(((top, top + 1, top + 2), (bot, bot + 2, bot + 1)))
    n = len(outline)
    bot_out, top_out = add(outline, -h), add(outline, h)
    for i in range(n):
        j = (i + 1) % n
        faces.extend(((bot_out + i, bot_out + j, top_out + j),
                      (bot_out + i, top_out + j, top_out + i)))
    m = len(bore)
    rings = [add(ring, z) for ring, z in ((mouth, -h), (bore, -h + chamfer),
                                          (bore, h - chamfer), (mouth, h))]
    for b0, t0 in zip(rings, rings[1:]):
        for i in range(m):
            j = (i + 1) % m
            faces.extend(((b0 + i, t0 + j, b0 + j), (b0 + i, t0 + i, t0 + j)))
    return meshes.points(f'{name}_visual', np.asarray(verts), np.asarray(faces))


def _collision_geom(body, mesh, density, offset):
    ET.SubElement(body, 'geom', {'name': mesh, 'type': 'mesh', 'mesh': mesh,
                                 'class': mj.COLLISION, 'density': mj.num(density), **offset})


def _bored_hub(hub, bore, mouth, half_width, chamfer):
    """Cut the convex hub on radial bisectors of the regular bore's corners."""
    # A ray from the center exits at the first outer supporting line it hits.
    edges = np.roll(hub, -1, axis=0) - hub
    outward = np.column_stack((edges[:, 1], -edges[:, 0]))
    support = np.sum(outward * hub, axis=1)
    directions = bore / np.linalg.norm(bore, axis=1, keepdims=True)
    ends = directions / np.max(directions @ (outward / support[:, None]).T, axis=1)[:, None]
    angles = np.arctan2(hub[:, 1], hub[:, 0])
    span = math.tau / len(bore)
    for i in range(len(bore)):
        j = (i + 1) % len(bore)
        offsets = (angles - i * span) % math.tau
        between = np.flatnonzero((offsets > 1e-10) & (offsets < span - 1e-10))
        between = between[np.argsort(offsets[between])]
        outer = np.vstack((ends[i], hub[between], ends[j]))
        land = np.vstack((outer, bore[[j, i]]))
        if chamfer:
            lip = np.vstack((outer, mouth[[j, i]]))
            yield [(lip, -half_width), (land, -half_width + chamfer),
                   (land, half_width - chamfer), (lip, half_width)]
        else:
            yield [(land, -half_width), (land, half_width)]


def add_spur(model, meshes, body, *, name, teeth, module, face_width, bore_diameter=0.,
             bore_chamfer=0., pressure_angle=20., tooth_width=.48, phase=0., density=7800.,
             pos=(0., 0., 0.)):
    """Add a spur gear centered at local pos, with its axis along +z.

    Lengths are in metres, density in kg/m³, and pressure_angle and phase in
    degrees. At phase zero one tooth points along +x. tooth_width is the
    fraction of the circular pitch occupied by a tooth at pitch radius. Both
    bore mouths have a 45-degree chamfer of axial depth bore_chamfer. The bore
    flats are tangent to the specified radius at every axial height. The caller
    owns the body, joints and transforms and sets up mjfit defaults.
    """
    if not isinstance(teeth, Integral) or isinstance(teeth, bool):
        raise ValueError("teeth must be an integer.")
    if not all(map(_real, (module, face_width, bore_diameter, bore_chamfer,
                           pressure_angle, tooth_width, phase, density))):
        raise ValueError("Spur gear parameters must be finite numbers.")
    if len(pos) != 3 or not all(map(_real, pos)):
        raise ValueError("pos must be three finite numbers.")
    if face_width <= 0 or density <= 0:
        raise ValueError("face_width and density must be positive.")
    if bore_diameter < 0 or bore_chamfer < 0 or 2 * bore_chamfer >= face_width:
        raise ValueError("Invalid bore diameter or chamfer depth for this face_width.")
    if not bore_diameter and bore_chamfer:
        raise ValueError("A bore_chamfer requires a bore.")
    dims = _gear._dimensions(teeth, module, math.radians(pressure_angle), 1., 1.25, tooth_width)
    if _gear._half_angle(dims['outer_radius'], dims) <= 0:
        raise ValueError("Tooth flanks cross before the tip; increase tooth_width.")
    outline = _gear._outline(dims, math.radians(phase))
    hub, teeth_polys = _gear._hub_and_teeth(outline, dims['root_radius'])
    h = face_width / 2
    offset = {'pos': mj.vec(pos)} if any(pos) else {}
    if bore_diameter:
        radius = bore_diameter / 2
        # Same axial land in both sharp/chamfered comparisons. Size its polygon
        # for the widest possible mouth at this face width and root radius.
        max_mouth = min(radius + h, dims['root_radius'])
        sides = len(shapes.circle(max_mouth, max_error=RADIAL_ERROR))
        bore = shapes.circle(radius, n=sides)
        mouth = bore * ((radius + bore_chamfer) / radius)
        if pg.min_rim(hub, mouth) <= 0:
            raise ValueError("The bore and its chamfer must fit inside the root polygon.")
        visual = _bored_visual(meshes, name, outline, bore, mouth, h, bore_chamfer)
        ET.SubElement(body, 'geom', {'name': visual, 'type': 'mesh', 'mesh': visual,
                                     'class': mj.VISUAL, 'rgba': _gear.RGBA[0], **offset})
        for i, levels in enumerate(_bored_hub(hub, bore, mouth, h, bore_chamfer)):
            mesh = _layered(meshes, f'{name}_hub_{i}', levels)
            _collision_geom(body, mesh, density, offset)
    else:
        visual = meshes.solid(f'{name}_visual', [(outline, [], -h, h)])
        ET.SubElement(body, 'geom', {'name': visual, 'type': 'mesh', 'mesh': visual,
                                     'class': mj.VISUAL, 'rgba': _gear.RGBA[0], **offset})
        mesh = meshes.prism(f'{name}_hub_0', hub, -h, h)
        _collision_geom(body, mesh, density, offset)
    for i, tooth in enumerate(teeth_polys):
        for j, piece in enumerate(pg.convex_pieces(tooth)):
            mesh = meshes.prism(f'{name}_tooth_{i}_{j}', piece, -h, h)
            _collision_geom(body, mesh, density, offset)


def add_shaft(model, meshes, body, *, name, diameter, length, chamfer=0., density=7800.,
              pos=(0., 0., 0.)):
    """Add a shaft along local +z from pos[2] to pos[2] + length, chamfered at its top.

    Distances are metres and density is kg/m³. Straight-section vertices lie
    on the requested diameter. For the 45-degree tip each flat moves inward
    by chamfer over the final chamfer metres. The tip must retain a flat end.
    """
    if not all(map(_real, (diameter, length, chamfer, density))):
        raise ValueError("Shaft parameters must be finite numbers.")
    if len(pos) != 3 or not all(map(_real, pos)):
        raise ValueError("pos must be three finite numbers.")
    if diameter <= 0 or length <= 0 or density <= 0:
        raise ValueError("diameter, length and density must be positive.")
    ring = shapes.circle(diameter / 2, max_error=RADIAL_ERROR)
    cosine = math.cos(math.pi / len(ring))
    ring *= cosine  # inscribed; the shaft fits the nominal cylinder at every clocking
    apothem = diameter / 2 * cosine
    if not 0 <= chamfer < min(length, apothem):
        raise ValueError("chamfer must be nonnegative and smaller than length and shaft apothem.")
    levels = [(ring, 0.), (ring, length - chamfer)]
    if chamfer:
        levels.append((ring * ((apothem - chamfer) / apothem), length))
    offset = {'pos': mj.vec(pos)} if any(pos) else {}
    mesh = _layered(meshes, f'{name}_shaft', levels)
    ET.SubElement(body, 'geom', {'name': f'{mesh}_visual', 'type': 'mesh', 'mesh': mesh,
                                 'class': mj.VISUAL, 'rgba': _gear.AXLE_RGBA, **offset})
    _collision_geom(body, mesh, density, offset)
