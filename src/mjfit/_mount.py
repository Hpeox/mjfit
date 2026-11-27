"""Composable spur gears, through bores and mounting shafts.

The hub sectors and 45-degree section offsets adapt younghyopark/mjfit PRs
#5 and #6. Each section stack used here is convex. Keeping one hull per
sector avoids extra contact seams between a chamfer and its straight land.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET

import numpy as np

from . import _gear, shapes
from . import _mjcf as mj
from . import _polygon as pg

RADIAL_ERROR = 4e-6  # metres; bound for each approximated circular surface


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


def _geom(body, mesh, density, rgba):
    ET.SubElement(body, 'geom', {'name': mesh, 'type': 'mesh', 'mesh': mesh,
                                 'class': mj.CLASS, 'density': mj.num(density), 'rgba': rgba})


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
             bore_chamfer=0., pressure_angle=20., tooth_width=.48, phase=0., density=7800.):
    """Add a spur gear centered at the body's origin, with its axis along +z.

    Lengths are in metres, density in kg/m³, pressure_angle in degrees and
    phase in radians. At phase zero one tooth points along +x. tooth_width
    is the fraction of the circular pitch occupied by a tooth at pitch radius.
    Both bore mouths have a 45-degree chamfer of axial depth bore_chamfer.
    The bore flats are tangent to the specified radius at every axial height.
    The caller owns the body, joints and transforms and sets up mjfit defaults.
    """
    if not isinstance(teeth, (int, np.integer)) or isinstance(teeth, bool):
        raise ValueError("teeth must be an integer.")
    if not all(map(math.isfinite, (module, face_width, bore_diameter, bore_chamfer,
                                   pressure_angle, tooth_width, phase, density))):
        raise ValueError("Spur gear parameters must be finite.")
    if face_width <= 0 or density <= 0:
        raise ValueError("face_width and density must be positive.")
    if bore_diameter < 0 or bore_chamfer < 0 or 2 * bore_chamfer >= face_width:
        raise ValueError("Invalid bore diameter or chamfer depth for this face_width.")
    if not bore_diameter and bore_chamfer:
        raise ValueError("A bore_chamfer requires a bore.")
    dims = _gear._dimensions(teeth, module, math.radians(pressure_angle), 1., 1.25, tooth_width)
    if _gear._half_angle(dims['outer_radius'], dims) <= 0:
        raise ValueError("Tooth flanks cross before the tip; increase tooth_width.")
    outline = _gear._outline(dims, phase)
    hub, teeth_polys = _gear._hub_and_teeth(outline, dims['root_radius'])
    h = face_width / 2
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
        for i, levels in enumerate(_bored_hub(hub, bore, mouth, h, bore_chamfer)):
            mesh = _layered(meshes, f'{name}_hub_{i}', levels)
            _geom(body, mesh, density, _gear.RGBA[0])
    else:
        mesh = meshes.prism(f'{name}_hub_0', hub, -h, h)
        _geom(body, mesh, density, _gear.RGBA[0])
    for i, tooth in enumerate(teeth_polys):
        for j, piece in enumerate(pg.convex_pieces(tooth)):
            mesh = meshes.prism(f'{name}_tooth_{i}_{j}', piece, -h, h)
            _geom(body, mesh, density, _gear.RGBA[0])


def add_shaft(model, meshes, body, *, name, diameter, length, chamfer=0., density=7800.):
    """Add a shaft along local +z from 0 to length, chamfered at its top.

    Distances are metres and density is kg/m³. Straight-section vertices lie
    on the requested diameter. For the 45-degree tip each flat moves inward
    by chamfer over the final chamfer metres. The tip must retain a flat end.
    """
    if not all(map(math.isfinite, (diameter, length, chamfer, density))):
        raise ValueError("Shaft parameters must be finite.")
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
    mesh = _layered(meshes, f'{name}_shaft', levels)
    _geom(body, mesh, density, _gear.AXLE_RGBA)
