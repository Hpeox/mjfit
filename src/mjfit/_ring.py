"""Internal spur gear collision geometry adapted from upstream PR #3."""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from numbers import Integral, Real

import numpy as np

from . import _gear
from . import _mjcf as mj


def _real(x) -> bool:
    return isinstance(x, Real) and not isinstance(x, bool) and math.isfinite(x)


def add_ring(model, meshes, body, *, name, teeth, module, face_width,
             pressure_angle=20., tooth_width=.48, rim=2.5, density=7800., phase=0.,
             pos=(0., 0., 0.)):
    """Append a ring to an existing MJCF body, centered at local pos.

    Lengths are metres, pressure_angle and phase are in degrees, and density is
    kg/m³. An inward tooth points along +x at phase zero. At the pitch radius
    its thickness is tooth_width times the circular pitch. Tips lie one module
    inward, roots 1.25 modules outward, and the wall extends rim modules beyond
    the roots. The caller owns the body and its joints.
    """
    if not isinstance(teeth, Integral) or isinstance(teeth, bool) or teeth < 3:
        raise ValueError("teeth must be an integer of at least 3.")
    if not all(map(_real, (module, face_width, pressure_angle, tooth_width, rim, density, phase))):
        raise ValueError("Ring parameters must be finite numbers.")
    if len(pos) != 3 or not all(map(_real, pos)):
        raise ValueError("pos must be three finite numbers.")
    if min(face_width, rim, density) <= 0:
        raise ValueError("face_width, rim and density must be positive.")

    # The empty profile is an external outline: its teeth occupy ring spaces.
    # Swap addendum and dedendum, complement the pitch thickness and clock it
    # by half a tooth so phase describes material on both internal and spur gears.
    hole = _gear._dimensions(teeth, module, math.radians(pressure_angle),
                             1.25, 1., tooth_width)
    hole['half_tooth_angle_pitch'] = math.pi * (1 - tooth_width) / teeth
    if _gear._half_angle(hole['outer_radius'], hole) <= 0:
        raise ValueError("Ring spaces close before reaching their roots.")
    inner = _gear._outline(hole, math.radians(phase) + math.pi / teeth)
    radius = hole['outer_radius'] + rim * module
    outer = inner * (radius / np.linalg.norm(inner, axis=1))[:, None]
    half = face_width / 2
    offset = {'pos': mj.vec(pos)} if any(pos) else {}

    # Each angular strip is convex: its two boundaries are rays and its two
    # ends are chords. Radial flank edges below the base circle span zero
    # angle and partition adjacent strips without adding a solid of their own.
    ends = np.roll(outer, -1, axis=0)
    nonradial = np.linalg.norm(ends - outer, axis=1) > radius * 1e-12
    visual = meshes.solid(f'{name}_visual', [(outer[nonradial], [inner], -half, half)])
    ET.SubElement(body, 'geom', {'name': visual, 'class': mj.VISUAL, 'type': 'mesh',
                                 'mesh': visual, 'rgba': _gear.RGBA[1], **offset})
    for i in np.flatnonzero(nonradial):
        j = (i + 1) % len(inner)
        polygon = np.array([inner[i], outer[i], outer[j], inner[j]])
        mesh = meshes.prism(f'{name}_col_{i}', polygon, -half, half)
        ET.SubElement(body, 'geom', {'name': mesh, 'class': mj.COLLISION, 'type': 'mesh',
                                     'mesh': mesh, 'density': mj.num(density), **offset})
