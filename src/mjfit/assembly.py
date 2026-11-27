"""Compose gear and journal collision geometry on user-selected MuJoCo bodies."""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from numbers import Real

import numpy as np

from . import _mjcf as mj
from ._mount import add_shaft, add_spur
from ._ring import add_ring

SEAT_RGBA = '0.35 0.38 0.40 1'


def _real(x) -> bool:
    return isinstance(x, Real) and not isinstance(x, bool) and math.isfinite(x)


def _vec(values, length: int, label: str) -> tuple[float, ...]:
    try:
        items = tuple(values)
    except TypeError as exc:
        raise ValueError(f"{label} must be {length} finite numbers.") from exc
    if len(items) != length or not all(map(_real, items)):
        raise ValueError(f"{label} must be {length} finite numbers.")
    return tuple(float(v) for v in items)


class Assembly:
    """MJCF scene with shared mesh assets and the upstream stiff contact defaults.

    Lengths are meters, densities are kg/m³, and angles are degrees. Use each
    body's unique name as the default geometry prefix.
    """

    def __init__(self, *, timestep=0.0005, friction=0.18, condim=3, solver=None,
                 standalone: bool = True, floor: bool = False, mesh_dir=None):
        if not isinstance(standalone, bool) or not isinstance(floor, bool):
            raise ValueError("standalone and floor must be booleans.")
        if not _real(timestep) or timestep <= 0:
            raise ValueError("timestep must be finite and positive.")
        if not standalone and (floor or solver is not None):
            raise ValueError("floor and solver require standalone=True.")
        self.model = mj.Model('gear_assembly')
        self.model.contact_defaults(friction=friction, condim=condim, visual_classes=True)
        if standalone:
            self.model.standalone(timestep=timestep, floor=floor, floor_size=0.15,
                                  light_pos=(0.10, -0.15, 0.25), solver=solver)
        self.meshes = mj.Meshes(self.model, mesh_dir)
        self._bodies: set[str] = set()
        self._prefixes: set[tuple[str, str]] = set()

    def _claim(self, body, parameters: dict, slot: str) -> str:
        prefix = parameters.setdefault('name', body.attrib['name'])
        if not isinstance(prefix, str) or not prefix:
            raise ValueError("Part name must be a nonempty string.")
        key = (prefix, slot)
        if key in self._prefixes:
            raise ValueError(f"Duplicate {slot} asset prefix {prefix!r}; pass a unique name=.")
        self._prefixes.add(key)
        return prefix

    def body(self, name: str, *, pos=(0, 0, 0), quat=None, joint='fixed',
             damping=None, armature=None, gravcomp: float = 0.0):
        """Create a fixed body, a z-axis hinge or a six-DOF free body."""
        if not isinstance(name, str) or not name or name in self._bodies:
            raise ValueError(f"Body name must be a unique nonempty string, got {name!r}.")
        if joint not in ('fixed', 'hinge', 'free'):
            raise ValueError("joint must be 'fixed', 'hinge' or 'free'.")
        if joint != 'hinge' and (damping is not None or armature is not None):
            raise ValueError("damping and armature require joint='hinge'.")
        if not _real(gravcomp):
            raise ValueError("gravcomp must be a finite number.")
        attrs = {'name': name, 'pos': mj.vec(_vec(pos, 3, 'pos')), 'childclass': mj.CLASS}
        if quat is not None:
            q = _vec(quat, 4, 'quat')
            if np.linalg.norm(q) <= 0:
                raise ValueError("quat must be nonzero.")
            attrs['quat'] = mj.vec(q)
        if gravcomp:
            attrs['gravcomp'] = mj.num(gravcomp)
        body = ET.SubElement(self.model.section('worldbody'), 'body', attrs)
        if joint == 'hinge':
            jattrs = {'name': name + '_hinge', 'type': 'hinge', 'axis': '0 0 1'}
            for label, value in (('damping', damping), ('armature', armature)):
                if value is not None:
                    if not _real(value) or value < 0:
                        raise ValueError(f"{label} must be a nonnegative number.")
                    jattrs[label] = mj.num(value)
            ET.SubElement(body, 'joint', jattrs)
        elif joint == 'free':
            ET.SubElement(body, 'freejoint', name=name + '_free')
        self._bodies.add(name)
        return body

    def spur(self, body, **parameters):
        """Add an external spur gear centered on the body's xy plane (or local pos)."""
        self._claim(body, parameters, 'gear')
        add_spur(self.model, self.meshes, body, **parameters)

    def ring(self, body, **parameters):
        """Add an internal gear centered on the body's xy plane (or local pos)."""
        self._claim(body, parameters, 'gear')
        add_ring(self.model, self.meshes, body, **parameters)

    def shaft(self, body, *, diameter, length, seat_diameter=0., seat_thickness=0.,
              density=7800., pos=(0., 0., 0.), **parameters):
        """Add a journal above local z=0 and an optional cylindrical shoulder below it."""
        if not (_real(seat_diameter) and _real(seat_thickness)):
            raise ValueError("seat dimensions must be finite numbers.")
        origin = _vec(pos, 3, 'pos')
        shoulder = seat_diameter != 0 or seat_thickness != 0
        if shoulder and (seat_diameter <= diameter or seat_thickness <= 0):
            raise ValueError("the seat must be wider than the shaft and have positive thickness")
        prefix = self._claim(body, parameters, 'shaft')
        add_shaft(self.model, self.meshes, body, diameter=diameter, length=length,
                  density=density, pos=origin, **parameters)
        if shoulder:
            seat_pos = mj.vec((origin[0], origin[1], origin[2] - seat_thickness / 2))
            seat_size = mj.vec((seat_diameter / 2, seat_thickness / 2))
            ET.SubElement(body, 'geom', {'name': f'{prefix}_seat_visual', 'type': 'cylinder',
                                         'class': mj.VISUAL, 'size': seat_size, 'pos': seat_pos,
                                         'rgba': SEAT_RGBA})
            ET.SubElement(body, 'geom', {'name': f'{prefix}_seat', 'type': 'cylinder',
                                         'class': mj.COLLISION, 'size': seat_size, 'pos': seat_pos,
                                         'density': mj.num(density)})

    def xml(self):
        """Return the composed scene as an MJCF string."""
        return self.model.to_xml()
