"""Compose gear and journal collision geometry on user-selected MuJoCo bodies."""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET

from . import _mjcf as mj
from ._mount import add_shaft, add_spur
from ._ring import add_ring


class Assembly:
    """MJCF scene with shared mesh assets and the upstream stiff contact defaults.

    All lengths are meters. Geometry phase is in radians and pressure angle in
    degrees. Use each body's unique name as the default geometry prefix.
    """

    def __init__(self, *, timestep=0.0005, friction=0.18, condim=3, solver=None, mesh_dir=None):
        if not math.isfinite(timestep) or timestep <= 0:
            raise ValueError("timestep must be finite and positive")
        self.model = mj.Model('gear_assembly')
        self.model.contact_defaults(friction=friction, condim=condim, visual_classes=True)
        self.model.standalone(timestep=timestep, floor=False, floor_size=0.15,
                              light_pos=(0.10, -0.15, 0.25), solver=solver)
        self.meshes = mj.Meshes(self.model, mesh_dir)

    def body(self, name, *, pos=(0, 0, 0), joint='fixed'):
        """Create a fixed body, a z-axis hinge or a six-DOF free body."""
        if joint not in ('fixed', 'hinge', 'free'):
            raise ValueError("joint must be 'fixed', 'hinge' or 'free'")
        body = ET.SubElement(self.model.section('worldbody'), 'body', name=name,
                             pos=mj.vec(pos), childclass=mj.CLASS)
        if joint == 'hinge':
            ET.SubElement(body, 'joint', name=name + '_hinge', type='hinge', axis='0 0 1')
        elif joint == 'free':
            ET.SubElement(body, 'freejoint', name=name + '_free')
        return body

    def spur(self, body, **parameters):
        """Add an external spur gear centered on the body's xy plane."""
        parameters.setdefault('name', body.attrib['name'])
        add_spur(self.model, self.meshes, body, **parameters)

    def ring(self, body, **parameters):
        """Add an internal gear centered on the body's xy plane."""
        parameters.setdefault('name', body.attrib['name'])
        add_ring(self.model, self.meshes, body, **parameters)

    def shaft(self, body, *, diameter, length, seat_diameter=0., seat_thickness=0.,
              density=7800., **parameters):
        """Add a journal above z=0 and an optional cylindrical shoulder below it."""
        if not (math.isfinite(seat_diameter) and math.isfinite(seat_thickness)):
            raise ValueError("seat dimensions must be finite")
        shoulder = seat_diameter != 0 or seat_thickness != 0
        if shoulder and (seat_diameter <= diameter or seat_thickness <= 0):
            raise ValueError("the seat must be wider than the shaft and have positive thickness")
        parameters.setdefault('name', body.attrib['name'])
        add_shaft(self.model, self.meshes, body, diameter=diameter, length=length,
                  density=density, **parameters)
        if shoulder:
            ET.SubElement(body, 'geom', name=parameters['name'] + '_seat', type='cylinder',
                          size=mj.vec((seat_diameter / 2, seat_thickness / 2)),
                          pos=mj.vec((0, 0, -seat_thickness / 2)), density=mj.num(density),
                          rgba='0.35 0.38 0.40 1')

    def xml(self):
        """Return the composed scene as an MJCF string."""
        return self.model.to_xml()
