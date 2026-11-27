"""Inspect the compiled collision solids for the assembly geometry acceptance case."""
from __future__ import annotations

import math
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial import ConvexHull

from mjfit.assembly import Assembly

MODULE = 0.003
FACE = 0.008
BORE = 0.0102
SHAFT = 0.010
LENGTH = 0.012
CHAMFER = 0.0006
DENSITY = 7800.0
RIM = 2.5
# The bore circumscribes its nominal circle and the shaft is inscribed.
# Their polygon error is at most 4 um per surface. The 0.3 um allowance
# covers float32 compiler coordinates, the hull tolerance, and the 0.1 um
# final bisection bracket.
POLYGON_ERROR = 4e-6
MEASUREMENT_TOL = 0.3e-6
HULL_TOL = 50e-9


def _collision_solids(model, data, name):
    """Recover hull planes in the compiled body frame."""
    body = model.body(name).id
    body_rotation = data.xmat[body].reshape(3, 3)
    solids = []
    for geom in np.flatnonzero(model.geom_bodyid == body):
        if not (model.geom_contype[geom] or model.geom_conaffinity[geom]):
            continue
        if model.geom_type[geom] != mujoco.mjtGeom.mjGEOM_MESH:
            raise ValueError(f"Unexpected collision geom type {model.geom_type[geom]} on {name}")
        rotation = body_rotation.T @ data.geom_xmat[geom].reshape(3, 3)
        center = body_rotation.T @ (data.geom_xpos[geom] - data.xpos[body])
        mesh = model.geom_dataid[geom]
        start = model.mesh_vertadr[mesh]
        vertices = model.mesh_vert[start:start + model.mesh_vertnum[mesh]]
        points = vertices @ rotation.T + center
        hull = ConvexHull(points)
        solids.append((hull, points.min(axis=0), points.max(axis=0)))
    if not solids:
        raise ValueError(f"No collision geoms on {name}")
    return solids


def _contains(solids, point):
    for hull, low, high in solids:
        if np.all(point >= low - HULL_TOL) and np.all(point <= high + HULL_TOL):
            if np.all(hull.equations[:, :3] @ point + hull.equations[:, 3] <= HULL_TOL):
                return True
    return False


def _point(radius, angle, z=0.0):
    return np.array([radius * math.cos(angle), radius * math.sin(angle), z])


def _section(solids, z, nominal, material_at_center):
    """Measure the bore or shaft radius at 16 angles, near the design radius."""
    radii = []
    for angle in np.linspace(0.0, 2 * math.pi, 16, endpoint=False):
        low, high = nominal - 0.0002, nominal + 0.0002
        if (_contains(solids, _point(low, angle, z)) != material_at_center
                or _contains(solids, _point(high, angle, z)) == material_at_center):
            return {"passed": False, "nominal_radius_m": nominal,
                    "unbracketed_angle_rad": float(angle), "z_m": z}
        for _ in range(12):
            mid = (low + high) / 2
            if _contains(solids, _point(mid, angle, z)) == material_at_center:
                low = mid
            else:
                high = mid
        radii.append((low + high) / 2)
    lower = nominal - MEASUREMENT_TOL - (POLYGON_ERROR if material_at_center else 0)
    upper = nominal + MEASUREMENT_TOL + (0 if material_at_center else POLYGON_ERROR)
    return {"passed": lower <= min(radii) <= max(radii) <= upper,
            "nominal_radius_m": nominal, "min_radius_m": min(radii),
            "max_radius_m": max(radii), "allowed_radius_m": [lower, upper], "z_m": z}


def _mass(model, name, solids):
    body = model.body(name).id
    volume = sum(hull.volume for hull, _, _ in solids)
    mass = float(model.body_mass[body])
    inertia = model.body_inertia[body]
    center = model.body_ipos[body]
    expected_mass = volume * DENSITY
    # The center of mass lies on-axis. A chamfer shifts the shaft's center of
    # mass slightly below its nominal midpoint.
    centered = np.linalg.norm(center[:2]) <= 2e-6
    axial = 0 < center[2] < LENGTH / 2 if name == 'shaft' else abs(center[2]) <= 2e-6
    return {"passed": bool(centered and axial and np.all(inertia > 0)
                           and 2 * max(inertia) <= sum(inertia) * (1 + 1e-6)
                           and math.isclose(mass, expected_mass, rel_tol=1e-4)),
            "collision_geom_count": len(solids), "mass_kg": mass,
            "mass_from_collision_solids_kg": expected_mass,
            "principal_inertia_kg_m2": inertia.tolist(), "center_m": center.tolist()}


def _invalid_inputs():
    cases = (
        ('ring', {"teeth": 54, "module": MODULE, "face_width": FACE, "rim": 0.0}),
        ('spur', {"teeth": 18, "module": MODULE, "face_width": FACE, "bore_diameter": 0.06}),
        ('spur', {"teeth": 18, "module": MODULE, "face_width": FACE,
                  "bore_diameter": BORE, "bore_chamfer": FACE / 2}),
        ('shaft', {"diameter": SHAFT, "length": LENGTH, "chamfer": SHAFT / 2}),
    )
    outcomes = []
    for kind, options in cases:
        scene = Assembly()
        body = scene.body('invalid', joint='fixed')
        entry = {"kind": kind, "parameters": options, "passed": False}
        try:
            getattr(scene, kind)(body, **options)
        except ValueError as error:
            entry.update(passed=True, error=str(error))
        outcomes.append(entry)
    return {"passed": all(entry['passed'] for entry in outcomes), "outcomes": outcomes}


def run(out_dir: Path) -> dict:
    """Compile one fixed/hinged/free fixture and check its collision geometry."""
    out_dir.mkdir(parents=True, exist_ok=True)
    scene = Assembly()
    ring = scene.body('ring', joint='hinge')
    planet = scene.body('planet', pos=(0.054, 0.0, 0.018), joint='free')
    shaft = scene.body('shaft', pos=(0.054, 0.0, 0.0), joint='fixed')
    scene.ring(ring, teeth=54, module=MODULE, face_width=FACE, rim=RIM, density=DENSITY)
    scene.spur(planet, teeth=18, module=MODULE, face_width=FACE, bore_diameter=BORE,
               bore_chamfer=CHAMFER, density=DENSITY)
    scene.shaft(shaft, diameter=SHAFT, length=LENGTH, chamfer=CHAMFER, density=DENSITY)
    xml = scene.xml()
    (out_dir / 'geometry.xml').write_text(xml, encoding='utf-8')
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    ring_solids, planet_solids, shaft_solids = (
        _collision_solids(model, data, name) for name in ('ring', 'planet', 'shaft')
    )

    ring_pitch, planet_pitch = MODULE * 54 / 2, MODULE * 18 / 2
    outer_wall = ring_pitch + (1.25 + RIM) * MODULE
    probes = (
        ('ring_axis_empty', ring_solids, _point(0, 0), False),
        ('ring_cavity_clear_at_tip_radius', ring_solids,
         _point(ring_pitch - 1.05 * MODULE, 0), False),
        ('ring_tooth_at_pitch_radius', ring_solids, _point(ring_pitch, 0), True),
        ('ring_space_at_pitch_radius', ring_solids, _point(ring_pitch, math.pi / 54), False),
        ('ring_wall_near_outer_radius', ring_solids, _point(outer_wall - 0.00015, 0), True),
        ('ring_wall_outside_outer_radius', ring_solids, _point(outer_wall + 0.00015, 0), False),
        ('planet_tooth_at_pitch_radius', planet_solids, _point(planet_pitch, 0), True),
        ('planet_space_at_pitch_radius', planet_solids, _point(planet_pitch, math.pi / 18), False),
        ('planet_bore_axis_at_midplane', planet_solids, _point(0, 0), False),
        ('planet_bore_axis_at_upper_face', planet_solids, _point(0, 0, FACE / 2 - 0.0001), False),
        ('planet_bore_axis_at_lower_face', planet_solids, _point(0, 0, -FACE / 2 + 0.0001), False),
        ('shaft_axis_just_below_tip', shaft_solids, _point(0, 0, LENGTH - 0.00002), True),
        ('shaft_axis_above_tip', shaft_solids, _point(0, 0, LENGTH + 0.00002), False),
        ('shaft_axis_above_base', shaft_solids, _point(0, 0, 0.00002), True),
        ('shaft_axis_below_base', shaft_solids, _point(0, 0, -0.00002), False),
    )
    checks = {}
    for name, solids, point, expected in probes:
        measured = _contains(solids, point)
        checks[name] = {"passed": measured == expected, "point_m": point.tolist(),
                        "expected_material": expected, "measured_material": measured}
    half_chamfer = CHAMFER / 2
    checks.update({
        'straight_bore': _section(planet_solids, 0.0, BORE / 2, False),
        'upper_bore_chamfer': _section(planet_solids, FACE / 2 - half_chamfer,
                                       BORE / 2 + half_chamfer, False),
        'lower_bore_chamfer': _section(planet_solids, -FACE / 2 + half_chamfer,
                                       BORE / 2 + half_chamfer, False),
        'straight_shaft': _section(shaft_solids, LENGTH / 2, SHAFT / 2, True),
        'shaft_tip_chamfer': _section(shaft_solids, LENGTH - half_chamfer,
                                      SHAFT / 2 - half_chamfer, True),
        'invalid_inputs': _invalid_inputs(),
    })
    if checks['straight_bore']['passed'] and checks['straight_shaft']['passed']:
        minimum = checks['straight_bore']['min_radius_m'] - checks['straight_shaft']['max_radius_m']
        maximum = checks['straight_bore']['max_radius_m'] - checks['straight_shaft']['min_radius_m']
        nominal = (BORE - SHAFT) / 2
        lower = nominal - 2 * MEASUREMENT_TOL
        upper = nominal + 2 * (POLYGON_ERROR + MEASUREMENT_TOL)
        checks['straight_radial_fit'] = {
            "passed": lower <= minimum <= maximum <= upper,
            "nominal_radial_clearance_m": nominal,
            "lower_bound_m": minimum, "upper_bound_m": maximum,
            "allowed_radial_clearance_m": [lower, upper],
        }
    for name, solids in zip(('ring', 'planet', 'shaft'), (ring_solids, planet_solids, shaft_solids)):
        checks[f'{name}_mass'] = _mass(model, name, solids)
    joint_counts = {name: int(model.body_jntnum[model.body(name).id])
                    for name in ('ring', 'planet', 'shaft')}
    checks['body_joints'] = {
        "passed": joint_counts == {'ring': 1, 'planet': 1, 'shaft': 0} and model.nv == 7,
        "joint_counts": joint_counts, "nv": model.nv,
    }
    return {"passed": all(entry['passed'] for entry in checks.values()),
            "polygon_radial_error_m": POLYGON_ERROR, "measurement_tolerance_m": MEASUREMENT_TOL,
            "hull_tolerance_m": HULL_TOL, "checks": checks}
