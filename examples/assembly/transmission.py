"""Drive a pinion against a passive internal gear on fixed parallel axes."""
from __future__ import annotations

import csv
import math
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

from mjfit.assembly import Assembly


PINION, RING = 18, 54
MODULE, WIDTH, TOOTH_WIDTH = .003, .008, .48
DT, DURATION, STEADY = .0005, 2., .5
SPEED, RAMP, TORQUE = 6., .2, .02


def _model():
    scene = Assembly(timestep=DT, friction=0., condim=1, solver='PGS')
    distance = MODULE * (RING - PINION) / 2
    params = dict(module=MODULE, face_width=WIDTH, tooth_width=TOOTH_WIDTH)
    pinion = scene.body('pinion', pos=(distance, 0., 0.), joint='hinge')
    ring = scene.body('ring', joint='hinge')
    scene.spur(pinion, teeth=PINION, phase=math.pi / PINION, **params)
    scene.ring(ring, teeth=RING, **params)
    for body in (pinion, ring):
        body.find('joint').attrib.update(damping='.001', armature='1e-5')
    ET.SubElement(scene.model.section('actuator'), 'velocity', name='drive', joint='pinion_hinge',
                  kv='.02', forcerange=f'{-TORQUE} {TORQUE}', ctrlrange=f'0 {SPEED}')
    return mujoco.MjModel.from_xml_string(scene.xml())


def run(out_dir: Path) -> dict:
    """Save a sampled trajectory plus per-step tooth slip and contact statistics."""
    out_dir.mkdir(parents=True, exist_ok=True)
    model = _model()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    ratio = PINION / RING
    ring_pitch = 2 * math.pi / RING
    backlash_rad = (1 - 2 * TOOTH_WIDTH) * ring_pitch
    # Limit indentation to 10% of the smaller nominal tooth clearance.
    penetration_limit = .1 * min(.25 * MODULE, (1 - 2 * TOOTH_WIDTH) * math.pi * MODULE)
    # A loaded contact in each full pitch rules out coasting through a tooth.
    pitch = 2 * math.pi / PINION
    loaded_pitches = set()
    loaded_steps = 0
    start = None
    max_penetration = peak_speed = peak_torque = peak_normal = max_phase = 0.
    max_contacts = peak_constraints = 0
    cpu = 0.
    first = round(STEADY / DT)
    steps = round(DURATION / DT)
    with (out_dir / 'transmission.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['time_s', 'pinion_rad', 'ring_rad', 'pinion_rad_s', 'ring_rad_s',
                         'target_rad_s', 'motor_Nm', 'contacts', 'normal_load_N',
                         'penetration_m', 'ring_phase_error_rad'])
        for i in range(steps):
            data.ctrl[0] = SPEED * min(1., data.time / RAMP)
            before = time.process_time()
            mujoco.mj_step(model, data)
            cpu += time.process_time() - before
            # Contact/force values apply to the step ending at the recorded pose.
            pinion, ring = data.qpos
            phase = ring - ratio * pinion
            n = data.ncon
            penetration = max(0., -data.contact.dist.min()) if n else 0.
            # condim=1 makes the single constraint row a normal force in N.
            rows = data.contact.efc_address
            normal = float(np.sum(data.efc_force[rows[rows >= 0]]))
            max_penetration = max(max_penetration, penetration)
            max_contacts = max(max_contacts, n)
            peak_constraints = max(peak_constraints, data.nefc)
            peak_normal = max(peak_normal, normal)
            peak_speed = max(peak_speed, np.max(np.abs(data.qvel)))
            peak_torque = max(peak_torque, abs(data.actuator_force[0]))
            max_phase = max(max_phase, abs(phase))
            if i + 1 == first:
                start = data.qpos.copy()
            elif i + 1 > first and normal > 0.:
                loaded_steps += 1
                loaded_pitches.add(math.floor((pinion - start[0]) / pitch))
            if i == 0 or (i + 1) % round(.01 / DT) == 0:
                writer.writerow([data.time, pinion, ring, *data.qvel, data.ctrl[0],
                                 data.actuator_force[0], n, normal, penetration, phase])
    delta_pinion, delta_ring = data.qpos - start
    measured = float(delta_ring / delta_pinion) if delta_pinion > 0 else 0.
    complete = math.floor(delta_pinion / pitch)
    loaded = len(loaded_pitches.intersection(range(complete)))
    warnings = int(sum(data.warning.number))
    checks = {
        'same_direction_ratio': delta_ring > 0 and abs(measured / ratio - 1) < .005,
        'loaded_tooth_cycles': complete >= 3 and loaded == complete,
        'no_tooth_skip': max_phase < backlash_rad,
        'bounded_speed': peak_speed < 1.5 * SPEED,
        'limited_penetration': max_penetration < penetration_limit,
        'no_warnings': warnings == 0,
    }
    return {
        'passed': all(checks.values()), 'checks': {k: bool(v) for k, v in checks.items()},
        'expected_ratio': ratio, 'measured_ratio': measured,
        'relative_ratio_error': abs(measured / ratio - 1), 'relative_ratio_tolerance': .005,
        'stable_window_s': [STEADY, DURATION], 'delta_pinion_rad': float(delta_pinion),
        'delta_ring_rad': float(delta_ring), 'full_tooth_cycles': complete,
        'loaded_full_cycles': loaded, 'loaded_step_fraction': loaded_steps / (steps - first),
        'max_abs_phase_error_rad': float(max_phase), 'backlash_rad': backlash_rad,
        'max_penetration_m': float(max_penetration), 'penetration_limit_m': penetration_limit,
        'peak_speed_rad_s': float(peak_speed), 'peak_motor_Nm': float(peak_torque),
        'peak_normal_load_N': peak_normal, 'max_contacts': int(max_contacts),
        'peak_constraints': peak_constraints, 'peak_arena_bytes': data.maxuse_arena,
        'arena_bytes': model.narena, 'warnings': warnings, 'timestep_s': DT, 'simulated_s': float(data.time),
        'mean_cpu_us_per_step': cpu * 1e6 / steps,
    }
