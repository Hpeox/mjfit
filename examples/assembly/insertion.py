"""Deterministic shaft and planetary insertion fixtures with a bounded Cartesian gripper."""
from __future__ import annotations

import csv
import math
import time

import mujoco
import numpy as np

from mjfit import Assembly


MODULE, WIDTH = 0.003, 0.008
SUN, PLANET, RING = 18, 18, 54
CENTER = MODULE * (SUN + PLANET) / 2
BORE, JOURNAL, LENGTH = 0.0102, 0.010, 0.012
CHAMFER, OFFSET = 0.0006, 0.00055
START, SEAT = LENGTH + WIDTH / 2 + 0.002, WIDTH / 2
ALIGNED = math.pi / PLANET
CASES = ('shaft_aligned', 'shaft_large', 'shaft_chamfer', 'shaft_sharp',
         'planet_aligned', 'planet_correct', 'planet_locked',
         'planet_correct_half', 'planet_locked_half')
GROUPS = ('seat', 'shaft', 'sun', 'ring')


def scene(case):
    """Build the physical assets. Only the planet has generalized coordinates."""
    if case not in CASES:
        raise ValueError(f"Unknown insertion case {case!r}")
    planetary = case.startswith('planet')
    dt = 0.00025 if case.endswith('_half') else 0.0005
    s = Assembly(timestep=dt)
    x = CENTER if planetary else 0.
    phase_deg = 180. / RING if 'locked' in case else 0.
    gear_size = dict(module=MODULE, face_width=WIDTH)
    if planetary:
        s.spur(s.body('sun', pos=(0, 0, SEAT)), teeth=SUN, **gear_size)
        s.ring(s.body('ring', pos=(0, 0, SEAT)), teeth=RING, module=MODULE,
               face_width=WIDTH, phase=phase_deg)
    diameter = 0.0116 if case == 'shaft_large' else JOURNAL
    bevel = 0. if case == 'shaft_sharp' else CHAMFER
    s.shaft(s.body('post', pos=(x, 0, 0)), diameter=diameter, length=LENGTH,
            chamfer=bevel, seat_diameter=0.019, seat_thickness=0.003)
    offset = OFFSET if case in ('shaft_sharp', 'shaft_chamfer') else 0.
    quat = ((math.cos(ALIGNED / 2), 0., 0., math.sin(ALIGNED / 2))
            if case == 'planet_aligned' else None)
    # The holder balances the known weight, separately from its limited feed force.
    body = s.body('planet', pos=(x + offset, 0, START), quat=quat, joint='free', gravcomp=1.0)
    s.spur(body, teeth=PLANET, bore_diameter=BORE, bore_chamfer=bevel, **gear_size)
    return s.xml()


def _target(t, recovery, initial_yaw):
    """Piecewise linear reference in meters/radians. Hold each arrested state."""
    bottom = SEAT - 0.0003
    if recovery:
        times = (0., 0.6, 0.90, 1.32, 1.65, 2.08, 2.40)
        heights = (START, bottom, bottom, 0.013, 0.013, bottom, bottom)
        yaw = np.interp(t, (1.32, 1.65), (initial_yaw, ALIGNED))
    else:
        times, heights = (0., 0.60), (START, bottom)
        yaw = initial_yaw
    return np.interp(t, times, heights), yaw


def _phase_error(angle):
    return abs(math.remainder(angle - math.pi, 2 * math.pi))


def _check_outcome(case, trace, duration):
    settled = [r for r in trace if r['t_s'] >= duration - .08]
    stalled = [r for r in trace if .80 <= r['t_s'] < .90]
    checks = {}
    blocked = case in ('shaft_sharp', 'shaft_large') or 'locked' in case
    if blocked:
        checks.update(
            arrest_above_seat=all(r['z_m'] > SEAT + .004 for r in settled),
            loaded_obstruction=all(r['fz_N'] < -.25 and r['seat_N'] < .01
                                   and sum(r[g + '_N'] for g in GROUPS[1:]) > .2
                                   for r in settled),
        )
    else:
        checks.update(
            seat_support=all(abs(r['z_m'] - SEAT) < 30e-6 and r['seat_N'] > .1 for r in settled),
            journal_engaged=all(r['depth_m'] > LENGTH - 30e-6
                                and r['lateral_m'] + WIDTH / 2 * math.tan(r['tilt_rad']) < .000114
                                and r['tilt_rad'] < .003 for r in settled),
        )
        if case.startswith('planet'):
            # Tilt subtracts the worst axial displacement of either tooth tip.
            overlap = min(WIDTH - abs(r['z_m'] - SEAT) - .030 * math.sin(r['tilt_rad'])
                          for r in settled)
            phase_limit = 2 * math.pi * (.5 - .48) + .01
            checks.update(both_meshes_in_phase=all(max(r['sun_phase_rad'], r['ring_phase_rad'])
                                                   < phase_limit for r in settled),
                          full_tooth_overlap=overlap > WIDTH - .00013)
    if 'correct' in case or 'locked' in case:
        checks['initial_tooth_block'] = all(r['z_m'] >= SEAT + WIDTH - .00010 and r['fz_N'] < -.25
                                            and r['sun_N'] + r['ring_N'] > .2 for r in stalled)
        if 'locked' in case:
            checks['obstruction_changes_mesh'] = (all(r['sun_N'] > .2 for r in stalled)
                                                  and all(r['ring_N'] > .2 for r in settled))
        else:
            checks['both_faces_obstruct_entry'] = all(min(r['sun_N'], r['ring_N']) > .1
                                                      for r in stalled)
        checks['unloaded_before_turn'] = any(r['z_m'] > SEAT + WIDTH + .0003
                                             and r['sun_N'] + r['ring_N'] < .01
                                             for r in trace if 1.32 <= r['t_s'] < 1.40)
        checks['rotation_reached'] = abs(settled[-1]['yaw_rad'] - ALIGNED) < .01
    return checks


def run(case, out_dir):
    m = mujoco.MjModel.from_xml_string(scene(case))
    d = mujoco.MjData(m)
    planetary = case.startswith('planet')
    recovery = 'correct' in case or 'locked' in case
    initial_yaw = ALIGNED if case == 'planet_aligned' else 0.
    ring_phase = math.pi / RING if 'locked' in case else 0.
    mujoco.mj_forward(m, d)
    initial_ncon = d.ncon
    planet = m.body('planet').id
    x_ref = d.qpos[0]
    post_x = CENTER if planetary else 0.
    labels = np.full(m.ngeom, -1)
    for i in range(m.ngeom):
        if not (m.geom_contype[i] or m.geom_conaffinity[i]):
            continue
        body = m.body(m.geom_bodyid[i]).name
        if body == 'post':
            labels[i] = GROUPS.index('seat' if m.geom(i).name == 'post_seat' else 'shaft')
        elif body in ('sun', 'ring'):
            labels[i] = GROUPS.index(body)

    dt = m.opt.timestep
    duration = 2.40 if recovery else 0.90
    steps = round(duration / dt)
    stride = round(0.01 / dt)
    trace = []
    peak_contacts = peak_constraints = 0
    penetration = cpu = 0.
    finite = True
    rotation_error = np.zeros(3)
    wrench = np.zeros(6)
    for step in range(steps):
        t = step * dt
        z_target, yaw_target = _target(t, recovery, initial_yaw)
        xyz, quat = d.qpos[:3].copy(), d.qpos[3:].copy()
        velocity = d.qvel.copy()
        target_quat = np.array([math.cos(yaw_target / 2), 0, 0, math.sin(yaw_target / 2)])
        mujoco.mju_subQuat(rotation_error, target_quat, quat)
        force = np.clip((np.array([x_ref, 0., z_target]) - xyz) * [500., 500., 1600.]
                        - velocity[:3] * [13., 13., 26.], [-.25, -.25, -.55], [.25, .25, .55])
        torque_local = np.clip(rotation_error * [5., 5., .14] - velocity[3:] * [.024, .024, .005],
                               [-.018, -.018, -.009], [.018, .018, .009])
        d.xfrc_applied[planet, :3] = force
        mujoco.mju_rotVecQuat(d.xfrc_applied[planet, 3:], torque_local, quat)
        tic = time.process_time()
        mujoco.mj_step(m, d)
        cpu += time.process_time() - tic
        peak_contacts = max(peak_contacts, d.ncon)
        peak_constraints = max(peak_constraints, d.nefc)
        if d.ncon:
            penetration = max(penetration, -float(d.contact.dist.min()))
        finite = finite and np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all()
        if step % stride and step + 1 != steps:
            continue

        # mj_step solved contacts at the pre-integration pose stored above.
        R = d.xmat[planet].reshape(3, 3)
        yaw = math.atan2(R[1, 0], R[0, 0])
        tilt = math.acos(np.clip(R[2, 2], -1., 1.))
        normal = np.zeros(len(GROUPS))
        for j, contact in enumerate(d.contact):
            group = max(labels[contact.geom1], labels[contact.geom2])
            if group >= 0:
                mujoco.mj_contactForce(m, d, j, wrench)
                normal[group] += wrench[0]
        azimuth = math.atan2(xyz[1], xyz[0]) if planetary else 0.
        step_pen = max(0., -float(d.contact.dist.min())) if d.ncon else 0.
        row = dict(t_s=t, x_m=xyz[0], y_m=xyz[1], z_m=xyz[2], yaw_rad=yaw, tilt_rad=tilt,
                   depth_m=LENGTH - (xyz[2] - WIDTH / 2),
                   lateral_m=math.hypot(xyz[0] - post_x, xyz[1]),
                   z_ref_m=z_target, yaw_ref_rad=yaw_target, fx_N=force[0], fy_N=force[1],
                   fz_N=force[2], tx_Nm=torque_local[0], ty_Nm=torque_local[1],
                   tz_Nm=torque_local[2], ncon=d.ncon, nefc=d.nefc, penetration_m=step_pen)
        row.update({name + '_N': value for name, value in zip(GROUPS, normal)})
        if planetary:
            row['sun_phase_rad'] = _phase_error(
                SUN * azimuth + PLANET * (azimuth + math.pi - yaw)
            )
            row['ring_phase_rad'] = _phase_error(
                RING * (azimuth - ring_phase) - PLANET * (azimuth - yaw)
            )
        trace.append(row)

    with (out_dir / f'{case}.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=trace[0])
        writer.writeheader()
        writer.writerows(trace)
    checks = _check_outcome(case, trace, duration)
    checks.update(initial_separation=initial_ncon == 0, finite=bool(finite),
                  warning_free=all(w.number == 0 for w in d.warning),
                  penetration_below_20um=penetration < 20e-6)
    before_recovery = [row for row in trace if .80 <= row['t_s'] < .90]
    return dict(passed=bool(all(checks.values())),
                checks={k: bool(v) for k, v in checks.items()},
                trace=f'{case}.csv', timestep_s=dt, steps=steps, sim_s=d.time,
                cpu_us_per_step=cpu * 1e6 / steps, peak_contacts=peak_contacts,
                peak_constraints=peak_constraints, peak_arena_bytes=d.maxuse_arena,
                arena_bytes=m.narena, warnings=[w.number for w in d.warning],
                initial_ncon=initial_ncon, mass_kg=m.body_mass[planet],
                peak_penetration_m=penetration,
                pre_correction=before_recovery[-1] if recovery else None,
                final=trace[-1])
