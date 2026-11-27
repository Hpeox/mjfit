# Work plan and acceptance matrix

1. Clone, inspect PR heads and establish a headless upstream baseline at 5833f465.
2. Port the ring and mount geometry into composable builders on a local branch.
3. Compile and interrogate collision hulls. Run deterministic dynamics, diagnose specific failures, compare two half-step trajectories.
4. Re-run upstream tests, review trajectories, pin the environment and commit code and evidence.

| Case | Configuration | Required outcome |
|---|---|---|
| geometry | One compiled compound fixture and input checks | Cavities, teeth, chamfers, masses and parameter bounds |
| transmission | Hinge pair, drive 18, follow 54 | Positive 1/3 angular displacement ratio |
| shaft_aligned | Nominal fit on axis | Seat |
| shaft_large | Oversize shaft | Arrest |
| shaft_chamfer | Eccentric approach, lead-ins | Center and seat |
| shaft_sharp | Same offset and fixture, square edges | Obstruct |
| planet_aligned | Fixed sun/ring, aligned free planet | Seat and mesh |
| planet_correct | Wrong planet yaw, bounded micro-rotation | Arrest then seat |
| planet_locked | Incompatible clocking of fixed ring | Arrest through same recovery |
| planet_correct_half | Same recovery at dt/2 | Retain success |
| planet_locked_half | Same obstruction at dt/2 | Retain arrest |

Baseline storage before dependencies: user task file and directory about 20 KiB, pip cache absent, /tmp about 852 KiB, 604 GiB available. Use --no-cache-dir for pip. No batch parameter search.

## Handoff

Stage: upstream baseline. The initial checkout and the original brief are intact. Source edits start after the baseline run. The root agent owns the environment, integration, insertion fixture, physics acceptance and local commits. The ring agent owns the ring builder and transmission trajectory. The mount agent owns bore and shaft collision geometry. The upstream agent owns provenance, compiled geometry checks and independent evidence review.

Python 3.12.3 at /usr/bin/python3.12 created ../.venv/ using the standard venv module. This host lacks ensurepip for that interpreter. The venv interpreter invoked the distro pip entry point to bootstrap its own pip. sys.prefix is /home/hpeox/merge_mjfit/.venv and sys.base_prefix is /usr. Upstream regression and CPU-only experiments use this interpreter.

### Fixture decisions before implementation

At 3 mm module, the 18/18/54 teeth give a 54 mm sun-to-planet and ring-to-planet center distance. The axes lie on x. Both fixed gears have a tooth at +x. For the even planet tooth count, a 10 degree rotation of its profile from a tooth-on-axis reference places spaces at both +x and -x simultaneously. A planet yaw starting at zero can reach this pose above the gear faces, with the shaft still providing lateral guidance. In the negative fixture only the fixed ring is clocked a further half of its own tooth pitch. The sun and ring then demand planet phases separated by half a planet pitch. The nominal 0.1 mm radial journal clearance is small compared with the 4.71 mm half pitch at the pitch circle.

An axially compliant, force-limited test holder will approach from above, hold to measure a stall, back off to unload the faces, micro-rotate and re-approach. The negative and its time-step check use the same recovery commands. Shaft lead-in and square-edge cases share the same lateral preload and offset. Success requires collar support, shaft overlap and lateral/tilt alignment. The planetary fixture also requires full axial tooth overlap and simultaneous acceptable phase on both meshes.
