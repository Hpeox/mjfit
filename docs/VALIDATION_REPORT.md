# Planetary assembly validation

All 11 formal cases passed on CPU. The suite covers one compiled geometry fixture, one internal transmission, four shaft insertions, three planet insertions and two half-step repeats. The single added regression file reuses the geometry case. The exact per-case checks, measurements and 10 ms traces are preserved in [results.json](evidence/results.json) and [the evidence directory](evidence/).

## Environment and reproduction

The project venv is `/home/hpeox/merge_mjfit/.venv`. Python 3.12.3, MuJoCo 3.14.0, NumPy 2.5.5, SciPy 1.18.1 and pytest 9.2.0 ran headlessly on Linux x86-64. The assembly example has fixed parameters with no random draws. The [environment pins](../requirements-assembly.txt) cover direct CPU/test dependencies. From the repository root run:

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
../.venv/bin/python -m examples.assembly.run --out artifacts/replay
../.venv/bin/python -m pytest -q
```

Use `--case <name>` to replay a single row. In this checkout raw formal outputs are under `artifacts/final/`. Each dynamic row also has a tracked `evidence/<name>.csv.gz`. The JSON keys match the case names. The baseline worktree, environment bootstrap logs, complete pytest logs and initial matrix logs are in the project-level `../artifacts/`.

| Checkout | Command or smoke case | Result |
|---|---|---|
| Pristine 5833f46, initially resolved MuJoCo 4.0.1 | Upstream CI command, `python -m pytest -q --ignore-glob='tests/test_benchmark_*.py'` | 204 passed in 27.33 s |
| Same checkout and engine | `mjfit.build` for `circle` and `spur_pair`, compile and step each 50 times | 34/51 geoms, both advanced 0.050 s, finite qpos, zero warnings |
| Pristine 5833f46, upstream benchmark MuJoCo 3.14.0 | Full `python -m pytest -q` with CPU benchmark dependencies | 268 passed in 152.17 s |
| Integrated checkout, same 3.14.0 environment | Full `python -m pytest -q` including the compiled geometry regression | 269 passed in 150.76 s |

## Acceptance matrix

Depth is shaft-tip height minus the nominal height of the planet's lower face. It starts at −2 mm. At full seating the 12 mm shaft passes through the 8 mm gear and protrudes 4 mm above it. Contact peaks and maximum penetration use every physics step. Step cost is mean process CPU microseconds inside `mj_step`, excluding model construction, Python control, diagnostics and I/O.

| Case | Configuration and required behavior | Measured outcome | Peak contacts / peak penetration | CPU µs/step |
|---|---|---|---|---:|
| geometry | Compiled ring, bored planet, shaft and shoulder. Detect solid teeth, empty spaces, true bore, chamfers, visual/collision groups, grid/OBJ export and invalid input | 31 checks passed. Sampled straight radial fit 99.902–106.055 µm | Static hull queries | — |
| transmission | 18-tooth driver and 54-tooth passive ring. Same-direction ratio +1/3 | +0.333324834, loaded contacts in 24/24 full tooth cycles | 6 / 11.50 µm | 29.1 |
| shaft_aligned | Centered journal, 0.1 mm radial clearance. Seat | Depth 12.000 mm, seat 0.480 N | 424 / 12.77 µm | 148.1 |
| shaft_large | 11.6 mm shaft in 10.2 mm bore. Arrest | Depth 0.500 mm, journal normal 0.780 N, seat unloaded | 424 / 10.85 µm | 145.2 |
| shaft_chamfer | 0.550 mm offset, 0.600 mm lead-ins. Guide onto seat | Depth 12.001 mm, lateral error 0.1003 mm, seat 0.558 N | 428 / 10.03 µm | 175.7 |
| shaft_sharp | Same offset and straight sizes, both edges square. Arrest | Depth 0.00024 mm, lateral error 0.4675 mm, journal 0.550 N | 182 / 14.48 µm | 28.5 |
| planet_aligned | Correct phase from above, fixed sun and ring. Mesh and seat | Depth 12.000 mm, yaw 10.000°, both meshes in phase | 424 / 12.77 µm | 172.8 |
| planet_correct | Start 10° out, hold against teeth, unload, micro-rotate and insert | First stop at depth 4.000 mm, final depth 12.000 mm, seat 0.480 N | 424 / 9.74 µm | 160.9 |
| planet_locked | Ring clocked half a ring pitch, same recovery. Stay blocked | Final depth 4.056 mm, ring 0.550 N, seat 0 N | 93 / 16.80 µm | 109.9 |
| planet_correct_half | Identical recoverable case at 0.25 ms | Depth 12.000 mm, yaw 10.000°, seat 0.480 N | 424 / 13.56 µm | 160.5 |
| planet_locked_half | Identical incompatible case at 0.25 ms | Depth 4.056 mm, yaw 9.932°, ring 0.550 N, seat 0 N | 93 / 16.04 µm | 110.3 |

## Collision geometry and transmission

The geometry check reconstructs hull planes and primitive cylinders from compiled geoms and transforms, filtering by collision flags and verifying that every body separates `mjfit_visual` (group 2) from `mjfit_collision` (group 3). It probes opposite material states at the pitch radius to distinguish teeth and spaces, and measures both bore mouths, the tip and the seating shoulder at 16 azimuths. The radial tolerance allows the 4 µm one-sided polygon error of each polygonalized part plus 0.3 µm per surface for float32 vertices, half-space inclusion and bisection. The example's ring, planet and shaft-with-shoulder have 648, 124 and two collision geoms respectively. Masses are 0.374075, 0.132115 and 0.013936 kg. Each agrees with density times the summed compiled convex volumes within 0.01%. Inertias are positive and satisfy the principal-moment triangle inequalities. Non-standalone `mjfit.grid` attachment, OBJ mesh export, and six invalid dimensions or types are also checked.

The transmission uses independent z hinges at 54 mm center distance, PGS, 0.5 ms step, frictionless normal contacts (`condim=1`), 0.001 N·m·s/rad damping and 1e-5 kg·m² armature on each hinge. One velocity actuator ramps to 6 rad/s in 0.2 s, with gain 0.02 N·m·s/rad and ±0.02 N·m limit. The passive ring has no actuator and there are no equality constraints. In the 0.5–2.0 s window the pinion turned 8.526176 rad and the ring 2.841986 rad. Relative ratio error was 0.00255%, inside the 0.5% bound. Across the simulated 2 s, maximum unwrapped ring phase error was 0.002301 rad versus 0.004654 rad total backlash. The peak normal load was 1.372 N and peak motor torque was 0.01710 N·m. Some steps coast within the backlash. Normal load was positive on 44.47% of steady steps and in every complete tooth cycle. The penetration bound was 10% of the smaller tangential backlash and tip-root clearance (37.70 µm).

## Insertion, loads and fit criteria

The fixed post has a 19 mm shoulder and 10 mm nominal journal. All insertion cases use the same six-DOF, weight-balanced holder, Newton contact solver, implicitfast integration, sliding friction 0.18, `condim=3`, and upstream `solref=(0.002,1)`, `solimp=(0.99,0.999,0.001,0.5,2)`. MuJoCo balances the approximately 1.30 N gear weight using body gravcomp. The controller applies an additional finite wrench at the free body's center of mass. XYZ stiffness is (500, 500, 1600) N/m, damping (13, 13, 26) N·s/m, per-axis limits (0.25, 0.25, 0.55) N. Roll, pitch and yaw stiffness is (5, 5, 0.14) N·m/rad, damping (0.024, 0.024, 0.005) N·m·s/rad, per-axis limits (0.018, 0.018, 0.009) N·m. The lateral reference remains at the initial offset even while chamfers guide the part inward. No step overwrites the free body's pose or velocity.

The first height reference travels from 18 to 3.7 mm in 0.60 s (23.83 mm/s), then holds. Simple runs end at 0.90 s. Recovery ramps the reference up to 13 mm by 1.32 s, turns 10° by 1.65 s, descends by 2.08 s and holds until 2.40 s. Every case starts with zero contacts. The logged contact forces are summed normal magnitudes for each mating part, so a bevel can produce a normal magnitude above the axial feed force. CSV wrench columns are controller forces in world XYZ and torques in local body axes. Insertion rows store pre-integration poses and contacts from that step (every 10 ms plus the final step at `duration - dt`). Transmission rows store the step-ending angles with the load applied during the step (every 10 ms through `duration`).

Success requires support throughout the sampled last 80 ms. Seat normal must exceed 0.1 N, center height must be within 30 µm of the seat pose and tilt below 0.003 rad (12 µm journal-end displacement over half a face width). Eccentricity plus this end displacement must stay below 114 µm, allowing the 100 µm fit, 8 µm polygon allowance and 6 µm local contact tolerance. The shaft must extend through the gear. Planetary success also requires at least 7.87 mm conservative axial tooth overlap and both wrapped pitch phases within 0.136 rad of centered mesh. The latter allows the half-backlash at pitch in tooth-cycle radians plus 0.01 rad (15 µm at the equivalent linear scale). At exact centered phase there is flank clearance. The teeth interleave axially while the shoulder carries the final axial load.

A blocked part must remain over 4 mm above its seated center under at least 0.25 N downward feed, with mating-part normal above 0.2 N and seat normal below 0.01 N. Recovery checks initial stall over 0.80–0.90 s and unloading before rotation. At 0.89 s in the recoverable case the sun and ring carried 0.262 and 0.288 N respectively. At 1.32 s both normals were zero with center z=12.641 mm and the journal still guiding the bore. Correcting the phase transferred the load to the seat. In the incompatible case the sun stopped the first attempt and the ring stopped the second. At the endpoint the center was 11.944 mm high, yaw was 9.931° and ring normal was 0.550 N. The half-step endpoint differed by less than 0.01 µm in depth; the change in yaw was about 0.0015°. Peak penetration changed by several micrometers in the successful half-step case and stayed inside the same 20 µm threshold (one fifth of nominal radial clearance). These two repeats verify the observed classifications for the stated fixture.

All final dynamics had zero MuJoCo warnings. The largest insertion peaks were 428 contacts and 1712 scalar constraints, with 888244 bytes of the 13631488-byte arena used. B peaked at six constraints. Insertion runtime ranges from 1800 steps per 0.90 s case to 9600 steps for a 2.40 s half-step repeat.

## Resolved issues and scope

The initial fixture produced 8/11 passes. Its 80 N/m lateral stiffness allowed the square-edge part to shift and pivot over the shaft. Its peak indentation reached 22.02 µm. With incompatible clocking, a one-sided tooth load tilted the gear by 0.95° and invalidated the horizontal stall-height criterion. The initial roll/pitch stiffness was 0.8 N·m/rad. The initial metrics and failing checks are preserved in [initial-failures.json](evidence/initial-failures.json). The final holder uses the stiffnesses above for **every** insertion. A 0.45 mm lateral correction now requires 0.225 N, above the approximate flat-face sliding scale of 0.10 N and within a 45° lead-in's guiding ability under 0.55 N feed. Roll/pitch stiffness limits deflection at a one-sided pitch-circle contact to about 0.003 rad. After this common fixture revision the control remained arrested and the chamfered gear seated. No acceptance threshold or clearance was increased. A square edge can pass with a more compliant holder, as the first trajectory shows.

Independent review reproduced the steady transmission ratio from the trace, checked the passive hinge, and compared pre-stall, unloading and endpoint loads for both planetary time steps. The assertions identify both initial load-bearing gears in recovery and specifically require ring load after the incompatible case's correction. Results apply to this rigid, weight-balanced, fixed-axis fixture and sampled spur geometry. Real manufacturing tolerance distributions, impact durability, elastic teeth and multi-planet load sharing were outside the experiment.

The project used about 0.8 GiB of new disk including the 552 MiB venv, source/worktrees, test outputs, downloaded wheels, approximately 1 MiB of pip cache and about 35 MiB of pytest temporary files. Baseline free space was 604 GiB and final free space about 603 GiB. The shared 50 GB budget was respected.
