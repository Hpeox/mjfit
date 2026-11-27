# Planetary assembly handoff

**Complete.** All four acceptance categories passed on CPU. The suite has 11 formal cases and one added regression file. The upstream baseline passed 268 tests and the integrated suite passed 269. The local release tag is `planetary-assembly-v1`. No open acceptance items or blockers remain.

## Completed sequence

1. Clone, inspect PR heads and establish a headless upstream baseline at 5833f465.
2. Port the ring and mount geometry into composable builders on a local branch.
3. Compile and interrogate collision hulls. Run deterministic dynamics, diagnose specific failures, compare two half-step trajectories.
4. Re-run upstream tests, review trajectories, pin the environment and commit code and evidence.

| Case and evidence key | Configuration | Required outcome | Result |
|---|---|---|---|
| geometry | One compiled compound fixture and input checks | Cavities, teeth, chamfers, masses and parameter bounds | Pass |
| transmission | Hinge pair, drive 18, follow 54 | Positive 1/3 angular displacement ratio | Pass |
| shaft_aligned | Nominal fit on axis | Seat | Pass |
| shaft_large | Oversize shaft | Arrest | Pass |
| shaft_chamfer | Eccentric approach, lead-ins | Center and seat | Pass |
| shaft_sharp | Same offset and fixture, square edges | Obstruct | Pass |
| planet_aligned | Fixed sun/ring, aligned free planet | Seat and mesh | Pass |
| planet_correct | Wrong planet yaw, bounded micro-rotation | Arrest then seat | Pass |
| planet_locked | Incompatible clocking of fixed ring | Arrest through same recovery | Pass |
| planet_correct_half | Same recovery at dt/2 | Retain success | Pass |
| planet_locked_half | Same obstruction at dt/2 | Retain arrest | Pass |

Config, expected and measured outcomes, commands and tolerance derivations are in the [validation report](docs/VALIDATION_REPORT.md). Each case name indexes the [structured evidence](docs/evidence/results.json). Dynamic cases also have a same-name compressed CSV in that directory.

Before dependencies, storage comprised the task directory (about 20 KiB) and about 852 KiB in /tmp. The pip cache was absent and 604 GiB was available. Use --no-cache-dir for pip. No batch parameter search.

## Handoff

The root agent owned the environment, integration, insertion fixture, physics acceptance and local commits. The ring agent owned the ring builder and transmission trajectory. The mount agent owned bore and shaft collision geometry. The upstream agent owned provenance, compiled geometry checks and independent evidence review.

Python 3.12.3 at /usr/bin/python3.12 created ../.venv/ using the standard venv module. This host lacks ensurepip for that interpreter. The venv interpreter invoked the distro pip entry point to bootstrap its own pip. sys.prefix is /home/hpeox/merge_mjfit/.venv and sys.base_prefix is /usr. Upstream regression and CPU-only experiments use this interpreter.

### Fixture decisions before implementation

At 3 mm module, the 18/18/54 teeth give a 54 mm sun-to-planet and ring-to-planet center distance. The axes lie on x. Both fixed gears have a tooth at +x. For the even planet tooth count, a 10 degree rotation of its profile from a tooth-on-axis reference places spaces at both +x and -x simultaneously. A planet yaw starting at zero can reach this pose above the gear faces, with the shaft still providing lateral guidance. In the negative fixture only the fixed ring is clocked a further half of its own tooth pitch. The sun and ring then demand planet phases separated by half a planet pitch. The nominal 0.1 mm radial journal clearance is small compared with the 4.71 mm half pitch at the pitch circle.

An axially compliant, force-limited test holder will approach from above, hold to measure a stall, back off to unload the faces, micro-rotate and re-approach. The negative and its time-step check use the same recovery commands. Shaft lead-in and square-edge cases share the same lateral preload and offset. Success requires collar support, shaft overlap and lateral/tilt alignment. The planetary fixture also requires full axial tooth overlap and simultaneous acceptable phase on both meshes.

## Baseline and first trajectories

The upstream CI suite passed 204/204 on MuJoCo 4.0.1. The pristine detached baseline in ../artifacts/baseline passed all 268 tests on MuJoCo 3.14.0, its published benchmark version. Circle and spur_pair both compiled and advanced 50 steps without warnings. Local integration adopts the #3 cavity and #5/#6 convex mount geometry.

The first full matrix ran 8/11. In the first square-edge control the gripper yielded laterally and the part pivoted over the tip. Peak indentation exceeded the 20 µm limit. In the incompatible-clock case a single loaded sun tooth tilted the workpiece by 0.95 degrees, lowering the center 0.397 mm below the horizontal stall estimate. Both dt values reproduced that behavior. Initial traces are in artifacts/acceptance/. The same revised alignment fixture was then applied to all nine insertion cases. The lateral stiffness is chosen so displacing the journal across the 0.45 mm excess offset needs 0.225 N, above the approximate flat-face friction scale (0.10 N) and below the available 45° lead-in guide force. The roll/pitch stiffness limits the deflection from a 0.55 N eccentric load at a 27 mm radius to about 0.003 rad. Geometry, feed, solver and thresholds are held fixed for the comparison.

## Final state

The three separate subagent assignments used GPT-6.2 Astra for ring physics and mount geometry, and GPT-6.2 Sol for provenance and independent evidence review. The integrated geometry and validation code are recorded in `8961f4c` and `0670542`, with post-review API/group unification on top of `40176fc`. The public API is `mjfit.Assembly` (`mjfit.assembly.Assembly`). The [assembly guide](docs/ASSEMBLY_GUIDE.md) includes geometry conventions, limits and an example. [Upstream provenance](docs/UPSTREAM.md) records PR heads and dependencies.

The common holder revision passed 11/11. Independent inspection of the contact traces motivated two additional checks on the same trajectories, identifying both load-bearing parts before correction and the ring as the final blocker for incompatible clocking. The final runner passed all cases including those checks. The raw output directory is `artifacts/final/`; a ready-to-load nominal scene is `artifacts/planet.xml`. The exported scene compiled at 10° yaw, 18 mm center height, six free DOFs and zero initial contacts.

Project storage, venv, wheel downloads, pip cache and test temporary outputs total approximately 0.8 GiB added. Approximately 603 GiB remained on the volume at delivery. For the next development session, use the existing venv and run `../.venv/bin/python -m examples.assembly.run --case planet_correct` from this repository. The CLI and pytest logs, pristine baseline worktree and the original task brief remain at the paths described above.
