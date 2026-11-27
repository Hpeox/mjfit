# Gear and journal assemblies

## Create the environment

Use Python 3.12 and a standard-library venv in the project root, alongside the repository. From the repository run the three commands in the [README](../README.md). On the validation host the system interpreter has the venv module and distro pip but lacks ensurepip. This equivalent bootstrap installs pip into the isolated environment.

```bash
/usr/bin/python3.12 -m venv --without-pip ../.venv
../.venv/bin/python /usr/lib/python3/dist-packages/pip install --no-cache-dir --ignore-installed pip
../.venv/bin/python -c 'import sys; print(sys.executable, sys.prefix, sys.base_prefix); assert sys.prefix != sys.base_prefix'
../.venv/bin/python -m pip install --no-cache-dir -r requirements-assembly.txt -e '.[test]'
```

The [environment file](../requirements-assembly.txt) pins the physics engine, numeric libraries and CPU regression dependencies used in validation. A viewer or GPU is optional. Use the same interpreter for pytest, the runner and any project scripts.

## Compose parts

```python
import mjfit

a = mjfit.Assembly(timestep=0.0005)
sun = a.body('sun', pos=(0, 0, 0.004))                  # fixed by default
ring = a.body('ring', pos=(0, 0, 0.004), joint='hinge')  # +z axis
part = a.body('planet', pos=(0.054, 0, 0.018), joint='free', gravcomp=1.0)
post = a.body('post', pos=(0.054, 0, 0))
a.spur(sun, teeth=18, module=0.003, face_width=0.008)
a.ring(ring, teeth=54, module=0.003, face_width=0.008, rim=2.5)
a.spur(part, teeth=18, module=0.003, face_width=0.008,
       bore_diameter=0.0102, bore_chamfer=0.0006, phase=10.0)
a.shaft(post, diameter=0.010, length=0.012, chamfer=0.0006,
        seat_diameter=0.019, seat_thickness=0.003)
xml = a.xml()
```

`mjfit.Assembly` (also importable from `mjfit.assembly`) lets each body choose `'fixed'`, `'hinge'` (with optional `damping` and `armature`), or `'free'`, plus optional `quat=(w, x, y, z)` and `gravcomp`. Body names must be unique. A geometry call defaults its asset prefix to the body name and accepts an optional local `pos=(x, y, z)` offset; supply a unique `name=` when adding multiple gears or multiple shafts to one body. Every added part emits a watertight appearance geom in `mjfit_visual` (group 2) and convex collision solids in `mjfit_collision` (group 3, toggled with `3` in MuJoCo's viewer). Pass `standalone=False` to omit `<option>`, `<light>` and the floor for `mjfit.grid` or `MjSpec.attach`, or `mesh_dir=...` to export OBJ meshes alongside the XML. `Assembly` shares upstream contact defaults and accepts `friction` (default 0.18), `condim` (3), `timestep` (0.5 ms), `floor` (`False`), and the optional MJCF `solver` name.

| Argument | Meaning, default and domain |
|---|---|
| `teeth`, `module`, `face_width` | Required on both gears. Integer tooth count ≥3, positive module and face width in meters. The mesh must also satisfy the flank checks below. |
| `pressure_angle`, `tooth_width` | 20 degrees and 0.48. Angle strictly between 0 and 45 degrees. Pitch-circle material thickness as a fraction of the circular pitch, strictly between 0.1 and 0.8. Use matching module and pressure angle. |
| `phase` | Degrees, default 0, matching the package-wide angle convention. The local +x ray crosses a tooth at zero. Gears span local z from −face_width/2 to +face_width/2 around `pos`. |
| `rim` | Ring wall thickness beyond the tooth roots, in positive module multiples. Default 2.5. Outside radius is `module * (teeth/2 + 1.25 + rim)` at the polygon vertices. |
| `bore_diameter`, `bore_chamfer` | Default zero for a solid hub. A positive bore may have a 45° lead-in of axial depth `bore_chamfer` on both faces. Both dimensions are in meters. The largest mouth must fit strictly inside the polygonal root hub and the two chamfers must leave a positive straight land. |
| `diameter`, `length`, `chamfer` | Required positive journal diameter and length in meters. The shaft runs from local z=0 to length (plus `pos[2]`). Axial chamfer depth defaults to zero. It must be nonnegative and smaller than length and the section apothem. The top retains a flat tip. |
| `seat_diameter`, `seat_thickness` | Both default to zero. A shoulder extends below local z=0, with its upper face at z=0. Supply a diameter exceeding the shaft diameter and positive thickness. |
| `density` | Positive kg/m³, default 7800 for every added part. MuJoCo integrates each convex collision solid, including the shoulder. Visual meshes carry zero density. |

## Fit and approximation

For module m and tooth count N the pitch radius is mN/2. Addendum is one module and dedendum is 1.25 modules (3 mm and 3.75 mm here). Teeth follow the sampled upstream involute above the base circle with radial continuation below it. The ring cavity is the complementary external outline with the two heights exchanged. Every angular strip of material ends on the outer wall. Its own convex hull preserves the adjacent tooth space. For a bored spur gear, convex radial sectors tile the hub. Each sector includes its mouth bevel and straight land in the same hull. The tooth solids lie outside the hub.

Circumferential backlash at nominal pitch is `(1 - width_a - width_b) * pi * module`. With two widths of 0.48 this gives 0.377 mm total tangential play, approximately 0.1885 mm per side at centered clocking. Nominal radial tip-to-root clearance is 0.25 module (0.75 mm). Journal **diametral clearance** is bore diameter minus shaft diameter (0.200 mm). **Radial clearance** is half that difference (0.100 mm). These numbers refer to different surfaces and directions.

The bore flats are tangent to the specified bore circle. The shaft vertices lie on the specified shaft circle. Side count bounds the radial deviation of each surface by 4 µm. The clear straight radial fit can grow by up to 8 µm depending on clocking. A bore keeps the same side count when its chamfer changes. The radial offsets of bevel flats equal their axial depths. The acceptance case queries compiled geometry at multiple azimuths on both mouths, the tip and the shoulder.

These are sampled straight spur profiles. There are four flank intervals, two tip intervals and two root intervals per tooth in the upstream outline. Crossing flanks, a closed ring space, a disappearing root land, an oversized bore or an undersized shoulder are rejected. Profile shift, undercut generation, manufacturing fillets, tooth stress and arbitrary gear-pair compatibility require additional modeling. The verified envelope is the 18/18/54 set below at its nominal center distance. Check interference and motion for other counts, especially internal pairs with a small tooth-count difference.

## Replay the planetary fixture

See the [runner commands](../examples/assembly/README.md). The 3 mm module and 18/18/54 teeth satisfy `R = S + 2P`. Both mesh center distances are 54 mm. Sun and ring share the origin, with pitch radii of 27 and 81 mm respectively. Each has 8 mm face width and center z=4 mm. The post axis is at x=54 mm. Its seat is z=0 and its tip z=12 mm. The free planet starts centered at z=18 mm, with a 2 mm air gap below its lower face. Its correct orientation puts a tooth space on each side of the line of centers (10° yaw).

In the recovery case the free planet starts at 0°. It first meets both fixed gear faces with its shaft already partly inserted. The holder unloads upward, rotates through 10° over the faces, then descends. The incompatible case clocks only the fixed ring by 180°/54 (3.333°). The two required planet orientations then differ by 10°, or 4.71 mm measured along its pitch circle. The 0.100 mm radial journal fit and the 0.377 mm total backlash cannot accommodate this conflict. Both fixed gears remain fixed throughout the same commanded recovery. Inspect the [validation report](VALIDATION_REPORT.md) for forces and half-step results.
