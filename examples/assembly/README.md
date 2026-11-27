# Assembly acceptance runner

Invoke the runner as a module from the repository root. It accepts one case name or `all`, creates the output directory, and returns a nonzero status if a case fails. Each case writes its checks and metrics to `<case>.result.json`. Dynamic cases also write a CSV trajectory. The geometry case exports its compiled input as `geometry.xml`.

```bash
../.venv/bin/python -m examples.assembly.run --help
../.venv/bin/python -m examples.assembly.run --case planet_correct --out artifacts/recovery
../.venv/bin/python -m examples.assembly.run --case planet_aligned --xml artifacts/planet.xml
```

The exported insertion MJCF contains the parts and their initial poses. The Python runner supplies the holder forces at every step. See the [assembly guide](../../docs/ASSEMBLY_GUIDE.md) for the fixture and the [validation report](../../docs/VALIDATION_REPORT.md) for expected outcomes.
