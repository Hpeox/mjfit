# Examples

Run from the repository root with the project venv. The assembly experiments run headlessly and write CSV traces and JSON checks.

```bash
../.venv/bin/python -m examples.assembly.run --case planet_correct
```

The [assembly example](assembly/README.md) lists replay and MJCF export commands. The existing interactive examples `drop_peg.py`, `spin_nut.py`, and `many_pegs.py` demonstrate the peg, thread, and batch assembly APIs. Each accepts `--help` for its arguments.
