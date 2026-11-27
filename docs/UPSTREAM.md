# Upstream provenance

The local `planetary-assembly` branch starts at [`younghyopark/mjfit`](https://github.com/younghyopark/mjfit) `main`, commit [`5833f465896e1e06bc4be4f003be847f5183a4db`](https://github.com/younghyopark/mjfit/commit/5833f465896e1e06bc4be4f003be847f5183a4db). The remote branch and pull request heads were checked on 2026-11-27. The baseline uses the `src/mjfit` package, ships `mjfit` as a CLI, and runs its core suite with `pytest -q --ignore-glob='tests/test_benchmark_*.py'` in upstream CI. The baseline suite passed 204 tests, including contact-driven external spur pairs, exact gear collision pieces, and round peg/hole geometry. A separate baseline smoke check compiled representative geometries and advanced them by 50 steps. See [the validation report](VALIDATION_REPORT.md) for environment and run evidence.

## Reviewed pull requests

| PR | Head SHA | Git ancestry and disposition |
| --- | --- | --- |
| [#3 Internal gears](https://github.com/younghyopark/mjfit/pull/3) | `a1b0ddd74441c29bb162d0e749e33ff1653c4af2` | Open. One independent commit by Matt Van Horn. The internal cavity profile and convex ring segmentation informed the ring builder. |
| [#5 Peg chamfers](https://github.com/younghyopark/mjfit/pull/5) | `40a5e546c9186563f391abd5a51a5505a6b65408` | Open. The two commits by JeanElsner introduce 45° edge offsets and convex lofts. These construction methods informed the mount geometry. The peg API changes stay upstream. |
| [#6 Bores and fixed shafts](https://github.com/younghyopark/mjfit/pull/6) | `0e0a622a2087a401f9fa19f348dd189de4e4571b` | Open. This head is a direct child of #5 and already contains both #5 commits. Its own commit by JeanElsner adds a decomposed bored hub, end lofts, and a shaft fixture. The local geometry combines those ideas with an independently sized shaft and a scene-level choice of joints. |
| [#2 Rack and pinion](https://github.com/younghyopark/mjfit/pull/2) | `e017a926f8585a7f6f3b425b54bff294603d8432` | Open. One independent commit by Matt Van Horn. Rack geometry is outside the planetary assembly scope. |

The first #5 commit is `146593d58b0d4b49d983065f85557d9ac3578c36`. A check of the remote branches and all published PRs found no other directly related update. All four branches diverged from the checked-out `main` at the baseline SHA.

## Integration decisions

A three-way merge preview of #3 and #6 flagged overlapping edits in `src/mjfit/_gear.py`, `tests/test_gear.py`, `docs/gears.md`, and `README.md`. The local integration resolves the overlap by selectively adapting the geometry into `_ring.py`, `_mount.py`, and `assembly.py` without merging or cherry-picking the candidate commits. It reuses the spur outline and hub decomposition from `_gear.py`. The ring keeps the empty toothed cavity using individual convex collision pieces with matching visual and collision rim boundaries. Each bored hub sector spans both end chamfers as a single convex mesh. Shaft and bore diameters and lead-ins are independent. The assembly scene controls body type, placement, actuation, and solver settings. The upstream peg-only chamfer interface, rack, and example-specific joint and motor defaults are outside the local port.

The repository retains the upstream [MIT license and copyright notice](../LICENSE). The PR links and SHAs above identify the source work used in the local geometry.

## Reproducing the ancestry check

Fetch the public PRs into local tracking refs and inspect their common ancestor and merge preview.

```bash
git fetch --no-tags upstream \
  refs/pull/3/head:refs/remotes/upstream/pr/3 \
  refs/pull/5/head:refs/remotes/upstream/pr/5 \
  refs/pull/6/head:refs/remotes/upstream/pr/6
git merge-base upstream/pr/5 upstream/pr/6
git merge-tree 5833f465896e1e06bc4be4f003be847f5183a4db upstream/pr/3 upstream/pr/6
```

## Local delivery revisions

The geometry integration commit is `8961f4ceabe35b3b11f54c9a6f85295228476fd0`, the acceptance runner commit is `06705429ff88171a204aeafe95c7f862ef1798dc`, and the initial documentation commit is `40176fcc78430fbd1c87432a084a95038b3ba84d`, followed by a post-review refinement unifying top-level `mjfit.Assembly` export, `standalone=False` composition, degree-based `phase`, visual/collision geom groups, and shoulder geometry checks. The local annotated tag `planetary-assembly-v1` identifies the complete delivery (`git rev-parse 'planetary-assembly-v1^{}'`).
