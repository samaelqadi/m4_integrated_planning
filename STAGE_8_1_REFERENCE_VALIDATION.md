# Stage 8.1 — External reference validation

Inspected the three untracked helpers under `artifacts/` and the existing Git diff. The helpers contain disposable inspection commands; the existing Stage 7–9 implementation and artifacts belong to earlier work. Python 3.12.16, SciPy 1.18.0 and NumPy 2.5.5 are available. NetworkX, PythonRobotics and OMPL were absent from the project virtual environment at inspection.

SciPy and NetworkX checkpoint: the first 18 focused tests passed. The geometry audit already rejected a duplicated published WALK arc, so no fix was needed. NetworkX 3.4.2 was installed in a temporary target directory, leaving the project virtual environment unchanged.

## Results

- SciPy 1.18.0 agreed with the production radius and K-nearest candidate sets in 12 builds across open, doorway and corridor maps. The radius fixture tested one floating-point step inside and outside the cutoff, XYZ distances and equal-distance node-ID ordering. Production Halton passed translated-bound, seeded-prefix and base-2/base-3 stratum checks, and the unscrambled SciPy sequence matched hand-calculated values. The analytic footprint oracle agreed with all accepted sample sets. [Accepted-sample counts](artifacts/stage_8_1_reference_validation/accepted_samples.csv)
- NetworkX 3.4.2 agreed on edge IDs, degree, weak and strong components, isolates and six directed start-to-goal outcomes across three K-nearest builds. The reachability comparison shared the validated attachment edges.
- The analytic auditor passed all 12 ordinary builds and rejected an injected duplicate arc. The Stage 6 support-gate regressions also passed. No confirmed production or audit bug required a fix.
- PythonRobotics commit `ef64608ceb0012f2a0b3d532fddc80243e807cfa` matched the open-room edge set on shared Halton positions using only its roadmap generator. Its blocked-nearest fixture verified backfill after rejection. The production K cap instead counts candidates. [Pinned reference](https://github.com/AtsushiSakai/PythonRobotics/blob/ef64608ceb0012f2a0b3d532fddc80243e807cfa/PathPlanning/ProbabilisticRoadMap/probabilistic_road_map.py)
- OMPL 2.0.3 grew an open-room PRM and exported **37 vertices and 630 directed adjacency records** through PlannerData in the recorded run. Analytic checks passed for all extracted points and segments. The bounded grow time permits vertex counts to vary. This smoke check covers construction and extraction on convex flat ground. Obstacle and terrain equivalence remain outside its evidence.
- **100 tests passed in 5.49 s**, with no skips. Only the three inspected untracked helpers were removed. Their hashes are saved. Production sources and existing artifacts were preserved. [Test log](artifacts/stage_8_1_reference_validation/pytest.txt) · [Temporary-file manifest](artifacts/stage_8_1_reference_validation/removed_temporary_files.txt)

## Reproduction checkpoint

Run from the WSL repository root. References are installed in a temporary target, separate from the project virtual environment. Optional reference tests skip if their library is unavailable.

```bash
deps=$(mktemp -d)
.venv/bin/python -m pip install --only-binary=:all: --no-deps --target "$deps" networkx==3.4.2 ompl==2.0.3
curl -fsSL https://raw.githubusercontent.com/AtsushiSakai/PythonRobotics/ef64608ceb0012f2a0b3d532fddc80243e807cfa/PathPlanning/ProbabilisticRoadMap/probabilistic_road_map.py -o "$deps/probabilistic_road_map.py"
env -u PYTHONPATH -u PYTHONHOME PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 MPLBACKEND=Agg \
  M4_REFERENCE_DEPS="$deps" .venv/bin/python -m pytest -q --capture=tee-sys -p no:cacheprovider \
  test/test_stage8_1_references.py test/test_prm_knn.py test/test_stage6_support_gate.py
```
