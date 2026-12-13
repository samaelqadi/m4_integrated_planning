# Stage 0 source audit

The original at `/home/amr/m4_ws/src/m4_planning_core` was inspected read-only. The standalone copy at `/home/amr/projects/m4_graph_generation` contains 16 byte-identical source, test and configuration files. The original package directory has no Git metadata.

## Active code and packaging

- `world.py` and `__init__.py` define and export the terrain contract. `synthetic.py`, `adapter.py` and `room.py` supply example inputs, convert them to that contract and construct the wall-and-door room from `config/room.yaml`.
- `walk_graph.py` is the active deterministic WALK builder. `walk_graph_visualization.py` draws the actual builder output, and `visualization.py` draws the elevation and occupancy layers. These modules and the terrain contract are reusable as the baseline.
- `demo_graph_sampling.py` is a separately tested teaching comparison. It stores candidate, accepted and rejected XY arrays and undirected edge pairs indexed by accepted sample order. Its lattice uses four-neighbour connectivity. Its seeded uniform roadmap connects pairs within the chosen radius. Both check the containing cell for known-free occupancy and finite elevation, with motion samples at most half a map cell apart. The demo has no footprint, height-step or multimodal validity. Its graphs and timings are illustrative.
- The active tests are `test/test_{adapter,demo_graph_sampling,room,visualization,walk_graph,world}.py`. The old `pytest.ini` pointed plain pytest at the experimental `tests/` directory. The standalone pytest configuration points at `test/`.
- The experimental `m4_planning_core/core/`, `tests/` and `config/params.yaml` were excluded. Their separate `PlanningGrid` and adapters include a synthetic default ceiling of 3.0 m. That value has no role in the active contract.
- Standalone `pyproject.toml` replaces the old ament-oriented `setup.py`, `setup.cfg`, `package.xml` and `resource/` metadata. The old README and pytest configuration were reviewed and replaced for the standalone checkout. The empty `conftest.py`, ament-generated lint and copyright tests, and caches were omitted. The old package's license field is a placeholder.
- Runtime imports require the standard library, NumPy for maps, PyYAML for room loading and Matplotlib for plots and the sampling demo. Pytest is a test dependency and setuptools is a build dependency. The active source has no ROS imports. Imports and functional tests were verified in an isolated virtual environment with ROS variables and system Python packages absent.

## World and WALK graph

`WorldModel` stores `geometry`, `elevation_m` and `occupancy`. `GridGeometry` stores rows, columns, cell resolution in metres and lower-left x/y origin in metres. Arrays use row/y and column/x order. Coordinate conversion uses cell centres and a half-open map domain. Elevation stores observed surface heights, with NaN for missing values. Ground occupancy independently stores UNKNOWN=-1, FREE=0 or OCCUPIED=1. Both arrays are validated, copied and marked read-only. The synthetic adapter converts centimetres to metres and maps external occupancy codes `-1, 0, 100` explicitly.

`WalkGraph` stores geometry and build settings plus tuples of candidates, nodes and edges. Candidate records carry coordinates and a state-check result, including a rejection reason. Accepted node records carry an ID, row, column, XYZ and WALK mode. An edge stores endpoint node IDs, horizontal and 3D lengths, signed elevation change and slope, plus WALK mode. Each undirected edge is stored once and has no edge ID. `adjacency()` computes a dictionary of sorted neighbour node IDs in both directions. The planned node/edge and incoming/outgoing dictionaries are absent.

`check_state()` checks map bounds, known-free centre and footprint occupancy, finite support heights and support-height variation across the circular footprint. `check_motion()` samples the straight segment, including endpoints, at intervals of at most one quarter of a map cell. It checks the footprint at each sample and the absolute height difference between successive samples. `WalkGraph` also validates unique node IDs, existing edge endpoints, unique undirected edges, absence of self-loops and positive finite lengths.

`build()` visits cell centres row by row at the configured stride and gives accepted nodes IDs of `row * cols + col`. It considers the right, next row and two forward diagonals, representing up to eight neighbours through undirected edges. Diagonals require both adjacent orthogonal lattice states. Every proposed connection must pass motion validation. Motion checks are discrete, and the implementation has no slope limit, traction model or overhead clearance check. The stored slope is a metric feature.

## Existing fixture values

All dimensions and limits below are synthetic test settings. No final M4 hardware values were supplied.

| Source | Existing settings |
| --- | --- |
| `config/room.yaml` | 5 × 5 m, 0.10 m cells, origin (0, 0), floor z = 0 m, wall height 2.0 m, wall x in [2.4, 2.6) m, doorway y in [2.0, 3.0) m. The 50 × 50 map has 80 occupied and 2,420 free cells. |
| Room WALK tests | 0.12 m footprint radius, 0.03 m support variation, 0.08 m step limit, stride 2 cells (0.20 m). |
| Step WALK test | 1 × 3 cells at 0.10 m, all free, heights [0, 0.15, 0.15] m. Radius 0 m, support variation 1.0 m, stride 1. The strict and permissive step limits are 0.08 m and 0.20 m. |
| Footprint WALK test | 3 × 3 cells at 0.10 m. Centre tested at (0.15, 0.15) m. Cell [1, 2] is occupied, unknown or free at 0.10 m elevation. Other cells are free and flat. Radius 0.11 m, support variation 0.05 m, step 0.08 m, stride 1. The test checks states. The golden script also runs the full builder on each of its three maps. |
| Terrain, adapter and plotting tests | The tiny external map is 2 × 3 cells at 0.5 m with 15 cm at the occupied cell and one missing height. World tests also use 3 × 4 cells at 0.1 m and 2 × 2 cells at 0.5 m. Room tests include 0.05 m cells and another room at origin (−2, 3) with floor z = 0.25 m, wall x in [0.4, 0.6) and doorway y in [5, 6). |
| Sampling demo and tests | Lattice spacing 0.20 m, roadmap radius 0.55 m, sample levels 35, 70, 130 and 220, seed 7 with seed 8 used for comparison. |

## Verification and remaining work

The clean WSL run passed all 75 functional cases with three Matplotlib pending-deprecation warnings. The historical copyright skip came from a ROS hook outside the standalone suite. The unchanged WALK plot also used a bold font fallback for a requested semibold label.

The baseline contains terrain input, validation, deterministic WALK generation, metric edge features and diagnostic plots. The real mapping format and actual robot limits are unresolved. The terrain contract carries no known-free 3D or ceiling evidence to validate flight. Map capabilities, FLY, TAKEOFF and LAND, the directed multimodal representation, shared sampling evaluation, Halton, revisioned GraphSnapshot, costs and incremental map updates remain future work. Path search belongs to the path-planning teammate.
