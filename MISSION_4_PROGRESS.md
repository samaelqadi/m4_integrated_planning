# Mission 4 progress

Implemented direct straight flight, a local 3D lattice, and uniform and scrambled-Halton 3D PRMs with radius, capped KNN and capped backfill. The eight candidates use the existing directed FLY graph and edge-feature schema. Flight requires observed 3D evidence. The existing spherical validator rejects swept contact with occupied or unknown voxels or the map boundary. Independent audits use analytic truth and a separate segment-to-voxel distance calculation against the actual observed raster.

Direct builds validate the exact start, goal and single directed straight segment. The lattice uses adjacent cells in the bounded snapshot and an exact XYZ radius. PRMs reuse deterministic 3D sampling and ground's shared distance ordering and stopping rules. KNN checks at most K in-radius candidates. Backfill stops after K valid neighbors, the radius limit, or the per-source check budget B. Every accepted and rejected candidate remains traceable.

The graph schema and Cost Function inputs are preserved. Standalone FLY nodes retain metric XYZ and FLY mode. The pose identity helper adds a canonical yaw component for the orientation-independent sphere model. It does not command yaw. The common snapshot API and exact endpoint attachments let future incremental maintenance reference sampled positions and swept edges. An existing verified takeoff/landing staging pose attached to the flight roadmap in both directions in regression. Transition edges and the complete multimodal planner remain outside Mission 4.

## Compact development pilot

**40 timed builds, zero audit findings, and 176 passed, 2 deselected in 9.11s.** All variants used the same queries, clearance and seed 7 where applicable, with no optimization. The fixtures were open air, a narrow vertical passage, an overhead slab with a verified detour, a fully disconnected airspace partition, and an unknown-air band. The slab query and disconnected control were derived from existing development geometry. No method found a route across either negative control. Graph timing excludes independent audit and query evaluation. Retained sizes estimate graph objects. Separate untimed peak probes in open air measured 1.572 MB (local lattice) and 0.542 MB (halton backfill) in traced Python allocations, excluding the common input voxel raster.

| Candidate | Open m / moves | Narrow m / moves | Slab detour m / moves | Slab edges / checks | Slab CPU / wall ms | Slab graph kB |
|---|---:|---:|---:|---:|---:|---:|
| direct | 2.750 / 1 | 2.750 / 1 | Miss | 0 / 1 | 0.9 / 0.9 | 2.3 |
| local lattice | 2.869 / 5 | 2.846 / 5 | 3.177 / 5 | 1692 / 1820 | 253.5 / 253.5 | 847.5 |
| uniform radius | 3.055 / 5 | 2.814 / 4 | 3.255 / 5 | 1048 / 1094 | 157.5 / 157.5 | 536.6 |
| uniform knn | 3.320 / 5 | 2.834 / 6 | 3.303 / 4 | 592 / 615 | 82.3 / 82.3 | 332.6 |
| uniform backfill | 3.320 / 5 | 2.834 / 6 | 3.303 / 4 | 603 / 631 | 93.5 / 93.5 | 336.5 |
| halton radius | 3.039 / 5 | 2.777 / 4 | 3.253 / 5 | 1008 / 1062 | 143.9 / 143.8 | 502.7 |
| halton knn | 3.304 / 5 | 2.834 / 6 | 3.496 / 5 | 595 / 624 | 90.7 / 90.7 | 334.6 |
| halton backfill | 3.304 / 5 | 2.834 / 6 | 3.496 / 5 | 611 / 650 | 100.2 / 100.1 | 340.5 |

The pilot used clearance 0.15 m, lattice spacing 0.50 m, roadmap radius 1.00 m, K=8, backfill B=16, N=80 and at most 240 sampling attempts. There were 0 PRM sample-target shortfalls. Halton used all 240 attempts in the narrow-volume fixture. Under the slab, backfill added 11 valid uniform edges and 16 valid Halton edges over KNN without changing the shortest route for either sampler. The direct path's slab miss was expected because its only segment intersects the obstacle. [Pilot records](artifacts/mission_4_flight/pilot.txt) · [Peak allocations](artifacts/mission_4_flight/peak.json) · [Reproducibility manifest](artifacts/mission_4_flight/manifest.json) · [Test log](artifacts/mission_4_flight/pytest.txt)

## Proposed Mission 5 parameter space

- **Volume and density.** Estimate valid center volume V by midpoint probing of the represented airspace with the production stationary sphere validator. Use N = ceil(V/s³) and estimate acceptance p = V/V_sampling. Actual accepted unique positions and attempt count are separate. Log shortfalls when the hard cap is exhausted. The proposed binomial budget uses 0.8p as a stress estimate and a 5% target, subject to a hard cap. Halton points are dependent, so the modeled tail is a planning approximation.
- **Connection radius.** For the homogeneous sphere estimate use R = [3 k_target V / (4π(N−1))]^(1/3). The FFT autocorrelation of the valid 3D probe mask estimates the probability that two valid centers are within R. Multiplying that probability by N−1 gives the shape-aware expected candidate degree. Thin volumes and boundaries can make the sphere estimate optimistic. The model estimates candidate pairs, while observed swept validation determines real connectivity. Sub-probe distances use a half-pitch approximation for the zero-lag cell mass.
- **Observed limits.** At s=0.65 m and degree 8, open air estimated V=12.891 m³ and R=0.812 m by the sphere formula or 1.001 m by the shape model. The narrow volume estimated V=2.578 m³. At the 1.35 m cap its shape model estimated only 3.33 neighbors, so it returned no radius for degree 8. Record cap failures explicitly and refine probe pitch for thin traversable volumes.
- **Search preparation.** The linked specification defines fixed lattice pitch and radius ratio, fixed PRM N/R, adaptive s/degree/radius cap, K/B and attempt-cap ranges. Direct has no roadmap parameters. Compare paired sample prefixes where possible, report actual safe degree and reachability separately, and preserve representative blocked and unknown controls. [Trial calibration](artifacts/mission_4_flight/calibration.json) · [Mission 5 parameter space](artifacts/mission_4_flight/mission_5_parameter_space.json)

Sphere clearance, voxel geometry, the straight-segment flight model and unconstrained orientation are synthetic assumptions. The pilot does not establish flight dynamics, endurance, Mapping observability, certified transitions or Jetson performance. It uses one paired PRM seed, so differences are descriptive. Ground frozen profiles and historical artifacts remain untouched. Flight optimization and multimodal integration have not started.

Implementation and verification files: [flight builders and attachments](m4_planning_core/flight_graph.py), [shared candidate policy](m4_planning_core/prm.py), [3D calibration](m4_planning_core/flight_calibration.py), [independent flight audit](m4_planning_core/flight_reference.py), [pilot runner](scripts/benchmark_mission4.py) and [focused tests](test/test_flight_graph.py). Run `python -m scripts.benchmark_mission4` from the repository root to resume a compatible pilot.
