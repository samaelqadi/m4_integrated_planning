# Graph Generation update

This page records the earlier `updated`-branch integration. See [Final Graph Generation integration](FINAL_GRAPH_INTEGRATION.md) for the current source and evidence.

Graph Generation source comes from `updated` at
`2283cbe4d55b7eb6775fa9f685a5a9e1758950db`. **I** is the default.
**A** is the validation profile. **F** is an explicit alternative.
The standalone Global Planner at `05194aa3ef882dc09240decba8679ba6d915bcd7`
uses the same C++ planner and binding as this stack.

The updated generator supports the rolling and flying dimensions in
`config/robots/m4_cylinder.yaml`. The integrated copy carries forward
confirmed-pose attachment and the rotation capability flag. Ground
attachments go through the updated overhead and swept-movement checks.
Airborne attachments use the configured flight shape and directed checks.
The adapter sends heading-aware nodes and versioned directed movement
records through V5. Its weights drive native Global Planner routing.
The Local Planner consumes the same normalized execution tickets.

## Configure

The caller supplies its deployment-approved terrain and motion limits and
owns flight authorization. Using the example configuration selects synthetic
limits for development.

```python
from pathlib import Path
from examples.build_graph import robot_config
from integration.stack import Stack

stack = Stack(
    graph_id="demo",
    frame="map",
    config=robot_config(),
    authorize_air=None,
    profile_file=Path("config/profiles/real_scale.yaml"),
    rotation_enabled=False,
    rotation_cost_per_rad=0.5,
)
```

This uses tuned Profile I. Set `profile="A"` for validation or
`profile="F"` to try the alternative. Calls that omit `profile_file`
continue using the built-in recipe so historical fixtures keep their
configured geometry and sampling parameters. Rotation is optional and
flight requires explicit upstream authorization. The example rotation
coefficient is a simulation input.

## Run the checks

Use Python 3.12, C++17 with development headers, NumPy, SciPy, PyYAML,
matplotlib, pybind11 3.1.0 and pytest. Commands are from the project root.

```sh
M4_COUNT_OPS=1 bash build.sh
export PYTHONPATH="$PWD"
python -m pytest -q integration/test_costfunction.py integration/test_real_scale_stack.py
bash integration/validation/run_tests.sh
```

The real-scale regression tests feed a partial observed map, reveal more of
it, and verify V5-priced graph updates, launch pose continuity, rotation
gating, flight denial and the first executable Global Planner edge. They also
check that the confirmed-pose connector respects an observed overhead beam.

In the four-component repository, run the full graph test suite and
`python check_stack.py` from the root. Then run the Local Planner suite and
incremental development missions.

```sh
python -m pytest -q -rs test
python check_stack.py
export M4_PROVIDER_ROOT="$PWD"
export PYTHONPATH="$PWD/M4_Local_Planner:$PWD"
cd M4_Local_Planner
python -m pytest -q -rs tests
python scripts/qualify_autonomous_integrated.py --case gap_mixed_off \
  --profile-file ../config/profiles/real_scale.yaml --output /tmp/m4-gap-profile-i.json
python scripts/qualify_incremental_cheaper_flight.py --output /tmp/m4-cheaper-flight.json
```

All mission evidence here is from simulation and development fixtures.
Hardware and locked mission qualification remain open.

## Results

- 751 Graph Generation, V5, and real-scale integration tests passed.
  Twelve optional external comparison tests were skipped because their backends
  were unavailable. All 177 Local Planner tests and all three Stack checks passed.
- The strict C++17 and ASan/UBSan Global Planner suites passed. Each exercised
  2,500 randomized directed graphs and 400 randomized heading graphs.
- All 14 built-in-settings autonomous mission checks met their expected outcome,
  including rotation on and off, a moving obstacle, denied flight, asymmetric
  transitions, and execution and feedback failures. The two cheaper-flight
  controls used the same observed-map update sequence before permission was
  applied. At the first comparable publication, the crawl cost was 32.9401 V5
  units and flight including takeoff and landing cost 22.6777. Authorized flight
  landed and reached the target. The denied run did not fly and stopped at its
  decision budget.
- The multiroom and maze development replays reused 45 and 31 previously
  verified moves, respectively. The updated stack completed the remaining 53
  and 104 moves with full fixture coverage and zero unsafe approvals,
  collisions, or unverified execution.
- In the paired clutter retest with built-in Profile I, the rotation-enabled
  run completed after 69 moves. With rotation unavailable, the planner
  reported `NO_REACHABLE_TARGET` after 23 moves.
- Tuned **I** completed the straight crawl, with rotation disabled. The tuned
  **I** gap cases and tuned **A** gap validation with rotation enabled
  returned `NO_REACHABLE_TARGET`. The corrected independent oracle verified
  a continuous crossing witness for the rerun of **I** with rotation off and
  **A** with rotation on. Under incremental observation, the simulator did
  not find a complete authorized takeoff, flight and landing route in the
  published graph. In the **I** rotation-off replay, no far-side landing
  with the required heading was available in the observed graph. The reruns
  recorded zero unsafe approvals, unverified executions or collisions.

See the [case summary](integration/graph_generation_validation/summary.json)
and the raw tuned gap reruns in the same directory. Mixed-mode mission
acceptance for tuned **I** and **A** remains open under incremental observations.
