# Settings for the real M4 size

Robot: rolling 0.468 x 0.390 x 0.334 m, flying 0.468 x 0.537 x 0.282 m, 0.03 m safety margin.

| Role | Profile | Ground | Air |
|---|---|---|---|
| Main | I | Halton Backfill | Halton Backfill |
| Validation | A | H4 lattice | 3D lattice |
| Alternative | F | Halton Radius | Halton Backfill |

Values are in `config/profiles/real_scale.yaml`.

```python
from m4_planning_core.tuned_profiles import tuned_generator
generator = tuned_generator(map_id, config, "config/profiles/real_scale.yaml")  # main profile
```

`config` is the usual `MultimodalBuildConfig`, built for the robot with `build_robot_config`.
`GraphGenerator` without these settings now starts profile I, with the earlier, untuned values.

## Try it

```bash
pip install -r requirements-lock.txt
PYTHONPATH=. python examples/build_graph.py      # I, the main profile
PYTHONPATH=. python examples/build_graph.py A    # validation
PYTHONPATH=. python examples/build_graph.py F    # alternative
```

Use the same terrain and height limits as `examples/build_graph.py`; other limits were not tested.

## Results on 107 unseen synthetic maps

| Profile | Routes found, weakest map size | Surprise maps (9) | Harsh maps (24) | Map update, large map |
|---|---|---|---|---|
| I | 96.3% | 89.2% | 98.7% | 8.2 s |
| F | 96.3% | 89.2% | 98.1% | 7.9 s |
| A | 93.8% | 100% | 87.1% | 12.0 s |

I and F used 3 seeds. A gives the same graph for every seed.

## Limits

- Simulation only, with perfect maps. No sensor noise.
- Turning in place and drone tilt are not tested on the robot.
- The settings are well tuned, not proven the best possible.
