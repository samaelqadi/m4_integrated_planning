# M4 Local Planner 1.0

The selected planner is bounded motion-primitive A* for crawling and authorized flight. It proposes local movement along an upstream-selected directed ticket, uses a supplied V5 quote provider, requests controller authorization, and returns control to the Global Planner when bounded local recovery is exhausted. The package includes the comparison implementations for reproducibility.

## Quick start

The core requires Python 3.12 or later and uses the standard library. From the extracted package:

```python
from local_planner import LocalPlanner

planner = LocalPlanner.for_m4(motion_control, quote_provider)
decision = planner.plan(ticket, evidence, confirmed_pose)
```

The caller supplies the controller, pricing provider, typed ticket, observed evidence and confirmed pose. See [INTERFACES.md](INTERFACES.md) for exact field definitions and feedback states. The adapter in [stack_adapter.py](local_planner/stack_adapter.py) translates the current supplied v2 Stack protocol into that typed contract. Graph Generation is external.

## Package contents

| Location | Contents |
|---|---|
| local_planner/ | Core planner, contracts, geometry checks, adapter, replaceable simulation providers, campaign and oracle |
| tests/ | Regression and independent public-interface tests |
| scripts/ | Local Planner validation, analysis and reproduction scripts |
| results/ | Raw simulation results, summaries, manifests and final blind-test evidence |
| [MISSION_PLAN.md](MISSION_PLAN.md) | Eleven implementation steps and acceptance evidence |
| [ARCHITECTURE_AND_INTERFACES.md](ARCHITECTURE_AND_INTERFACES.md) | Architecture and exact code-level inputs, outputs and feedback formats |
| [M4_Local_Planner_Architecture.pdf](M4_Local_Planner_Architecture.pdf) | One-page interface diagram |
| [BLIND_AUDIT.md](BLIND_AUDIT.md) | Release audit, fresh cases and limitations |
| [REPRODUCTION.md](REPRODUCTION.md) | Commands for testing with or without the external v2 provider |

Flight requires upstream authorization and either an infeasible crawl route or a strictly cheaper complete flight route including takeoff and landing. See [FLIGHT_POLICY.md](FLIGHT_POLICY.md). Robot geometry is supplied through capabilities; the dimension-based fixtures use explicitly simulated transformation envelopes.

The external Graph Generation, Weighted Graph, Global Planner and V5 implementation are obtained separately. Nav2 and PX4 are unnecessary.

## Validation status

The selected software package passed targeted integrated simulation acceptance (22 cases: 17 complete, 5 classified outcomes) and the fresh release checks described in [BLIND_AUDIT.md](BLIND_AUDIT.md). Software results are limited to the supplied models and exercised conditions. Wider randomized acceptance, final locked evaluation and the live Motion Controller contract remain open.

The original supplied upstream bundle is M4_Pre_Local_Planner_Fresh_Start_v2.zip, SHA-256 62db7a2c04a52b9fd245fd0ff6f217c45dd4b001851be66d1fea8d22c1ea30a5. Its source provenance is in [UPSTREAM_SOURCE_AUDIT.md](UPSTREAM_SOURCE_AUDIT.md).

Historical comparative evidence is labeled in [MISSION_PLAN.md](MISSION_PLAN.md) and [DECISIONS.md](DECISIONS.md). No final locked mission campaign is authorized by this release.

