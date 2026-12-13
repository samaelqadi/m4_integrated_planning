# Required upstream changes (not implemented here)

Keep the existing profile algorithms, V5 Cost Function and weighted-graph interface. Do not change backward crawling.

The corrected Global Planner has been tested independently with no rotation edges and a valid confirmed anchor. In the real generated graphs, every one of the 24 rotation-disabled paired runs failed before the first movement. Investigate and correct the following capability dependencies without changing the exploration policy or assuming unverified hardware:

- `m4_planning_core/heading_prm.py::build_heading_prm`: straight forward arcs are registered at exact arc headings and neighboring heading states are connected by rotation. Provide a physically validated way to change heading through supported forward movement, so useful forward connectivity is not dependent on in-place rotation. Do not invent curved paths without a feasibility provider or force all locations to be connected when physically unreachable.
- `m4_planning_core/heading_lattice.py::connect_heading_poses` and test launch attachment in `hidden.py::approach`: a confirmed launch pose must attach via valid forward trajectories, or already be represented by a confirmed graph node. Do not snap, silently change pose or assume rotation succeeded.
- `m4_planning_core/incremental_multimodal.py::retain_heading`: preserve a confirmed occupied pose across resampling even if no in-place rotation is feasible. Connect only validated movements; report unresolved attachment honestly if none exists.
- In-place rotation is optional and physically unverified. Publish/authorize it only when the capability is confirmed and the segment is validated. Report actual failures, withdraw unsupported movements and preserve the real confirmed anchor. Do not change backward-crawling behavior or V5 rotation coefficient.
- Supply trusted completion evidence via the existing attestation interface once the mission owner can establish that no reachable observable unexplored space remains. If heading-specific observation evidence is available, agree its contract before making additional exclusions. Node count or exhausted graph alone is not proof.

Reproduce the disabled-rotation failures, correct and regression-test each demonstrated issue, then replay all F/I/A with identical fixed conditions (including unavailable rotation, flight-assisted and genuine completion), count-based metrics, and no timers. I remains preferred if the release gates and comparative results justify it. Do not force a profile selection.
