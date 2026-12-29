# Exact v2 Stack matrix status

This seven-method, two-rotation integration matrix targets **70 arms** across five simulated environment families. It uses the verified v2 provider tree (SHA-256 `703d950cd9f8e5e3a4474a399d0fedb8a465baecb02eb16a33bad1f3b99c7c5b`) and a separately instrumented native bridge. Graph Generation's `perf_counter` hook is stubbed; no computational timers or CPU-cycle estimates are used.

As of 2026-12-23, four families have all 14 arms: `corridor_above`, `open_room`, `takeoff_regions`, and `landing_regions`. The `flight_assisted` shard has **5/14** emitted rows. All five are `UNRESOLVED` at the 96-decision cap, with zero unsafe approvals and zero independent-oracle collisions. The official runner remains active on the next shuffled arm; the full 70-arm merge and summary are not available.

The four complete shards contain 56 arms, including one complete open-room mission. Together with the five flight-assisted rows, **61/70 expected rows** are present. Across those rows, observed outcomes are 1 `COMPLETE`, 48 `NO_REACHABLE_TARGET`, and 12 `UNRESOLVED`; there are zero unsafe approvals and zero independent-oracle collisions. A read-only stack snapshot from an earlier arm caught the adaptive candidate in the TEB-style obstacle-distance objective. Its details are historical point-in-time evidence in `ACTIVE_ARM_DIAGNOSTIC.md`, not a result for the currently active arm.

The six-case v2 qualification in `results/corrected_simulator_qualification.json` separately demonstrates a complete actual-Stack mission, actual Global Planner fallback, partial recovery, stale-feedback reconciliation, and an authorized 3D transition. That qualification does not substitute for the incomplete flight-assisted matrix or the new strict flight-policy tests.

Keep the active flight shard and its runner intact. Merge only after it reaches 14 rows. `scripts/merge_integrated_matrix_shards.py` verifies all 70 unique method/rotation/family keys, exact provider hashes, and no-timer manifests before writing a merged result.
