# Pre-Local-Planner integration audit

Based on M4_Autonomous_V5.zip. This private source tree ends at the movement and feedback interface. Global Planner source matches samaelqadi/m4_globalplanner 4897dfe.

The scan contract previously accepted True and floating point 1.0 as integer 1. The new regression failed before the check and passed after it. The authorization callback must also return genuine integer edge IDs. Near observations now skip per-heading dot products when visibility is independent of yaw. Skip 3D frontier extraction without flight states. All 200 seeded comparisons against the previous selector returned the same candidate sets.

See AUDIT_REGRESSION.txt. Reproduce with bash build.sh and bash regress.sh. The stored autonomous.csv is from the preceding release, not a new comparison. The new room regression reached full free-floor observation after 45 actions, 28 rotations and cost 12.90148. Independent proof changed UNRESOLVED to COMPLETE.

No claim of optimality, calibrated survivor detection or hardware readiness. The selector models a particular sensor and assumes successful scans at confirmed poses. It does not solve global minimum-cost coverage. The earlier 16-case trials had no flight authorization. Maneuver-level authorization and independent field completion evidence remain external. Historical scripts that explicitly request legacy replay must not be used to establish present flight policy compliance.
