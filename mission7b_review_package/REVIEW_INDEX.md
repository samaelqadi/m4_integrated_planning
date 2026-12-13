# Mission 7B technical review

1. Read MISSION_7_COMPARISON.md for the cross-candidate results and MISSION_7_PROGRESS.md for campaign scope and limitations.
2. Read results/frozen_plan.json and results/ALGORITHMS.md for the locked settings, equations, units, assumptions and software.
3. Review results/verification_B.json, results/pytest.txt and results/summary_B/ for completeness and the statistics for this part.
4. Review results/static.jsonl, results/native.jsonl, results/replay.jsonl, results/references.jsonl, results/probes.jsonl and results/operations.jsonl for raw measurements, flags and execution counts. Reuse records identify duplicate graph material. Operation numbers are global, so filtering by part leaves gaps.
5. Use the source and inputs directories with the reproduction commands in the comparison report. The source directory is a review copy of the relevant original repository files.
6. Run sha256sum -c SHA256SUMS from this directory to verify the package.

results/summary_AB/ contains the full ten-candidate comparison. The package journals contain this part’s own operations and outcomes. The final algorithm decision is reserved for the owner and external reviewer.
