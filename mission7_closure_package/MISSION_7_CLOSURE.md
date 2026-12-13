# Mission 7 closure

## Owner decision

F is the approved default. I is the resource-efficient alternative and A is the validation baseline. Their parameter and transition settings are exact copies of the frozen benchmark recipes. The package manifest records the profile choices for future integration. Production algorithm code and runtime selection behavior were preserved. [Decision](FINAL_ALGORITHM_DECISION.md) · [Node-generation specification](FINAL_NODE_GENERATION_SPECIFICATION.md) · [Scalability assessment](SCALABILITY_ASSESSMENT.md)

## Fresh saved-result verification

The closure verifier reads the immutable campaign and frozen profile hashes and checks the original runner and source manifest. It validates the ledger, the single preserved J miss, the audit records, replay equivalence flags and the original review package checksums. It runs the existing numerical summarizer on temporary copies of the saved journals. All three table sets reproduced byte-for-byte, including paired differences, aggregate medians, resource distributions and Pareto tables.

The benchmark builds from observed world snapshots. The review traced the production builders and separate reference checks for native states and candidate policy, composition and directed transitions, and the accepted temporary attachments used by route search. The auditor uses physical fixture truth and observed raster and voxel evidence. The replay compares normalized graph and calibration inputs with independently audited fresh references and checks stable IDs through changes. Saved journals preserve outcomes and verification flags. Rechecking each individual sweep requires the original benchmark and fixtures.

The evidence contains 39 held-out fixtures in each part, 780 logical pairing rows, 491 ledger attempts (26 preflight, 360 in A and 105 in B), zero independent audit findings and 60 matched replay pairs. The sole feasible roadmap miss remains J at restricted_air_held_out, seed 73, with a verified direct alternative. The preserved consolidated regression reports 270 passed. Closure used zero new graph operations and the existing pytest transcript. [Fresh verification](VERIFICATION.txt) · [Regression transcript](evidence/pytest.txt) · [Historical campaign checks](evidence/campaign_verification.txt)

## Reproduction and external review

From the original repository root:

~~~bash
.venv/bin/python mission7_closure_package/verify_saved_results.py
(cd mission7_closure_package && sha256sum --check SHA256SUMS)
~~~

The verifier reads the original Mission 7 artifacts and uses the existing virtual environment. The source directory contains byte copies for external inspection. The evidence directory includes frozen inputs and provenance, selected replay and native records, retained-memory and route comparisons, and the original pytest output. The full evidence stays in the original Mission 7A and 7B packages. Start with the final decision, then the specification and scalability assessment, then this closure record and the verification transcript.

## Blockers and limitations

There is no unresolved correctness or evidence-integrity blocker to submitting this closure for external approval. Known limitations include the attempt ceiling, fixed-frame assumptions, global topology changes and finite probe grids. Timing and memory cover synthetic WSL fixtures and one six-frame replay. Hardware safety certification and Jetson performance are outside this evidence. External approval is pending. Mission 8 has not begun.
