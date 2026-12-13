# Observation-target integration candidate

This changes target eligibility in the integrated Stack. The previous three-node example chose edge 10 to a redundant location. The new test supplies node 3 alone and requires edge 12. A separate regression reproduced cancellation of a withdrawn target blocking subsequent transit. Planner-requested CANCELLED acknowledgements in observation mode no longer blacklist the edge. Actual failures still do.

## Integration contract

Use Stack with legacy_places=False (default). After observe and initial confirmed feedback, and after each terminal acknowledgement or map publication, supply an authoritative sparse snapshot before requesting another movement.

```python
rev = stack.revision
accepted = stack.update_targets(stack.id, rev.number, rev.map_revision,
                                confirmed_state_sequence, coverage_revision,
                                useful_node_ids)
if accepted:
    decision = stack.next()
```

All IDs and revisions use uint64. State sequence is the most recent accepted feedback sequence. Increase coverage_revision across the mission. Reject stale or mismatched events. On a rejected or invalid update stop dispatch until resynchronized. Serialize events. Resubmit only on new evidence or required refresh. An accepted update replaces the set and cancels any pending command. Settle it through the original cancellation and feedback contract. Updates must not be treated as successful execution.

Only supplied endpoints qualify. All eligible graph states remain transit options. A current-pose candidate waits for sensing with UNRESOLVED. Empty or missing evidence also gives UNRESOLVED with a confirmed anchor. Only independent completion evidence may produce COMPLETE. Remaining and history counters describe graph states, not outstanding regions. The native C++ standalone legacy API still supports location exploration. Use the integrated Stack for observation mode.

Mapping or Perception owns coverage and must deduplicate equivalent viewpoints, include distinct useful headings, retire redundant candidates and reissue failed observations appropriately. The planner counts supplied endpoints in its directed-trap heuristic. It cannot infer shared regions or optimize information gain from node IDs. Target refresh costs expected O(T) for T supplied viewpoints, invalidates route and SCC scores and leaves graph generation and pricing untouched. Existing FIFO worst case O(VE+V). No changes to V5 or generation profiles.

## Tests and limits

Run bash build.sh and bash regress.sh from the project root. See OBSERVATION_REGRESSION.txt. The F/I/A smoke test uses a controlled single-goal provider, not a physical coverage estimator. The new simulator hook is hidden.run(..., viewpoints=provider, authorize_air=policy, legacy_replay=False). provider(revision, confirmed_node_id, observed_floor, observed_air_or_None) returns active node IDs. No air edges are allowed by default in this mode. The existing authorization callback is graph-scoped. A real mission still requires an upstream maneuver-level flight gate and current observation evidence. No such external policy or coverage model is assumed here.

The older CLI, screenshots.sh, planner_correction replays and historical CSVs are explicitly legacy baselines. Their permissive flight fixture is unsuitable for mission evaluation. Follow SIMULATION_PROMPT.txt for new trials. No new performance or deployment claims.
