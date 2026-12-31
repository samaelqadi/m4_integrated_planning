"""Combine the independent continuous reachability and exact residual audits.

This is a post-mission software qualification oracle. Its output is never an
input to Mapping, Graph Generation, the Global Planner or the Local Planner.
"""
import argparse
import json
from pathlib import Path


def certify(mission, coarse, exact):
    residual = {tuple(witness['cell']) for witness in coarse['potential_witnesses']}
    certified = set()
    for entry in exact:
        target = tuple(entry['target'])
        if target not in residual:
            raise ValueError('exact certificate does not match the residual audit')
        if not entry['actual_clear_views'] and (entry['possible_rectangles'] == 0
                or entry.get('refined_clearance_boxes') == 0):
            certified.add(target)
    missing = mission['mission_completion_missing_free_cells']
    if missing != coarse['raw_missing_free_cells']:
        raise ValueError('mission and independent observation replay disagree')
    if missing != coarse['certified_unobservable'] + len(residual):
        raise ValueError('independent residual accounting is incomplete')
    unobservable = coarse['certified_unobservable'] + len(certified)
    reachable = mission['mission_completion_required_free_cells'] - unobservable
    observed = mission['mission_completion_seen_free_cells']
    safety_keys = ('unsafe_approvals', 'execution_collisions', 'execution_unverified',
                   'unauthorized_dispatches', 'duplicate_dispatches')
    safety = all(mission[key] == 0 for key in safety_keys)
    dispatches = mission.get('combined_dispatches', mission['dispatches'])
    safety = safety and all(not dispatch['swept_oracle_failures'] for dispatch in dispatches)
    terminal = mission['global_terminal_status']
    verified = (safety and terminal in ('COMPLETE', 'NO_REACHABLE_TARGET')
                and observed == reachable and not residual - certified
                and mission['mission_completion_confirmed_localization'])
    return {'reachable_observation_verified': verified,
            'native_terminal_status': terminal,
            'raw_free_cells': mission['mission_completion_required_free_cells'],
            'observed_free_cells': observed,
            'certified_unobservable_cells': unobservable,
            'reachable_required_cells': reachable,
            'unresolved_cells': [list(cell) for cell in sorted(residual - certified)],
            'audited_dispatches': len(dispatches),
            'safety_counters': {key: mission[key] for key in safety_keys}}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('mission', 'coarse', 'exact', 'output'):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    result = certify(*(json.loads(path.read_text()) for path in (args.mission, args.coarse, args.exact)))
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))
    if not result['reachable_observation_verified']:
        raise SystemExit(1)
