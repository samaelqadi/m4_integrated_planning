"""Summarize actual recorded component work without timers or estimated cycles."""
import json
import math
import statistics
import sys
from pathlib import Path


COMPONENTS = ('local_operations', 'global_planner_operations', 'graph_generation_operations',
              'stack_v5_operations', 'map_evidence_operations', 'provider_operations')


def summarize(row):
    result = {}
    steps = row['steps']
    for component in COMPONENTS:
        names = sorted({name for step in steps for name in step.get(component, {})})
        counters = {}
        for name in names:
            values = sorted(step.get(component, {}).get(name, 0) for step in steps)
            counters[name] = {'total': sum(values), 'median': statistics.median(values),
                              'p95': values[math.ceil(.95 * len(values)) - 1],
                              'p99': values[math.ceil(.99 * len(values)) - 1],
                              'max': values[-1]}
        result[component] = counters
    return {'recorded_steps': len(steps), 'component_counters': result,
            'memory_peak_traced_bytes': row.get('mission_peak_traced_bytes')}


if __name__ == '__main__':
    files = [Path(path) for path in sys.argv[1:-1]]
    result = {path.name: summarize(json.loads(path.read_text())) for path in files}
    Path(sys.argv[-1]).write_text(json.dumps(result, indent=2) + '\n')
