"""Reproduce the locked held-out comparison and optional completion contract probes."""
import concurrent.futures as cf
import itertools,json,sys,subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
spec=json.loads((ROOT/'manifest.json').read_text())
mode=sys.argv[1]
assert mode in ('natural','certificate','paired')
split='held_out' if mode!='certificate' else 'development'
out=ROOT/'planner_correction'/'results'/mode
out.mkdir(parents=True,exist_ok=True)
rotation=('enabled','disabled') if mode!='certificate' else ('enabled',)
cases=list(itertools.product(spec[split],spec['profiles'],rotation))
def trial(case):
    family,profile,cap=case
    dest=out/f'{family}.{profile}.{cap}.json'
    args=[sys.executable,str(ROOT/'planner_correction/replay.py'),split,family,profile,cap,'certificate' if mode=='paired' else mode]
    result=subprocess.run(args,cwd=ROOT,capture_output=True,text=True)
    if result.returncode:
        dest.with_suffix('.error.txt').write_text(result.stdout+result.stderr)
        raise RuntimeError(f'{case}: {result.stderr}')
    row=json.loads(result.stdout)
    dest.write_text(json.dumps(row,indent=2)+'\n')
    print(f'{family} {profile} {cap}: {row["status"]} coverage={row["coverage"]:.3f} moves={row["moves"]} turns={row["turns"]}',flush=True)
with cf.ThreadPoolExecutor(max_workers=2) as pool:
    list(pool.map(trial,cases))
