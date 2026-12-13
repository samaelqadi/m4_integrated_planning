"""One fresh process per paired trial. No clocks or parameter search."""
import csv
import json
from pathlib import Path
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

spec=json.loads(Path('manifest.json').read_text())
split=sys.argv[1]
assert split in ('development','optimization','held_out')
coefficients=[spec['primary']]
if split=='optimization':
    coefficients+=spec['sensitivity']
cases=[(split,f,p,str(k)) for k in coefficients for f in spec[split] for p in spec['profiles']]


def trial(case):
    return json.loads(subprocess.check_output([sys.executable,'hidden.py',*case]))


with ThreadPoolExecutor(max_workers=2) as jobs, open(split+'.csv','w') as output:
    for i,row in enumerate(jobs.map(trial,cases)):
        if not i:
            writer=csv.DictWriter(output,fieldnames=row,lineterminator='\n')
            writer.writeheader()
        writer.writerow(row)
        output.flush()
