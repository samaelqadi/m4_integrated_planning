"""Export the verified Graph Generation, V5 and Global Planner source only."""
import argparse
from hashlib import sha256
from pathlib import Path
import subprocess
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("--repo",type=Path,required=True)
parser.add_argument("--revision",default="HEAD")
parser.add_argument("--output",type=Path,required=True)
parser.add_argument("--extract",type=Path,required=True)
args=parser.parse_args()

def git(*command):
    return subprocess.check_output(["git","-C",str(args.repo),*command])

revision=git("rev-parse",args.revision).decode().strip()
exact={
    "build.sh", "pyproject.toml", "MAPPING_INPUT_SCHEMA.md", "COST_OUTPUT_SCHEMA.md",
    "LANDING_SEARCH.md", "examples/build_graph.py", "test/test_landing_search.py",
    "test/test_tuned_profiles.py", "integration/stack.py", "integration/m4_costfunction.py",
    "integration/run_costfunction.py", "integration/exploration.py", "integration/native.cpp",
    "integration/m4_global_planner.hpp", "integration/test_costfunction.py",
    "integration/test_real_scale_stack.py", "integration/M4Kernel.dfy",
    "integration/example_requests.jsonl", "integration/example_results.jsonl",
    "integration/validation/run_tests.sh", "integration/validation/test.cpp",
}
tree=git("ls-tree","-r","--name-only",revision).decode().splitlines()
files=[f for f in tree if f in exact or f.startswith(("m4_planning_core/","config/"))]
assert exact<=set(files),sorted(exact-set(files))
assert all("local_planner" not in name.lower() and not name.endswith((".zip",".so",".pyc",".pyd")) for name in files)
entries={f:git("show",f"{revision}:{f}") for f in files}
entries["README.md"]=f"""# M4 Graph Generation, V5, Weighted Graph and Global Planner

- Graph Generation source: `final-graph` at `b3bbca0a60b63ae4ad99be7549bc63ef89587c34`.
- Stack source used for export: `{revision}`.
- Profile I is the default and enables the new landing search when using the tuned settings. Profile A is for validation. Profile F is an explicit alternative.
- The C++ Weighted Graph and Hybrid Weighted DFS–Nearest Neighbor 1.0 use the weights published by Cost Function V5.

The runtime receives observed `WorldModel` snapshots. The caller supplies approved movement limits and flight authorization, together with confirmed execution feedback. The examples use simulated limits. Ground and air safety evidence remain distinct. An unknown area cannot authorize a flight.

## Build and verify

Linux or WSL, Python 3.12, C++17, Python development headers.

```sh
python -m pip install numpy scipy PyYAML matplotlib pybind11==3.1.0 pytest
export PYTHONPATH="$PWD"
M4_COUNT_OPS=1 bash build.sh
python -m pytest -q integration/test_costfunction.py integration/test_real_scale_stack.py test/test_tuned_profiles.py test/test_landing_search.py
bash integration/validation/run_tests.sh
python examples/build_graph.py
```

Pass `profile_file="config/profiles/real_scale.yaml"` to `integration.stack.Stack` for the tuned Profile I. Standalone examples, schema documents and the directed landing-search regression are included. The package contains only these upstream planning components and their tests.
""".encode()
entries["SHA256SUMS"]="".join(f"{sha256(data).hexdigest()}  {name}\n" for name,data in sorted(entries.items())).encode()
assert not args.extract.exists()
with ZipFile(args.output,"x",compression=ZIP_DEFLATED) as archive:
    for name,data in sorted(entries.items()):
        record=ZipInfo(name)
        record.external_attr=(0o100755 if name.endswith(".sh") else 0o100644)<<16
        archive.writestr(record,data,compress_type=ZIP_DEFLATED)
with ZipFile(args.output) as archive:
    assert archive.testzip() is None and set(archive.namelist())==entries.keys()
    archive.extractall(args.extract)
    assert all((args.extract/name).read_bytes()==data for name,data in entries.items())
print(len(entries),"files",args.output.resolve(),sha256(args.output.read_bytes()).hexdigest())
