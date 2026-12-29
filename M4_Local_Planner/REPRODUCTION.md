# Reproduction

Use the extracted package root as the current directory.

## Standalone public-interface regression

```bash
python -m venv .test-env
source .test-env/bin/activate
python -m pip install -r requirements-validation.txt
export PYTHONPATH="$PWD"
python -m pytest -q tests/test_blind_public_contract.py
```

The public-interface suite has no external Graph Generation or Global Planner import. Its injected distance quote is a fixture, so it does not establish V5 pricing behavior.

## External v2 integration

Extract the verified M4 upstream source separately, build its native bridge as supplied, and point both environment variables at that source root. The upstream code is not part of this package.

```bash
export M4_PROVIDER_ROOT=/path/to/M4_Integrated_Upstream_V2_exec
export PYTHONPATH="$PWD:$M4_PROVIDER_ROOT"
python -m pytest -q -rs tests
```

The release used Python 3.12, Linux/WSL, SciPy 1.18.1, NumPy 2.6.0 and pytest 7.4.4.

## Fresh autonomous integration checks

```bash
mkdir -p results/blind_reproduction
for i in 11 12; do
  if (( i % 2 )); then rotations='on off'; else rotations='off on'; fi
  for rotation in $rotations; do
    python scripts/qualify_autonomous_integrated.py --case "gap_$rotation" \
      --cohort validation --random-index "$i" \
      --output "results/blind_reproduction/validation_${i}_${rotation}.json"
  done
done
```

Run the final 22-arm targeted integration qualification using the reproduction commands in [MISSION_PLAN.md](MISSION_PLAN.md). Its raw files and original manifests are included under results. The examples use count budgets only. No locked scenario generation or evaluation is required. CPU cycles are unavailable without Jetson PMU measurements.

