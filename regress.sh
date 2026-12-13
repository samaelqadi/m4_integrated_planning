set -eu
export MPLCONFIGDIR=${MPLCONFIGDIR:-/tmp/m4mpl}
bash integration/validation/run_tests.sh
(
cd integration
python3 - <<'PY'
import unittest,test_costfunction
result=unittest.TestResult()
unittest.defaultTestLoader.loadTestsFromModule(test_costfunction).run(result)
assert result.wasSuccessful() and result.testsRun==41,(result.errors,result.failures)
print('PASS cost',result.testsRun)
PY
)
python3 - <<'PY'
from tempfile import TemporaryDirectory
from pathlib import Path
from pytest import MonkeyPatch
import sys
sys.path.insert(0,"test")
import test_generation as t
with TemporaryDirectory() as folder:
    t.test_progressive_publication_noop_and_failed_frame(Path(folder))
t.test_attempt_ceiling_and_shortfall()
t.test_ground_only_observation_returns_no_flight()
with MonkeyPatch.context() as mp:
    t.test_exhausted_attempts_are_reported_at_cost_boundary(mp)
print('PASS generation 4')
PY
python3 check_stack.py
python3 verify_v5.py

python3 planner_correction/test_contract.py
python3 test_observation_targets.py
python3 test_autonomy.py
python3 test_scan_ids.py
