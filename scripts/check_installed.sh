#!/usr/bin/env sh
# Runtime and exported evidence for the five installed flight bodies.
# Older report and model snapshots are outside this regression suite.
set -eu
cd "$(dirname "$0")/.."
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python=python3
if [ -x .venv/bin/python ]; then
  python=.venv/bin/python
fi

"$python" -m ambac.twin.installed
"$python" -m ambac check
"$python" -c 'from ambac.twin.control.records import checker
for name in ("lock", "forecast", "learn"):
    checker(name)'
exec "$python" -m pytest -q --tb=short \
  tests/test_installed.py tests/test_motor_power.py tests/test_twin_ms_inputs.py \
  tests/test_twin_state.py tests/test_flight_records.py \
  tests/test_retained.py tests/test_screened.py tests/test_weftlark_*.py "$@"
