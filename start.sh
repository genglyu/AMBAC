#!/usr/bin/env sh
set -eu
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python=python3
if [ -x .venv/bin/python ]; then
  python=.venv/bin/python
fi
if [ "$#" = 0 ]; then
  set -- --open
fi
exec "$python" -m ambac serve "$@"
