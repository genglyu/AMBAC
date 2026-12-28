#!/usr/bin/env sh
set -eu
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1
if [ "${1:-}" = "--twin" ]; then
  shift
  if [ -x .venv/bin/python ]; then
    exec .venv/bin/python -m ambac.twin.lab --open "$@"
  fi
  exec python3 -m ambac.twin.lab --open "$@"
fi
if [ -x .venv/bin/python ]; then
  exec .venv/bin/python -m ambac serve --open "$@"
fi
exec python3 -m ambac serve --open "$@"
