#!/bin/sh
# Run every gate script in sim/, one line of PASS/FAIL + wall time each.
# Usage: sh sim/run_gates.sh [gate ...]   (default: all)
cd "$(dirname "$0")/.." || exit 1
PY=.venv/bin/python
set -- ${*:-$(ls sim/score*.py | sed 's|sim/||')}
rc=0
for g in "$@"; do
  start=$(date +%s)
  out=$($PY "sim/$g" 2>&1)
  st=$?
  end=$(date +%s)
  if [ $st -eq 0 ]; then verdict=PASS; else verdict=FAIL; rc=1; fi
  printf '%-24s %s  %ss\n' "$g" "$verdict" "$((end - start))"
  if [ $st -ne 0 ]; then printf '%s\n' "$out" | tail -25 | sed 's/^/    /'; fi
done
exit $rc
