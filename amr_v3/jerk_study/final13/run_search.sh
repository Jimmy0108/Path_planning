#!/usr/bin/env bash
# Sequential foreground P9 batches. Do not overwrite previous outputs.
set -euo pipefail
cd "$(dirname "$0")"
test -e reports/integrity/PairedPilot.json
test ! -e results/search_design_before_lhs.json
./run.sh tests/preview_check.py | tee reports/preview_checks.log
for stage in LHS Morris Sobol NSGA2 ScalarEA Parzen Validation; do
  ./run.sh optimize.py "$stage" >"logs/P9_${stage}.log" 2>&1
  tail -1 "logs/P9_${stage}.log"
done
