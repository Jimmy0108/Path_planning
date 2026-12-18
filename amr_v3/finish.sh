#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
exec 9>logs/campaign.lock
flock -n 9
run_phase(){
 local stage=$1
 shift
 if [[ -f results/$stage/complete.flag ]]; then return; fi
 echo "$(date -u) begin $stage"
 ./run.sh "$@" >>"logs/$stage.log" 2>&1
 touch "results/$stage/complete.flag"
 echo "$(date -u) done $stage"
}
for t in Eq24_segments P6_segments P6_PID P3_LHS; do run_phase "$t" supplement.py "$t"; done
run_phase P5_MPPI sampling.py
for t in LHS Morris Sobol NSGA2 ScalarEA Parzen Validation; do run_phase "P9_$t" optimize.py "$t"; done
./run.sh audit_results.py $(python3 -c 'import pathlib; print(" ".join(p.parent.name for p in pathlib.Path("results").glob("*/summary.csv") if p.parent.name!="P10"))')
if [[ ! -f results/freeze.json ]]; then ./run.sh holdout.py freeze; fi
run_phase P10 holdout.py evaluate
./run.sh audit_results.py P10
./run.sh analysis_tables.py reports/tables
./run.sh publish.py reports/tables reports/final
echo "COMPLETE $(date -u)"
