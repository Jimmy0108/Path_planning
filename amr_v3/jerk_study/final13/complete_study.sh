#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
while kill -0 "$1" 2>/dev/null; do sleep 15; done
test -f results/P9_Validation/completed.json
./run.sh confirm.py freeze maps
for stage in Confirm Dynamic; do
    ./run.sh confirm.py "$stage" > "logs/$stage.log" 2>&1
    ./run.sh results_table.py "$stage"
done
./run.sh audit.py Confirm Dynamic P9_LHS P9_Morris P9_Sobol P9_NSGA2 P9_ScalarEA P9_Parzen P9_Validation
echo verified
