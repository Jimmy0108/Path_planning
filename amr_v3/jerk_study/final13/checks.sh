#!/usr/bin/env bash
# Run SI unit checks in the isolated study.
set -euo pipefail
for test in math_check reference_motion drive_check motion_check design_check optimization_check; do
    ./run.sh "tests/$test.py"
done
echo 'All acceptance checks passed.'
