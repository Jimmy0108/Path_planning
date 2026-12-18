#!/usr/bin/env bash
# Single foreground study, sequential trials, new folders only.
set -euo pipefail
cd "$(dirname "$0")"
test -e configs/challenge.json
test ! -e reports/challenge_tests.log
./checks.sh | tee reports/challenge_tests.log
./run.sh audit.py Aim
./run.sh verify_aim.py >logs/Precision.log 2>&1
tail -12 logs/Precision.log
./run.sh audit.py Precision
./run_search.sh
