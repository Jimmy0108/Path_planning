#!/usr/bin/env bash
# Batch foreground verification. All inputs SI, rad, time s unless labelled.
set -euo pipefail
cd "$(dirname "$0")"
./run.sh configure.py
./checks.sh | tee reports/unit_checks.log
./run.sh audit.py MotionPilot
./run.sh compare_pilot.py > logs/PairedPilot.log 2>&1
tail -14 logs/PairedPilot.log
./run.sh audit.py PairedPilot
