#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../amr_v3"
mkdir -p logs jerk_study/logs
matlab -singleCompThread -batch "addpath('matlab');verifyLab"
cp logs/{gaps,costs}_matlab.csv jerk_study/logs/
cd jerk_study
./checks.sh
./run.sh tests/preview_check.py
