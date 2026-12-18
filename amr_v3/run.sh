#!/usr/bin/env bash
# Limit scheduler utilization hint on the child process only. Host settings unchanged.
set -e
cd "$(dirname "$0")"
source env.sh
exec uclampset -M 675 nice -n 8 python3 -u "$@"
