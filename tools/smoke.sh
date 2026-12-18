#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../amr_v3/jerk_study/final13"
./run.sh retest.py stay 9101
./run.sh - <<'PY'
from storage import digest,sources
from pathlib import Path
import json
f=json.loads(Path('../results/freeze.json').read_text())
tag=digest([digest(f),sources(),digest(Path('inputs/M6.mat').read_bytes())])[:16]
p=next(Path('results').glob('Retest_'+tag+'_stay_9101_*/pair.json'))
r=json.loads(p.read_text())
assert [x['variant'] for x in r]==['G11J','G13']
assert r[0]['infeasibility']=='timeout' and r[1]['feasible'] and r[1]['detours']==1,r
print('PASS stay 9101',p)
PY
