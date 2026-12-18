"""Acceptance gates before stochastic campaigns. All lengths in metres, angles rad."""
import json
from pathlib import Path
from baseline import ROUTES,VARIANTS
from planning import World
from runner import same_plan
from simulation import Leg
def rows(stage):
    return [json.loads(s) for s in Path('results',stage,'ledger.jsonl').read_text().splitlines()]
p5=rows('P5');p6=rows('P6')
assert len(p5)==360 and len(p6)==75
for m,i in ROUTES:
    for mode in ('fixed','native','shared'):
        for groups in (('G2','G3','G4'),('G8','G9')):
            trials=[t for t in p5 if t['group'] in groups and t['mode']==mode and t['map_id']==m and t['route']==i]
            assert len(trials)==len(groups) and len({r['reference_hash'] for r in trials})==1
    assert len({r['reference_hash'] for r in p6 if r['map_id']==m and r['route']==i})==1
assert all(not t['success'] and t['failure_reason']=='Eq34_omega_N_undefined' for t in p6 if t['model']=='strict_literal')
w=World('M3',3);leg=Leg(w,same_plan(w,'G8'),'S3')
assert leg.success and leg.info['fallback'] and leg.info['reference_clearance_lower_m']>=.1
print('Pairwise references P5/P6 identical. Strict literal explicitly blocked. Fallback verified.')
for stage in ('P3_control','P4_control','P5','P6'):
    for r in rows(stage):
        if r['success']:
            assert r['monitor_count']==0 and r['collision_count']==0 and r['actuator_feasible']
            assert r['clearance_lower_m']>=.1 and r['terminal_error_m']<=.05 and r['terminal_error_rad']<=.034907
print('All admitted successes satisfy motion, terminal and geometry gates.')
