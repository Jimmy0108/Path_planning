"""P4 controller-sampling recovery and a separate conservative compatibility comparison."""
from runner import Lab,World,ROUTES,BASE
def run():
    """Re-evaluate S2/S3 with a reference-stage clearance fallback. Preserve original P4_control."""
    lab=Lab('P4_recovery')
    try:
        for name,idx in ROUTES:
            w=World(name,idx)
            for group in BASE[:4]:
                for s in ['S2','S3']:
                    lab.case(f'{name}_{idx}_{group}_{s}','compatibility_guard',w,group,s=s+'_guard',
                        mode='native',source='P2',extra={'variant':s})
        # Exact correction, no extra circle guard. Test that a failed reference conversion
        # does fall back rather than bypassing the uniform margin.
        r=lab.case('M3_3_G8_S3_retry','resampling_fallback',World('M3',3),'G8',s='S3',
            mode='native',source='P2',extra={'variant':'S3'})
        assert r['fallback'] and r['fallback_reason']=='reference_clearance' and r['plan_success']
    finally:lab.close()
if __name__=='__main__':run()
