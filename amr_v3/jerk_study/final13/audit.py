"""Check every completed trial against its raw files. No planner/controller calls."""
from pathlib import Path
import sys,json,gzip,hashlib,csv,time,math
import numpy as np
BATCHES=['Ideal','Stress','Events']
from storage import ROOT,digest,dump,utc
def read(stage):return list(map(json.loads,open(ROOT/stage/'ledger.jsonl')))
from model_sim import COLS,IDX
from plugins import A,V,C
from control import B,R,dt
def compare_trace(folder,row):
    """Recompute SI dynamics, RMS errors, safety events and limits from compressed raw CSV."""
    n=row['ticks']
    with gzip.open(folder/'ticks.csv.gz','rt') as f:
        columns=f.readline().strip().split(',')
        assert columns==COLS
        if not n:
            assert not row['success'] and not f.read().strip()
            return 0.
        a=np.loadtxt(f,delimiter=',',ndmin=2)
    assert a.shape==(n,len(COLS)),(row['run_id'],a.shape,n)
    x={k:a[:,i] for k,i in IDX.items()}
    assert np.isfinite(a[:,[IDX[k] for k in
           ['t_s','x_m','y_m','theta_rad','actual_v','actual_omega','applied_v','applied_omega',
            'wheel_R_radps','wheel_L_radps','clearance_lower_m','clearance_sampled_m','cte_m','callback_ms']]]).all()
    assert np.allclose(x['t_s'],np.arange(n)*dt,atol=1e-8)
    assert np.max(abs(a[1:,1:4]-a[:-1,-3:]),initial=0)<1e-7
    v=x['actual_v'];w=x['actual_omega'];h=.5*dt*w
    # Independently reconstruct the ground signal from wheel encoders and slip.
    rground=R*x['wheel_R_radps']*(1.-x['slip_R'])
    lground=R*x['wheel_L_radps']*(1.-x['slip_L'])
    assert max(abs(v-.5*(rground+lground)))<2e-8
    assert max(abs(w-(rground-lground)/(2*B)))<2e-8
    assert abs(dt*np.sum(abs(v))-row['distance_m'])<2e-7
    good=True
    for vel,ak,jk,vr,ar in ((v,'accel_peak_mps2','jerk_rms_mps3',V['v_max_mps'],A['accel_mps2']),
                             (w,'alpha_peak_radps2','angular_jerk_rms_radps3',A['omega_max_radps'],A['alpha_radps2'])):
        acc=np.diff(np.r_[0.,vel])/dt
        jerk=(acc[1:]-acc[:-1])/dt
        good=good and np.max(abs(vel))<=vr+1e-7 and np.max(abs(acc))<=ar+1e-7
        assert abs(np.max(abs(acc))-row[ak])<1e-7
        if n>1:
            assert abs(np.sqrt(np.dot(jerk,jerk)/len(jerk))-row[jk])<2e-6
    assert good==row['ground_within_envelope']
    assert int(np.sum(x['callback_ms']>C['soft_deadline_s']*1000))==row['deadline_misses']
    assert bool(row['success'] and good and row['deadline_feasible'])==row['feasible']
    l=v*dt*np.sinc(h/np.pi)
    yaw=x['theta_rad']+h
    errors=[x['x_m']+l*np.cos(yaw)-x['x_next_m'],x['y_m']+l*np.sin(yaw)-x['y_next_m'],
            np.arctan2(np.sin(yaw+h-x['theta_next_rad']),np.cos(yaw+h-x['theta_next_rad']))]
    err=np.abs(errors).max();assert err<2e-7,err
    mv=x['applied_v'];mw=x['applied_omega']
    assert np.max(abs(x['wheel_R_radps']-(mv+B*mw)/R))<1e-7
    assert np.max(abs(x['wheel_L_radps']-(mv-B*mw)/R))<1e-7
    assert np.max(abs(mv))<=V['v_max_mps']+1e-7 and np.max(abs(mw))<=A['omega_max_radps']+1e-7
    for field,rate in [('applied_v',A['accel_mps2']),('applied_omega',A['alpha_radps2']),
                       ('wheel_R_radps',A['wheel_accel_radps2']),('wheel_L_radps',A['wheel_accel_radps2'])]:
        assert np.abs(np.diff(np.r_[0,x[field]])).max()/dt<=rate+1e-6
    assert max(np.max(abs(x['wheel_R_radps'])),np.max(abs(x['wheel_L_radps'])))<=A['wheel_speed_radps']+1e-7
    assert abs(np.sqrt(np.mean(x['cte_m']**2))-row['cte_rmse_m'])<1e-7
    assert np.max(abs((x['x_m']-x['ref_x_m'])**2+(x['y_m']-x['ref_y_m'])**2-x['cte_m']**2))<1e-6
    assert np.all(x['clearance_lower_m']<=x['clearance_sampled_m']+1e-8)
    assert abs(x['clearance_lower_m'].min()-row['clearance_lower_m'])<1e-7
    assert int(np.sum(np.diff(np.r_[0,(x['clearance_sampled_m']<=1e-12).astype(int)])>0))==row['collision_count']
    assert bool(x['monitor'].any())==bool(row['monitor_count'])
    if row['success']:
        cfg=json.load(open(folder/'run_config.json'))
        gx,gy,gtheta=cfg['goal']
        theta_error=x['theta_next_rad'][-1]-gtheta
        assert abs(math.hypot(gx-x['x_next_m'][-1],gy-x['y_next_m'][-1])-row['terminal_error_m'])<2e-7
        assert abs(abs(math.atan2(math.sin(theta_error),math.cos(theta_error)))-row['terminal_error_rad'])<2e-7
        assert row['actuator_feasible'] and row['monitor_count']==row['collision_count']==0
        assert row['clearance_lower_m']>=A['d_safe_m'] and row['navigation_time_s']<=C['timeout_s']
        assert row['terminal_error_m']<=C['goal_m'] and row['terminal_error_rad']<=C['goal_rad']
        assert max(abs(mv[-1]),abs(mw[-1]))<1e-7
    if row.get('feasible'):
        assert row['success'] and row['deadline_feasible'] and row.get('ground_within_envelope',True)
    return err
def check(stage):
    """Run cardinality, config, output integrity, model/path identity and SHA256 checks."""
    root=ROOT/stage
    work=Path('reports/integrity');work.mkdir(parents=True,exist_ok=True)
    h=json.loads((root/'_sources/sha256.json').read_text())
    assert all(digest((root/'_sources'/k).read_bytes())==v for k,v in h.items())
    source=digest(h);rows=read(stage)
    assert {str(p.parent.relative_to(ROOT)) for p in root.glob('*/metrics.json')}=={r['run_id'] for r in rows}
    total=0;worst=0;match={};checkpoint=work/(stage+'.part')
    with checkpoint.open('w') as f:
        f.write('run_id,files_sha256,ticks,max_kinematic_error\n')
        for i,r in enumerate(rows):
            d=ROOT/r['run_id'];meta=json.loads((d/'run_config.json').read_text())
            stored=json.loads((d/'metrics.json').read_text())
            assert r==stored,(stage,d)
            cfg={k:meta[k] for k in ['protocol','start','goal','geometry_assumptions','footprint_m','map_file','rectangles_m','settings']}
            assert digest(cfg)==meta['config_hash']==r['config_hash'],d
            assert source==meta['code_hash']==r['code_hash']
            assert all((d/k).exists() for k in ['run.log','route.svg','path_raw.csv','path_final.csv'])
            if r.get('ticks'):
                assert meta['level']=='Kinematic Simulation'
                if stage in ('P5','P5_MPPI','P6','P7','P8','P10'):
                    k=r['map_id'],r['route'],r['planner'] if stage!='P10' else r['group']
                    assert match.setdefault(k,r['reference_hash'])==r['reference_hash']
            try:err=compare_trace(d,r) if 'ticks' in r else 0.
            except Exception:print('ERROR',d,flush=True);raise
            total+=r.get('ticks',0);worst=max(worst,err)
            sha=digest({p.name:digest(p.read_bytes()) for p in d.iterdir() if p.is_file()})
            print(r['run_id'],sha,r.get('ticks',0),err,sep=',',file=f)
            if (i+1)%1000==0:print(stage,i+1,flush=True)
    assert not (work/(stage+'.csv')).exists()
    checkpoint.rename(work/(stage+'.csv'))
    record=dict(utc=utc(),stage=stage,runs=len(rows),ticks=total,max_pose_error_SI=worst,sha256=digest((work/(stage+'.csv')).read_bytes()))
    dump(work/(stage+'.json'),record);print(record,flush=True)
if __name__=='__main__':
    for stage in sys.argv[1:] or BATCHES:
        if not Path('reports/integrity',stage+'.json').exists():check(stage)
