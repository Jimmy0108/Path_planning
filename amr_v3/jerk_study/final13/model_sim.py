"""Closed-loop differential-drive experiments; no robot connections. SI units and rad."""
import csv,gzip,json,time,resource,os
from math import hypot,ceil,sqrt,sin,cos,isfinite
from pathlib import Path
import numpy as np
import amr_math
from storage import begin,finish,plot_route,dump,save_path,digest,platform_state
from planning import World,Plan,Planners,H,LOCAL,validate,length
from smoothing import smooth,points,heading
from control import Reference,PIDMPC,wrap,inverse,forward,allocate,stop_time,clip,CTRL,F,dt
from motion import Observer, Governor, Window, Preview, Dock
from events import Truth,conflict,ttc,E
from guards import dynamic_risk,circle_guard
from plugins import V,C,A,W,P,CFG,GROUPS,NAMES,params
clock=time.perf_counter
NAN=float('nan')
COLS=('t_s x_m y_m theta_rad v_mps omega_radps x_obs_m y_obs_m theta_obs_rad observation_age_s dropout '
      'progress_m ref_x_m ref_y_m ref_theta_rad ref_v_mps ref_omega_radps cte_m yaw_error_rad '
      'controller_v controller_omega requested_v requested_omega target_v target_omega applied_v applied_omega '
      'wheel_R_radps wheel_L_radps actual_v actual_omega slip_R slip_L speed_saturated rate_limited '
      'clearance_lower_m clearance_sampled_m dynamic_lower_m dynamic_sampled_m ttc_s '
      'compute_ms callback_ms tick_ms solver_iter solver_residual solver_J solver_code '
      'monitor stage leg door_closed rpp_v_mps rpp_omega_radps local_cte_m x_est_m y_est_m theta_est_rad x_next_m y_next_m theta_next_rad').split()
IDX={key:i for i,key in enumerate(COLS)}
STATES={'track':0,'dock':1,'yield':2,'wait_door':3,'stop':4,'protective_brake':5,'plugin_error':6,'switch':7}
SOLVER={'unused':0,'converged':1,'iteration_limit_feasible':2,'exception':3}
def percentile(v,q):
    """Finite sample percentiles, unit preserved."""
    return float(np.percentile(v,q)) if len(v) else None
def rms(x):
    """Sample RMS in same units."""
    return np.sqrt(np.mean(x*x)) if len(x) else None
def magnitude(v):
    """Absolute maximum in input units."""
    return max(abs(v.min()),abs(v.max())) if len(v) else None
def finite_min(v):
    """Minimum finite value; no finite observations returns None."""
    x=v[np.isfinite(v)];return np.min(x) if x.size else None
def rss():
    """Process RSS MiB."""
    with open('/proc/self/statm') as f:return int(f.read().split()[1])*os.sysconf('SC_PAGE_SIZE')/1048576.
def summary(trace,final,target,cpu,mem):
    """Aggregate archived per-tick SI fields, elapsed CPU intervals as percentages."""
    if not len(trace):return {}
    x={k:trace[:,j] for k,j in IDX.items()};t=len(trace)*dt
    accel=np.diff(np.r_[0.,x['actual_v']])/dt
    alpha=np.diff(np.r_[0.,x['actual_omega']])/dt
    jerk=np.diff(accel)/dt
    jw=np.diff(alpha)/dt
    wheels=trace[:,[IDX['wheel_R_radps'],IDX['wheel_L_radps']]]
    aw=np.diff(np.vstack([[0,0],wheels]),axis=0)/dt
    miss=x['callback_ms']>C['soft_deadline_s']*1000
    effort=x['applied_v'];turn=x['applied_omega']
    executed=np.diff(np.r_[0.,effort])/dt;ang=np.diff(np.r_[0.,turn])/dt
    limits=bool(magnitude(effort)<=V['v_max_mps']+1e-7 and magnitude(turn)<=A['omega_max_radps']+1e-7 and
         magnitude(executed)<=A['accel_mps2']+1e-7 and magnitude(ang)<=A['alpha_radps2']+1e-7 and
         magnitude(wheels)<=A['wheel_speed_radps']+1e-7 and magnitude(aw)<=A['wheel_accel_radps2']+1e-7)
    cfg_mpc=x['solver_code']>0
    used=x['compute_ms']>0
    met=dict(ticks=len(trace),elapsed_s=t,distance_m=sum(abs(x['actual_v']))*dt,cte_rmse_m=rms(x['cte_m']),
        cte_p95_m=percentile(x['cte_m'],95),yaw_rmse_rad=rms(x['yaw_error_rad']),
        velocity_rmse_mps=rms(x['ref_v_mps']-x['v_mps']),yaw_rate_rmse_radps=rms(x['ref_omega_radps']-x['omega_radps']),
        terminal_error_m=hypot(final[0]-target[0],final[1]-target[1]),terminal_error_rad=abs(wrap(final[2]-target[2])),
        clearance_lower_m=finite_min(x['clearance_lower_m']),clearance_sampled_m=finite_min(x['clearance_sampled_m']),
        dynamic_lower_m=finite_min(x['dynamic_lower_m']),dynamic_sampled_m=finite_min(x['dynamic_sampled_m']),
        clearance_violation_s=np.sum(x['clearance_lower_m']<A['d_safe_m'])*dt,
        collision_count=int(np.sum(np.diff(np.r_[0,(x['clearance_sampled_m']<=1e-12).astype(int)])>0)),
        collision_time_s=finite_min(x['t_s'][x['clearance_sampled_m']<=1e-12]),ttc_min_s=finite_min(x['ttc_s']),
        accel_rms_mps2=rms(accel),alpha_rms_radps2=rms(alpha),jerk_rms_mps3=rms(jerk),angular_jerk_rms_radps3=rms(jw),
        accel_peak_mps2=magnitude(accel),alpha_peak_radps2=magnitude(alpha),jerk_peak_mps3=magnitude(jerk),
        angular_jerk_peak_radps3=magnitude(jw),wheel_peak_radps=magnitude(wheels),wheel_accel_peak_radps2=magnitude(aw),
        ground_within_envelope=bool(magnitude(x['actual_v'])<=V['v_max_mps']+1e-7 and
            magnitude(x['actual_omega'])<=A['omega_max_radps']+1e-7 and
            magnitude(accel)<=A['accel_mps2']+1e-7 and magnitude(alpha)<=A['alpha_radps2']+1e-7),
        actuator_feasible=limits,max_applied_mps=magnitude(effort),max_applied_radps=magnitude(turn),
        velocity_saturated_ticks=int(sum(x['speed_saturated'])),slew_limited_ticks=int(sum(x['rate_limited'])),
        deadline_misses=int(sum(miss)),miss_fraction=miss.mean(),deadline_feasible=miss.mean()<=C['max_miss_fraction'],
        all_ticks_on_time=not any(miss),controller_calls=int(sum(used)),
        compute_mean_ms=x['compute_ms'][used].mean() if any(used) else None,
        callback_mean_ms=x['callback_ms'].mean(),controller_total_ms=x['compute_ms'].sum(),
        cpu_process_mean_pct=np.mean(cpu),cpu_process_peak_pct=np.max(cpu),memory_mean_MiB=np.mean(mem),memory_peak_MiB=np.max(mem),
        dock_s=sum(x['stage']==STATES['dock'])*dt,yield_s=sum(x['stage']==STATES['yield'])*dt,
        door_wait_s=sum(x['stage']==STATES['wait_door'])*dt,dropout_ticks=int(sum(x['dropout'])),
        solver_iterations_mean=np.mean(x['solver_iter'][cfg_mpc]) if any(cfg_mpc) else None,
        solver_residual_max=np.nanmax(x['solver_residual'][cfg_mpc]) if any(np.isfinite(x['solver_residual'])) else None,
        solver_limit_count=int(sum(x['solver_code']==2)),
        solver_status='exception' if any(x['solver_code']==3) else 'iteration_limit_feasible' if any(x['solver_code']==2) else 'converged' if any(cfg_mpc) else None)
    for name,m in [('compute',x['compute_ms'][used]),('callback',x['callback_ms']),('tick',x['tick_ms'])]:
        for q in (50,95,99):met[f'{name}_p{q}_ms']=percentile(m,q)
    return met

class Leg:
    """A separately validated plan and smoother result for one target pose."""
    def __init__(self,w,plan,smoother):
        self.w=w;self.plan=plan
        variant=smoother.removesuffix('_guard')
        self.path,self.info,self.details=smooth(w,plan,variant)
        self.info['smoother']=smoother
        self.success=plan.info['plan_success']
        self.smoothed=self.path
        if self.success:
            # Same controller spacing to avoid changing MPPI critic lookahead
            # with a change of planner or spline knot count. Check new chords.
            self.path=heading(points(self.smoothed,H),w.goal)
            low,d,valid,reason=validate(w,self.path)
            guard=smoother.endswith('_guard') and not circle_guard(w,self.path)
            if (not valid or guard) and variant!='S0' and not self.info['fallback']:
                self.info.update(rejected_reference_lower_m=low,rejected_reference_sampled_m=d,
                                 rejected_reference_status=reason or 'circumscribed_margin')
                self.details.append(dict(reference_candidate_before_fallback=self.path,
                                         rejected_curve=self.smoothed))
                self.smoothed=self.plan.path
                self.path=heading(points(self.smoothed,H),w.goal)
                self.info.update(fallback=True,fallback_reason='reference_'+(reason or 'circumscribed_margin'),
                                 length_m=length(self.smoothed),candidate_success=False,
                                 clearance_lower_m=plan.info['raw_clearance_lower_m'],
                                 clearance_sampled_m=plan.info['raw_clearance_sampled_m'])
                low,d,valid,reason=validate(w,self.path)
            self.success=valid
            self.info.update(reference_clearance_lower_m=low,reference_clearance_sampled_m=d,
                             reference_status=reason,reference_length_m=length(self.path))
        self.key=digest(self.path.tobytes())
def observations(n,seed,effects):
    """Generate paired noise, drop, and wheel slip arrays before starting the clock."""
    z=C['sensor_assumptions'];rng=np.random.default_rng(20000+seed)
    noise=rng.normal(0.,[z['position_sigma_m'],z['position_sigma_m'],z['heading_sigma_rad']],(n,3))
    drop=rng.random(n)<z['drop_probability'];drop[0]=False
    slip=np.clip(rng.normal(z['slip_mean'],z['slip_sigma'],(n,2)),0.,.15)
    # Same stream across conditions. Slowly varying wheel traction disturbances.
    for i in range(1,n):slip[i]=.86*slip[i-1]+.14*slip[i]
    if 'noise' not in effects:noise.fill(0.)
    if 'drop' not in effects:drop.fill(False)
    if 'slip' not in effects:slip.fill(0.)
    return noise,drop,slip,z['delay_ticks'] if 'delay' in effects else 0
def requested_speed(speed,ref,s,vel):
    """Nominal fixed profile v(s) m/s. Suppress forward motion at the endpoint."""
    return min(speed,max(0.,vel)) if s<ref.length else 0.
def loop(w,legs,truth,host,controller,mode,model,adjust,seed,effects):
    """Closed-loop sampled-data simulation -> trace, aggregate metrics, discrete event log."""
    steps=int(round(C['timeout_s']/dt)); q=w.start[:];actual=(0.,0.);motor=(0.,0.)
    tau=A['tau_s'] if 'lag' in effects else 0.
    noise,dropped,slip,delay=observations(steps,seed,effects)
    speed=float(adjust.get('speed',C['cruise_mps']))
    refs=[Reference(leg.path,leg.w.goal,speed) for leg in legs]
    ref=refs[0];legno=0
    from detour import Detour,Predictive
    detour=Predictive() if adjust['architecture']=='G13' else Detour() if adjust['architecture']=='G12' else None
    predictor=Preview if adjust.get('preview') else PIDMPC
    pid=predictor(model,adjust) if model else None
    observer=Observer(adjust) if adjust.get('observer') else None
    gov=Governor(adjust,tau) if adjust.get('jerk_control') else None
    precision=Dock(adjust) if adjust.get('fine_dock') else None
    if precision:assert gov and observer and mode=='shared'
    window=Window(ref,legs[0].path,adjust) if adjust.get('window_m') else None
    if observer or gov:assert adjust.get('guard')
    if window:assert adjust['architecture'] in ('G2','G5','G6','G8','G11','G13')
    if host:host.reference(legs[0].path.tolist())
    trace=np.empty((steps,len(COLS)),float)
    count=0;failed='';error='';goal_met=False;events=[];observed=[];valid=0
    monitor=0;first_monitor=None;mode_start=0.;best=0.;last_progress=0.
    dwell=None;confirmed=0;switch_ms=None;switch_time=None;first_signal=None
    mem=[rss()];cpu=[];t0=wall=clock();p0=pt=time.process_time()
    # Control clock is simulation time. No sleep, no live ROS subscriptions.
    filtered=(0.,0.)
    guard=adjust.get("guard",False)
    bypass_window=None
    for i in range(steps):
        tick=clock();t=i*dt
        observed.append((tuple(q[j]+noise[i,j] for j in range(3)),motor))
        if not dropped[i]:valid=max(0,i-delay)
        raw_obs,enc=observed[valid];age=(i-valid)*dt
        obs=raw_obs
        prep_ms=0.
        if observer:
            before=clock()
            obs=observer.tick(raw_obs,valid)
            enc=filtered
            prep_ms=(clock()-before)*1000
        actors=truth.actors(t);visible=truth.actors(valid*dt)
        geo=truth.geometry(t)
        proj=ref.track.project(obs,F['chord_half_m'])
        true_proj=ref.track.project(q,F['chord_half_m'])
        s=proj[0];sr,xr,yr,theta,cte=true_proj
        vr,wr=ref.preview(sr)
        goal=ref.goal
        dist=hypot(goal[0]-obs[0],goal[1]-obs[1])
        yaw=wrap(goal[2]-obs[2])
        if dist<F['terminal_radius_m']:theta=goal[2] if dist<C['goal_m'] else theta
        if s>best+.075:
            best=s;last_progress=t
        at_goal=dist<=C['goal_m'] and abs(yaw)<=C['goal_rad']*(adjust.get('yaw_ratio',.5) if guard else 1.)
        if precision:at_goal=precision.ready(dist,yaw,filtered)
        stopped=abs(motor[0])<1e-7 and abs(motor[1])<1e-7
        if at_goal and stopped and not failed:
            if legno+1==len(legs):
                goal_met=True;break
            if dwell is None:
                dwell=t;events.append(dict(t_s=t,state='WAIT_DOOR',leg=legno,signal=truth.signal_type))
        stage='track';u_plugin=(NAN,NAN);request=(0.,0.);compute=0.
        it=0;res=obj=NAN;stat='unused'
        local=ref;wait=False;guide=None
        tc=clock()
        if visible and not failed and not at_goal:
            if detour:local,wait=detour.select(ref,obs,s,visible,t,truth,events)
            else:wait=conflict(ref,s,visible)
        elif detour and detour.active:local=detour.active
        if failed:stage='protective_brake'
        elif dwell is not None:
            stage='wait_door';vr=wr=0.;last_progress=t
            ok,signal,aperture=truth.confirmation(t)
            if signal and not (ok and aperture) and not any(e['state']=='REJECT_SIGNAL' for e in events):
                events.append(dict(t_s=t,state='REJECT_SIGNAL',fresh=ok,geometric_open=aperture,signal=truth.signal_type))
            if signal and ok and aperture:
                if first_signal is None:first_signal=t
                confirmed+=1
            else:confirmed=0
            if t-dwell>E['door_wait_max_s']:
                failed='door_timeout';events.append(dict(t_s=t,state='SAFE_STOP',reason=failed))
            elif confirmed>=E['door_signal_confirm_ticks']:
                before=clock();nextleg=legs[legno+1]
                # Recheck the connector and complete candidate in the open map
                # before committing the version change at the stop line.
                lo,_,_=geo.path_gap([obs,nextleg.w.start,*nextleg.path.tolist(),nextleg.w.goal])
                if lo<A['d_safe_m'] or not nextleg.success:
                    failed='switch_clearance'
                else:
                    if host:host.reference(nextleg.path.tolist())
                    if pid:pid=predictor(model,adjust)
                    if precision:precision=Dock(adjust)
                    if window:window=Window(refs[legno+1],nextleg.path,adjust)
                    legno+=1;ref=refs[legno];best=0.;dwell=None;stage='switch'
                    switch_ms=(clock()-before)*1000;switch_time=t
                    events.append(dict(t_s=t,state='ENTER',leg=legno,clearance_lower_m=lo,signal=truth.signal_type,
                                       switch_ms=switch_ms,signal_to_switch_s=t-first_signal))
        elif at_goal:
            stage='stop';vr=wr=0.
        elif wait:
            stage='yield';last_progress=t;vr=wr=0.
        elif t-last_progress>C['stall_s']:
            failed='stalled';stage='protective_brake'
        else:
            dock=precision.target(ref,obs,s) if precision else ref.docking(obs,s,mode)
            if dock is not None:stage='dock';request=dock
            else:
                try:
                    if host:
                        grid,ox,oy=truth.crop(obs,valid*dt,visible)
                        host.update(grid,ox,oy)
                        if window and local is not ref:
                            if bypass_window is None:
                                from smoothing import heading
                                path=heading(detour.xy,ref.goal)
                                bypass_window=Window(local,path,adjust)
                                pid=predictor(model,adjust)
                            bypass_window.update(host,local.track.project(obs,F['chord_half_m'])[0])
                        elif window:window.update(host,s)
                        v0,w0,compute=host.command(obs,enc)
                        u_plugin=guide=(v0,w0)
                    if pid:
                        lp=proj if local is ref else local.track.project(obs,F['chord_half_m'])
                        u_plugin,(it,res,obj,stat)=pid.command(obs,enc,local,lp,guide)
                        compute=(clock()-tc)*1000
                    if not all(isfinite(x) for x in u_plugin):raise ValueError('nonfinite controller')
                    request=u_plugin
                    if mode=='fixed':
                        request=(requested_speed(speed,ref,s,ref.preview(s)[0]),u_plugin[1])
                except (RuntimeError,ValueError) as exc:
                    failed='controller_exception';error=str(exc);stage='plugin_error'
                    if pid:stat='exception'
        if stage in ('track','yield'):compute=(clock()-tc)*1000
        # Proposed controller-side rate budget on the previous outgoing setpoint.
        # Keep physical motor, truth checks, and protective braking unchanged.
        before_guard=clock()
        if gov:request=gov.command(request,stage)
        elif guard and stage in ('track','dock'):
            # Model-based governor: previously predicted drive state, never ground velocity.
            # With the same actuator model, interpolation from the predicted state to
            # this command is a feasible proportional ramp in twist and wheel space.
            v0,w0=filtered
            intended=allocate(filtered,request,tau)[0]
            dv,dw=intended[0]-v0,intended[1]-w0
            scale=max(1.,abs(dv)/(.70*dt),abs(dw)/(2.12*dt),(abs(dv)+.238485*abs(dw))/(.76*dt))
            beta=1-np.exp(-dt/tau) if tau else 1.
            request=(v0+dv/(scale*beta),w0+dw/(scale*beta))
        if gov:filtered=gov.advance(request,stage)
        elif guard:filtered=allocate(filtered,request,tau if stage in ('track','dock') else 0.)[0]
        if observer:observer.move(filtered)
        if stage in ('track','yield'):compute+=prep_ms+(clock()-before_guard)*1000
        command,clamped,slewed,target=allocate(motor,request,0. if stage in ('protective_brake','stop','wait_door','yield','plugin_error') else tau)
        wheels=inverse(*command)
        ground=forward(wheels[0]*(1-slip[i,0]),wheels[1]*(1-slip[i,1]))
        # Independent truth-space monitor. A velocity held for T/2 covers
        # the same static swept arc as a proportional linear ramp over T.
        bound,sample,dyn,dyns,static,_=geo.sweep(q,ground,dt,actors)
        nextq=amr_math.flow(q,ground,dt)
        brake=.5*stop_time(*command)
        unsafe=bound<A['d_safe_m']
        if not unsafe and static<A['d_safe_m']+(abs(ground[0])+LOCAL*abs(ground[1]))*brake+.02:
            unsafe=geo.sweep(nextq,ground,brake,[])[0]<A['d_safe_m']
        if actors and not unsafe and not failed:
            unsafe=dynamic_risk(geo,nextq,ground,command,actors)
        if unsafe and not failed:
            monitor+=1;first_monitor=t
            events.append(dict(t_s=t,state='SAFE_STOP',reason='clearance_or_stopping_distance',proposed_lower_m=bound))
            failed='monitor_stop';stage='protective_brake'
            command,_,_,_=allocate(motor,(0.,0.),0.)
            wheels=inverse(*command)
            ground=forward(wheels[0]*(1-slip[i,0]),wheels[1]*(1-slip[i,1]))
            bound,sample,dyn,dyns,_,_=geo.sweep(q,ground,dt,actors)
            nextq=amr_math.flow(q,ground,dt)
        if sample<=1e-12:failed='collision'
        elif bound<A['d_safe_m']:failed='clearance_violation'
        callback=1000*(clock()-tick)
        time_contact=ttc(q,actual,actors)
        trace[i]=[t,*q,*actual,*raw_obs,age,dropped[i],sr,xr,yr,theta,vr,wr,cte,wrap(q[2]-theta),
                  *u_plugin,*request,*target,*command,*wheels,*ground,*slip[i],clamped,slewed,
                  bound,sample,dyn,dyns,time_contact,compute,callback,1000*(clock()-tick),
                  it,res,obj,SOLVER[stat],bool(monitor),STATES[stage],legno,truth.closed(t),*(guide or (NAN,NAN)),local.track.project(q,F['chord_half_m'])[4],*obs,*nextq]
        q=nextq;actual=ground;motor=command;count=i+1
        if count%50==0:
            p=time.process_time();tw=clock()
            cpu.append(100*(p-pt)/max(1e-9,tw-wall));mem.append(rss());pt=p;wall=tw
        if failed and (failed=='collision' or max(abs(motor[0]),abs(motor[1]))<1e-7):break
    elapsed=clock()-t0;cpu_time=time.process_time()-p0
    if not cpu:cpu=[100*cpu_time/max(1e-8,elapsed)]
    tr=trace[:count]
    r=summary(tr,q,w.goal,cpu,mem)
    if not failed and not goal_met:failed='timeout'
    if goal_met and (r['terminal_error_m']>C['goal_m'] or r['terminal_error_rad']>C['goal_rad']):failed='estimated_goal_only'
    if not r.get('actuator_feasible',False):failed='actuator_violation'
    success=not failed
    r.update(success=success,feasible=bool(success and r['deadline_feasible'] and r['ground_within_envelope']),failure_reason=failed,
        infeasibility=failed or ('deadline' if not r['deadline_feasible'] else 'ground_disturbance_limit' if not r['ground_within_envelope'] else ''),
        navigation_time_s=r.get('elapsed_s') if success else None,controller_error=error,
        monitor_count=monitor,first_monitor_s=first_monitor,final_pose=q,wall_sim_s=elapsed,cpu_sim_s=cpu_time,
        door_switch_s=switch_time,switch_ms=switch_ms,signal_to_switch_s=None if switch_time is None else switch_time-first_signal,
        replan_count=int(switch_ms is not None),replan_kind='preplanned_verified_switch' if switch_ms is not None else None)
    r.update(detours=detour.count if detour else 0,checks=sum(e['state']=='CHECK' for e in events))
    return tr,r,events
