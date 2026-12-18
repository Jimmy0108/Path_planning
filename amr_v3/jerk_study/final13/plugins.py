"""Humble 1.1.20 parameter registry. Distances m, seconds s, angles rad."""
import json
from pathlib import Path
CFG=json.loads(Path('configs/protocol.json').read_text())
V=CFG['vehicle']; A=V['assumed']; C=CFG['control']; W=CFG['world']; P=CFG['search']
NAMES={'NavFn':'nav2_navfn_planner/NavfnPlanner','Smac2D':'nav2_smac_planner/SmacPlanner2D',
       'SmacHybrid':'nav2_smac_planner/SmacPlannerHybrid',
       'RPP':'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
       'DWB':'dwb_core::DWBLocalPlanner','MPPI':'nav2_mppi_controller::MPPIController'}
GROUPS={'G1':('NavFn','DWB'),'G2':('Grid','RPP'),'G3':('Grid','DWB'),'G4':('Grid','MPPI'),
        'G5':('Smac2D','RPP'),'G6':('SmacHybrid','RPP'),'G7':('PaperGrid','PID_MPC'),
        'G8':('Hybrid','RPP'),'G9':('Hybrid','MPPI')}
def params(algorithm, adj=None):
    """Return ROS parameter overrides in SI for a planner or controller."""
    adj=adj or {}
    speed=float(adj.get('speed',C['cruise_mps']))
    w=A['omega_max_radps']; a=A['accel_mps2']; alpha=A['alpha_radps2']
    planner=dict(allow_unknown=False,tolerance=.05)
    smac=dict(**planner,max_planning_time=float(P['max_time_s']),max_iterations=P['max_expanded'])
    if algorithm=='NavFn':
        p=dict(**planner,use_astar=False)
    elif algorithm=='Smac2D':
        p=dict(**smac,cost_travel_multiplier=float(adj.get('cost_travel_multiplier',2.)))
        p.update({'smoother.max_iterations':0,'smoother.do_refinement':False})
    elif algorithm=='SmacHybrid':
        p=dict(**smac,motion_model_for_search='DUBIN',minimum_turning_radius=float(adj.get('primitive_radius_m',P['smac_radius_m'])),
              angle_quantization_bins=64,lookup_table_size=6.,cost_penalty=float(adj.get('cost_penalty',2.)),
              non_straight_penalty=1.2,change_penalty=0.,smooth_path=False)
    elif algorithm=='RPP':
        p=dict(desired_linear_vel=speed,lookahead_dist=float(adj.get('lookahead',.60)),
            min_lookahead_dist=.3,max_lookahead_dist=1.2,lookahead_time=1.5,
            use_velocity_scaled_lookahead_dist=False,use_regulated_linear_velocity_scaling=True,
            regulated_linear_scaling_min_radius=float(adj.get('reg_radius',.9)),
            regulated_linear_scaling_min_speed=.12,use_cost_regulated_linear_velocity_scaling=True,
            cost_scaling_dist=.85,cost_scaling_gain=float(adj.get('cost_gain',.8)),
            inflation_cost_scaling_factor=float(W['local_cost_decay']),use_collision_detection=True,
            max_allowed_time_to_collision_up_to_carrot=1.,allow_reversing=False,
            use_rotate_to_heading=True,rotate_to_heading_angular_vel=.75,
            rotate_to_heading_min_angle=.65,max_angular_accel=alpha,
            min_approach_linear_velocity=.04,approach_velocity_scaling_dist=.65)
    elif algorithm=='DWB':
        p=dict(min_vel_x=0.,min_vel_y=0.,max_vel_x=speed,max_vel_y=0.,max_vel_theta=w,
            min_speed_xy=0.,max_speed_xy=speed,min_speed_theta=0.,
            acc_lim_x=a,acc_lim_y=0.,acc_lim_theta=alpha,decel_lim_x=-a,decel_lim_y=0.,decel_lim_theta=-alpha,
            vx_samples=12,vy_samples=1,vtheta_samples=21,sim_time=float(adj.get('sim_time',1.35)),
            linear_granularity=.05,angular_granularity=.05,xy_goal_tolerance=C['goal_m'],
            trans_stopped_velocity=.05,short_circuit_trajectory_evaluation=True,publish_evaluation=False,publish_trajectories=False,
            prune_distance=1.5,forward_prune_distance=1.8,debug_trajectory_details=False,
            critics=['RotateToGoal','Oscillation','BaseObstacle','GoalAlign','PathAlign','PathDist','GoalDist'])
        p.update({'BaseObstacle.scale':float(adj.get('obstacle',.04)),'PathAlign.scale':24.,
            'PathAlign.forward_point_distance':.20,'GoalAlign.scale':18.,
            'GoalAlign.forward_point_distance':.15,'PathDist.scale':float(adj.get('path_scale',28.)),
            'GoalDist.scale':24.,'RotateToGoal.scale':32.,'RotateToGoal.slowing_factor':5.,
            'RotateToGoal.lookahead_time':.3})
    elif algorithm=='MPPI':
        p=dict(time_steps=32,model_dt=C['dt_s'],batch_size=512,iteration_count=1,temperature=float(adj.get('temperature',.3)),
            gamma=.015,vx_std=.20,vy_std=0.,wz_std=float(adj.get('wz_std',.4)),vx_max=speed,vx_min=0.,
            vy_max=0.,wz_max=w,motion_model='DiffDrive',visualize=False,regenerate_noises=False,prune_distance=1.8,
            critics=['ConstraintCritic','CostCritic','GoalCritic','GoalAngleCritic','PathAlignCritic',
                     'PathFollowCritic','PathAngleCritic','PreferForwardCritic'])
        p.update({'CostCritic.consider_footprint':False,'CostCritic.cost_weight':3.81,
            'GoalCritic.cost_weight':5.,'GoalCritic.threshold_to_consider':1.,
            'GoalAngleCritic.cost_weight':4.,'GoalAngleCritic.threshold_to_consider':.25,
            'PathAlignCritic.cost_weight':float(adj.get('align',14.)),'PathAlignCritic.offset_from_furthest':8,
            'PathAlignCritic.threshold_to_consider':.5,'PathFollowCritic.cost_weight':5.,
            'PathFollowCritic.threshold_to_consider':.65,'PathFollowCritic.offset_from_furthest':5,
            'PathAngleCritic.offset_from_furthest':4,'PathAngleCritic.threshold_to_consider':.5})
    else: raise ValueError(algorithm)
    result={'Lab.'+k:v for k,v in p.items()}
    if algorithm in ('DWB','RPP','MPPI'):
        result.update({'controller_frequency':1./C['dt_s'],'Goal.xy_goal_tolerance':C['goal_m'],
                       'Goal.yaw_goal_tolerance':C['goal_rad'],'Goal.stateful':False})
    return result

GROUPS.update({g:('Hybrid','PID_MPC') for g in ['G10','G11','G12']})
GROUPS['G13']=('Hybrid','PID_MPC')
