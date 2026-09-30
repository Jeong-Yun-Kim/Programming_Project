#!/usr/bin/env python3
"""Stationary ADAPI route/complete trajectory validation for candidate_0136."""
import argparse
import copy
from datetime import datetime, timezone
import hashlib
import math
from pathlib import Path
import time
import uuid

import numpy as np
import yaml

from select_full_mission_route import ROOT, save_yaml
from full_mission_autoware import pose_error, stamp_ns

BASE=ROOT/'configs/generated/validation/candidate_0136_verified'


def xy(p): return np.array([p['x'],p['y']],dtype=float)


def project(point, path):
    points=np.array([xy(p) for p in path]);a=points[:-1];v=points[1:]-a
    length=np.linalg.norm(v,axis=1)
    fraction=np.clip(np.sum((xy(point)-a)*v,axis=1)/np.maximum(length**2,1e-12),0,1)
    distances=np.linalg.norm(a+fraction[:,None]*v-xy(point),axis=1)
    i=int(np.argmin(distances))
    return dict(distance_m=float(distances[i]),s_m=float(sum(length[:i])+fraction[i]*length[i]),segment=i)


def metrics(path,c):
    length=sum(float(np.linalg.norm(xy(b)-xy(a))) for a,b in zip(path,path[1:]))
    start=project(c['start_pose'],path);goal=c['parking']['approach_pose']
    lights={}
    for light in c['all_traffic_lights']:
        hit=project(light['stop_pose'],path);s=hit['s_m']-start['s_m']
        lights[light['opendrive_id']]=dict(pose=light['stop_pose'],trajectory_s_from_start_m=s,
            lateral_error_m=hit['distance_m'],candidate_s_m=light['distance_from_start_m'],
            distance_difference_m=s-light['distance_from_start_m'])
    curve=project(c['first_curve']['end_pose'],path)
    deviations=[project(p,path)['distance_m'] for p in c['reference_path']]
    reverse=[project(p,c['reference_path'])['distance_m'] for p in path
             if project(p,c['reference_path'])['s_m']>.1]
    result=dict(point_count=len(path),total_length_m=length,forward_length_from_start_m=length-start['s_m'],
        candidate_length_m=c['route_length_m'],length_difference_m=length-start['s_m']-c['route_length_m'],
        first_point_start_error_m=float(np.linalg.norm(xy(path[0])-xy(c['start_pose']))),
        start_projection=start,terminal_error_m=float(np.linalg.norm(xy(path[-1])-xy(goal))),
        terminal_yaw_error_rad=abs((path[-1]['yaw']-goal['yaw']+math.pi)%(2*math.pi)-math.pi),
        candidate_to_trajectory_max_m=max(deviations),candidate_to_trajectory_mean_m=float(np.mean(deviations)),
        trajectory_to_candidate_max_m=max(reverse,default=0),traffic_lights=lights,
        first_curve_end_to_2413_m=lights['2413']['trajectory_s_from_start_m']-(curve['s_m']-start['s_m']))
    result['complete_geometry_match']=(result['first_point_start_error_m']<7 and start['distance_m']<1.5
        and result['terminal_error_m']<1.5 and result['terminal_yaw_error_rad']<.2
        and abs(result['length_difference_m'])<10 and max(deviations)<2.5
        and result['trajectory_to_candidate_max_m']<2.5
        and all(v['lateral_error_m']<2 for v in lights.values()))
    return result


def plot(report,c,output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(12,8))
    p=c['reference_path'];ax.plot([v['x'] for v in p],[v['y'] for v in p],color='blue',label='CARLA candidate_0136',linewidth=3)
    p=report.get('trajectory',[])
    if p: ax.plot([v['x'] for v in p],[v['y'] for v in p],color='orange',linestyle='--',label='Autoware /planning/trajectory',linewidth=2)
    for light in c['all_traffic_lights']:
        p=light['stop_pose'];ax.scatter(p['x'],p['y'],c='red');ax.annotate(light['opendrive_id'],(p['x'],p['y']),xytext=(5,8),textcoords='offset points')
    for p,label,color in [(c['start_pose'],'START','green'),(c['parking']['approach_pose'],'Parking Approach','#a09000')]:
        ax.scatter(p['x'],p['y'],c=color);ax.annotate(label,(p['x'],p['y']),xytext=(5,8),textcoords='offset points')
    ax.set_aspect('equal');ax.grid(alpha=.3);ax.legend();ax.set_xlabel('ROS map x [m]');ax.set_ylabel('ROS map y [m]')
    ax.set_title(report['status']);fig.tight_layout();fig.savefig(output,dpi=160);plt.close(fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,default=BASE)
    parser.add_argument('--timeout',type=float,default=45)
    parser.add_argument('--full-route-horizon',action='store_true',help='Temporarily extend velocity smoother resampling horizon; restore on exit')
    args=parser.parse_args();out=args.output_dir;out.mkdir(parents=True,exist_ok=True)
    c=yaml.safe_load((BASE/'validation.yaml').read_text())['candidate']
    result_path=out/'autoware_route_validation.yaml'
    previous=yaml.safe_load(result_path.read_text()) if result_path.exists() else {}
    if previous:
        save_yaml(out/('autoware_route_validation_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%f')+'.yaml'),previous)
    report=dict(status='FAILED',candidate_id=c['id'],timestamp_utc=datetime.now(timezone.utc).isoformat(),
        route_goal=c['parking']['approach_pose'],attempts=[],trajectory_generated=False,
        no_engage_requested=True,barriers_modified=False,parameter_overrides=[],
        owned_route_uuid=previous.get('accepted_route_uuid',previous.get('owned_route_uuid')))
    report['scope']='Stationary ADAPI acceptance and complete trajectory geometry; not engagement or driving validation'
    report['source_hashes']={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in
        [BASE/'validation.yaml',ROOT/'configs/scenarios.yaml',Path.home()/'autoware_data/maps/Town05/lanelet2_map.osm']}
    import rclpy
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
    from rclpy.parameter import Parameter
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import Pose
    from autoware_planning_msgs.msg import Trajectory,LaneletRoute
    from autoware_adapi_v1_msgs.msg import RouteState
    from autoware_adapi_v1_msgs.srv import SetRoutePoints,ClearRoute
    from rcl_interfaces.srv import GetParameters,ListParameters
    from composition_interfaces.srv import ListNodes,LoadNode,UnloadNode
    from rcl_interfaces.msg import Parameter as ParamMsg
    rclpy.init();node=rclpy.create_node('candidate_0136_adapi_validation',parameter_overrides=[Parameter('use_sim_time',value=True)])
    state={};component_restore=None;replacement_id=None
    def receive(key,msg): state[key]=(time.monotonic(),msg)
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
    for typ,topic,key,quality in [(Odometry,'/localization/kinematic_state','odom',10),
        (LaneletRoute,'/planning/mission_planning/route','route',qos),
        (Trajectory,'/planning/trajectory','trajectory',10),(RouteState,'/api/routing/state','route_state',qos)]:
        node.create_subscription(typ,topic,lambda m,k=key:receive(k,m),quality)
    def spin(predicate,timeout=args.timeout):
        end=time.monotonic()+timeout
        while time.monotonic()<end and not predicate(): rclpy.spin_once(node,timeout_sec=.1)
        return bool(predicate())
    def call(client,request):
        if not client.wait_for_service(timeout_sec=10): raise RuntimeError('Service unavailable: '+client.srv_name)
        future=client.call_async(request)
        if not spin(future.done): raise RuntimeError('Service timeout; request may still complete: '+client.srv_name)
        return future.result()
    def pose_msg(p):
        m=Pose();m.position.x=p['x'];m.position.y=p['y'];m.position.z=p['z']
        m.orientation.z=math.sin(p['yaw']/2);m.orientation.w=math.cos(p['yaw']/2);return m
    def route_uuid(m): return str(uuid.UUID(bytes=bytes(m.uuid.uuid)))
    def save(): save_yaml(result_path,report)
    try:
        if not spin(lambda:all(k in state for k in ('odom','route_state'))): raise RuntimeError('Fresh localization/routing state unavailable')
        odom=state['odom'][1];err=pose_error(odom.pose.pose,c['start_pose'])
        report['localization_start_error_m']=err[0];report['localization_yaw_error_rad']=err[1]
        if odom.header.frame_id!='map' or err[0]>1 or err[1]>.175: raise RuntimeError('Localization does not match saved START')
        def stationary():
            if time.monotonic()-state['odom'][0]>2: return False
            o=state['odom'][1];v=o.twist.twist.linear
            return math.hypot(v.x,v.y)<.05 and pose_error(o.pose.pose,c['start_pose'])[0]<1
        if not stationary(): raise RuntimeError('Ego must remain stationary at START')
        existing=state.get('route',(0,None))[1]
        if existing and existing.segments and route_uuid(existing)!=report['owned_route_uuid']:
            raise RuntimeError('Existing route is not owned by this validation; retained')
        if args.full_route_horizon:
            target='/planning/scenario_planning/velocity_smoother'
            overrides=dict(extract_ahead_dist=400.0,max_trajectory_length=400.0,
                min_trajectory_length=300.0,post_max_trajectory_length=400.0,post_min_trajectory_length=300.0)
            # post_* are constructor-only in this installed Autoware version.
            # Reload just this component, preserving every parameter and remap.
            names=call(node.create_client(ListParameters,target+'/list_parameters'),ListParameters.Request()).result.names
            req=GetParameters.Request();req.names=names
            values=call(node.create_client(GetParameters,target+'/get_parameters'),req).values
            original=dict(zip(names,values))
            if any(k not in original for k in overrides): raise RuntimeError('Unknown horizon parameter')
            container='/planning/scenario_planning/velocity_smoother_container/_container'
            listed=call(node.create_client(ListNodes,container+'/list_nodes'),ListNodes.Request())
            identifiers=[i for name,i in zip(listed.full_node_names,listed.unique_ids) if name==target]
            if len(identifiers)!=1: raise RuntimeError('Expected one owned-stack velocity smoother')
            loader=node.create_client(LoadNode,container+'/load_node');unloader=node.create_client(UnloadNode,container+'/unload_node')
            original_load=LoadNode.Request();original_load.package_name='autoware_velocity_smoother'
            original_load.plugin_name='autoware::velocity_smoother::VelocitySmootherNode'
            original_load.node_name='velocity_smoother';original_load.node_namespace='/planning/scenario_planning'
            original_load.parameters=[ParamMsg(name=k,value=v) for k,v in original.items()]
            remaps={'~/input/trajectory':'/planning/scenario_planning/scenario_selector/trajectory',
                '~/output/trajectory':'/planning/scenario_planning/velocity_smoother/trajectory',
                '~/input/external_velocity_limit_mps':'/planning/scenario_planning/max_velocity',
                '~/input/acceleration':'/localization/acceleration',
                '~/input/operation_mode_state':'/system/operation_mode/state',
                '~/output/current_velocity_limit_mps':'/planning/scenario_planning/current_max_velocity'}
            original_load.remap_rules=[k+':='+v for k,v in remaps.items()]
            from rclpy.parameter import parameter_value_to_python
            plain={k:parameter_value_to_python(v) for k,v in original.items()}
            save_yaml(out/'autoware_velocity_smoother_original.yaml',{target:{'ros__parameters':plain}})
            save_yaml(out/'autoware_velocity_smoother_validation.yaml',{target:{'ros__parameters':dict(plain,**overrides)}})
            request=UnloadNode.Request();request.unique_id=identifiers[0]
            if not call(unloader,request).success: raise RuntimeError('Could not unload velocity smoother')
            component_restore=(loader,unloader,original_load)
            changed=copy.deepcopy(original_load)
            changed.parameters=[Parameter(k,value=overrides[k]).to_parameter_msg() if k in overrides else ParamMsg(name=k,value=v) for k,v in original.items()]
            response=call(loader,changed)
            if not response.success: raise RuntimeError('Validation smoother load failed: '+response.error_message)
            replacement_id=response.unique_id
            report['parameter_override_method']='Temporary component reload; post_* are constructor-only; original component restored on exit'
            report['parameter_overrides'].extend(dict(node=target,parameter=k,before=original[k].double_value,during=v) for k,v in overrides.items())
        setter=node.create_client(SetRoutePoints,'/api/routing/set_route_points')
        clearer=node.create_client(ClearRoute,'/api/routing/clear_route')
        existing=state.get('route',(0,None))[1]
        owned_uuid=report['owned_route_uuid']
        if existing and existing.segments:
            if route_uuid(existing)!=owned_uuid: raise RuntimeError('Existing route is not owned by this validation; retained')
            response=call(clearer,ClearRoute.Request())
            if not response.status.success: raise RuntimeError('Could not clear prior validation route')
            if not spin(lambda:state['route_state'][1].state==RouteState.UNSET): raise RuntimeError('Route did not become UNSET')
        scenario_path=BASE/'autoware_validation_scenario.yaml'
        saved_minimal=yaml.safe_load(scenario_path.read_text())['scenarios']['full_mission_01_validation']['waypoints']
        variants=[('direct',[])]+([('saved_minimal',saved_minimal)] if len(saved_minimal)==1 else [])+[
                  ('first_curve_end',[c['first_curve']['end_pose']]),
                  ('second_curve_start',[c['second_curve']['start_pose']]),
                  ('second_curve_end',[c['second_curve']['end_pose']]),
                  ('two_curves',[c['first_curve']['end_pose'],c['second_curve']['end_pose']]),('saved_major',c['waypoints'])]
        for name,waypoints in variants:
            if not stationary(): raise RuntimeError('Ego moved or localization became stale')
            # Never use geometry left over from an earlier route attempt.
            report.pop('metrics',None);report.pop('trajectory',None)
            report.pop('trajectory_stamp_ns',None);report['trajectory_generated']=False
            req=SetRoutePoints.Request();req.header.frame_id='map';req.header.stamp=node.get_clock().now().to_msg()
            req.option.allow_goal_modification=False;req.goal=pose_msg(c['parking']['approach_pose']);req.waypoints=[pose_msg(p) for p in waypoints]
            sent=time.monotonic();response=call(setter,req)
            attempt=dict(name=name,waypoint_count=len(waypoints),waypoints=waypoints,response=dict(success=response.status.success,code=response.status.code,message=response.status.message))
            report['attempts'].append(attempt);save();print(name,attempt['response'],flush=True)
            if not response.status.success:
                attempt['failure_category']='route_service_state' if response.status.code in (1,2) else 'planner_lanelet_or_waypoint_geometry'
                if response.status.code in (1,2): break
                continue
            def new_route():
                if 'route' not in state or state['route'][0]<sent: return False
                m=state['route'][1]
                return (bool(m.segments) and stamp_ns(m.header.stamp)>=stamp_ns(req.header.stamp)
                    and pose_error(m.start_pose,c['start_pose'])[0]<1
                    and pose_error(m.goal_pose,c['parking']['approach_pose'])[0]<.5)
            if not spin(new_route): raise RuntimeError('Accepted service response but matching fresh route not observed')
            route=state['route'][1];report['accepted_route_uuid']=route_uuid(route)
            report['owned_route_uuid']=report['accepted_route_uuid']
            attempt['route_uuid']=report['accepted_route_uuid']
            report['accepted_lanelet_ids']=[s.preferred_primitive.id for s in route.segments]
            attempt['lanelet_ids']=report['accepted_lanelet_ids']
            report['route_state']=state['route_state'][1].state;report['accepted_waypoints']=waypoints;save()
            def fresh_trajectory():
                if 'trajectory' not in state or state['trajectory'][0]<state['route'][0]: return False
                m=state['trajectory'][1]
                return (route_uuid(state['route'][1])==route_uuid(route) and m.header.frame_id=='map'
                    and stamp_ns(m.header.stamp)>=stamp_ns(route.header.stamp) and len(m.points)>5)
            if not spin(fresh_trajectory):
                report['failure_category']='trajectory_not_generated';break
            # Wait for planning convergence; validate snapshots throughout.
            deadline=time.monotonic()+min(args.timeout,20)
            while time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=.2)
                if not stationary(): raise RuntimeError('Ego moved during stationary validation')
                if not fresh_trajectory(): continue
                m=state['trajectory'][1];points=[]
                for p in m.points:
                    q=p.pose.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                    points.append(dict(x=p.pose.position.x,y=p.pose.position.y,z=p.pose.position.z,yaw=yaw,velocity_mps=p.longitudinal_velocity_mps))
                report.update(trajectory_generated=True,trajectory=points,trajectory_stamp_ns=stamp_ns(m.header.stamp),metrics=metrics(points,c))
                if report['metrics']['complete_geometry_match']: break
            report['route_state']=state['route_state'][1].state
            attempt['metrics']=copy.deepcopy(report.get('metrics',{}))
            if not report.get('trajectory_generated'):
                attempt['failure_category']='no_current_trajectory_snapshot'
                report['failure_category']='no_current_trajectory_snapshot'
                save();break
            if report.get('metrics',{}).get('complete_geometry_match') and report['route_state']==RouteState.SET:
                report['status']='AUTOWARE_ROUTE_VERIFIED'
                report.pop('failure_category',None)
                scenario=yaml.safe_load((BASE/'autoware_validation_scenario.yaml').read_text())
                scenario['scenarios']['full_mission_01_validation']['waypoints']=waypoints
                save_yaml(BASE/'autoware_validation_scenario.yaml',scenario);break
            report['failure_category']='trajectory_horizon_or_geometry_mismatch'
            attempt['failure_category']=('candidate_geometry_shortcut' if
                report.get('metrics',{}).get('trajectory_to_candidate_max_m',0)>2.5 else 'local_trajectory_horizon')
            save()
            # A local planning horizon is not a reason to alter an accepted road route.
            if (report.get('metrics',{}).get('terminal_error_m',0)>10
                    and report.get('metrics',{}).get('trajectory_to_candidate_max_m',0)<2.5): break
            response=call(clearer,ClearRoute.Request())
            if not response.status.success or not spin(lambda:state['route_state'][1].state==RouteState.UNSET): break
        report['stationary_at_completion']=stationary()
    except (RuntimeError,ValueError,KeyboardInterrupt) as exc:
        report['error']=str(exc)
    finally:
        if component_restore:
            try:
                loader,unloader,request=component_restore
                if replacement_id is not None:
                    unload=UnloadNode.Request();unload.unique_id=replacement_id
                    if not call(unloader,unload).success: raise RuntimeError('Cannot unload validation smoother')
                report['parameters_restored']=call(loader,request).success
            except RuntimeError as exc: report['parameters_restored']=False;report['restore_error']=str(exc)
        log=BASE/'autoware_stack_validation.log'
        if log.exists():
            report['planning_latency_warning_observed_in_stack_log']='planning component latency is larger than threshold' in log.read_text(errors='replace')
        save();plot(report,c,out/'autoware_route_validation.png')
        node.destroy_node();rclpy.shutdown()
    print(yaml.safe_dump({k:v for k,v in report.items() if k!='trajectory'},sort_keys=False))
    return 0 if report['status']=='AUTOWARE_ROUTE_VERIFIED' else 2


if __name__=='__main__': raise SystemExit(main())
