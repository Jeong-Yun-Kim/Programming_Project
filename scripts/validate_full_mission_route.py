#!/usr/bin/env python3
"""Replay saved full-mission evidence and probe parking in a live Town05.

Default is read-only. Explicit temporary mode restores confirmed enabled barriers.
The low-speed probe is a measurement fixture, not a parking controller.
"""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import math
from pathlib import Path
import signal
import time

import numpy as np
import yaml

from select_full_mission_route import (ROOT, save_yaml, pose, draw, capture, overview,
                                       signal_inventory, route_signals, cumulative_distances)
from full_mission_parking import ParkingSurvey
from full_mission_autoware import validate_candidates


def load_candidate(path, identifier):
    document = yaml.safe_load(path.read_text())
    candidate = next(c for c in document['shortlist'] if c['id'] == identifier)
    if not candidate.get('reference_path'):
        raise ValueError('Saved full reference path is required')
    return candidate


def probe_path(parking, spacing=.25):
    """Cubic approach-to-slot fixture with measured endpoint headings."""
    a, b = parking['approach_pose'], parking['goal_pose']
    p0, p3 = np.array([a['x'], a['y']]), np.array([b['x'], b['y']])
    p1 = p0 + 10*np.array([math.cos(a['yaw']), math.sin(a['yaw'])])
    p2 = p3 - 9*np.array([math.cos(b['yaw']), math.sin(b['yaw'])])
    n = math.ceil((np.linalg.norm(p1-p0)+np.linalg.norm(p2-p1)+np.linalg.norm(p3-p2))/spacing)
    return [(1-t)**3*p0+3*(1-t)**2*t*p1+3*(1-t)*t*t*p2+t**3*p3
            for t in np.linspace(0,1,n+1)]


def summarize_trial(samples, collisions, reached):
    if not samples:
        return dict(status='not_verified', reason='No vehicle samples')
    return dict(status='passed' if reached and not collisions else 'failed',
                reached_goal=reached, collision_count=len(collisions), collisions=collisions,
                max_abs_pitch_deg=max(abs(p['pitch_deg']) for p in samples),
                max_abs_roll_deg=max(abs(p['roll_deg']) for p in samples),
                z_range_m=max(p['z'] for p in samples)-min(p['z'] for p in samples),
                max_speed_mps=max(p['speed_mps'] for p in samples),
                final_goal_distance_m=samples[-1]['goal_distance_m'])


def physical_verdict(report):
    trial=report.get('vehicle_probe',{})
    if (trial.get('status')!='passed' or not trial.get('actors_destroyed')
            or not report.get('slot_clearance')):
        return 'not_verified'
    if report.get('temporary_barriers_hidden') and not report.get('barriers_restored'):
        return 'not_verified'
    if report.get('temporary_barriers_hidden') or report.get('autoware',{}).get('status')!='trajectory_generated':
        return 'CONDITIONALLY VERIFIED'
    return 'VERIFIED'


def closed_barrier_gap(objects, entry):
    """Projected bounding-box gap, not distance between object origins."""
    side=np.array([-math.sin(entry['yaw']),math.cos(entry['yaw'])])
    intervals=[]
    for obj in objects:
        b=obj.bounding_box;yaw=-math.radians(b.rotation.yaw)
        center=float(np.dot([b.location.x,-b.location.y],side))
        radius=abs(np.dot([math.cos(yaw),math.sin(yaw)],side))*b.extent.x
        radius+=abs(np.dot([-math.sin(yaw),math.cos(yaw)],side))*b.extent.y
        intervals.append((center-radius,center+radius))
    intervals.sort()
    return max(0,float(intervals[1][0]-intervals[0][1]))


def destroy_probe_actors(sensor, vehicle):
    errors=[]
    for actor in (sensor,vehicle):
        if actor is None: continue
        if actor is sensor:
            try: actor.stop()
            except RuntimeError as exc: errors.append(str(exc))
        try:
            if not actor.destroy(): errors.append(f'destroy returned false: {actor.id}')
        except RuntimeError as exc: errors.append(str(exc))
    return errors


def location(carla, p, lift=0):
    return carla.Location(p['x'], -p['y'], p['z']+lift)


def barrier_ray(world, carla, obj):
    b=obj.bounding_box
    return [h for h in world.cast_ray(carla.Location(b.location.x-2,b.location.y,b.location.z),
                                     carla.Location(b.location.x+2,b.location.y,b.location.z))
            if str(h.label)=='Static' and abs(h.location.x-b.location.x)<b.extent.x+.1]


def profile(world, carla, survey, points, output):
    rows=[]; distance=0
    for i,p in enumerate(points):
        if i: distance+=float(np.linalg.norm(p-points[i-1]))
        tangent=points[min(i+1,len(points)-1)]-points[max(0,i-1)]
        tangent=tangent/max(np.linalg.norm(tangent),1e-9)
        for lateral in (-.92,0,.92):
            q=p+lateral*np.array([-tangent[1],tangent[0]])
            hit=survey.ground(float(q[0]),float(-q[1]),.05)
            rows.append(dict(distance_m=round(distance,4),lateral_m=lateral,x=float(q[0]),y=float(q[1]),
                             ground_z=None if hit is None else hit[0],label=None if hit is None else hit[1]))
    with output.open('w') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    center=[r for r in rows if r['lateral_m']==0]
    z=[r['ground_z'] for r in center if r['ground_z'] is not None]
    steps=[abs(b['ground_z']-a['ground_z']) for a,b in zip(center,center[1:])
           if a['ground_z'] is not None and b['ground_z'] is not None]
    return dict(path=str(output),samples=len(rows),missing=sum(r['ground_z'] is None for r in rows),
                center_height_range_m=max(z)-min(z) if z else None,
                center_max_sample_step_m=max(steps) if steps else None), rows


def drive_probe(world, carla, candidate, output, timeout=60):
    vehicle=sensor=None; samples=[];collisions=[];reached=False
    result={}; path=probe_path(candidate['parking']); p=candidate['parking']['approach_pose']
    try:
        bp=world.get_blueprint_library().find('vehicle.lincoln.mkz_2020')
        bp.set_attribute('role_name','full_mission_validation_probe')
        vehicle=world.try_spawn_actor(bp,carla.Transform(location(carla,p,.35),carla.Rotation(yaw=-math.degrees(p['yaw']))))
        if vehicle is None: raise RuntimeError('Probe spawn blocked; no existing actor was moved')
        box=vehicle.bounding_box
        result['dimensions_m']=dict(length=2*box.extent.x,width=2*box.extent.y,height=2*box.extent.z)
        sensor=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=vehicle)
        sensor.listen(lambda e:collisions.append(dict(frame=e.frame,other_id=e.other_actor.id,
            other_type=e.other_actor.type_id,impulse_magnitude=math.sqrt(e.normal_impulse.x**2+e.normal_impulse.y**2+e.normal_impulse.z**2))))
        vehicle.apply_control(carla.VehicleControl(brake=1))
        settled=world.get_snapshot().timestamp.elapsed_seconds
        settle_deadline=time.monotonic()+15
        while world.get_snapshot().timestamp.elapsed_seconds-settled<2:
            world.wait_for_tick(3)
            if time.monotonic()>settle_deadline: raise RuntimeError('Simulation too slow to settle probe')
        start=time.monotonic();previous_progress=start;best=0
        physics=vehicle.get_physics_control()
        max_steer=math.radians(max(w.max_steer_angle for w in physics.wheels))
        while time.monotonic()-start<timeout:
            snapshot=world.wait_for_tick(3);t=vehicle.get_transform();v=vehicle.get_velocity()
            xy=np.array([t.location.x,-t.location.y]);yaw=-math.radians(t.rotation.yaw)
            speed=math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z)
            nearest=min(range(best,len(path)),key=lambda i:float(np.linalg.norm(path[i]-xy)))
            if nearest>best: best=nearest;previous_progress=time.monotonic()
            target=nearest
            while target<len(path)-1 and np.linalg.norm(path[target]-xy)<2: target+=1
            delta=path[target]-xy;ld=max(float(np.linalg.norm(delta)),.5)
            alpha=(math.atan2(delta[1],delta[0])-yaw+math.pi)%(2*math.pi)-math.pi
            steer=-math.atan2(2*2.8605*math.sin(alpha),ld)/max_steer
            distance=float(np.linalg.norm(path[-1]-xy))
            samples.append(dict(frame=snapshot.frame,time_s=snapshot.timestamp.elapsed_seconds,
                x=t.location.x,y=-t.location.y,z=t.location.z,yaw=yaw,pitch_deg=t.rotation.pitch,
                roll_deg=t.rotation.roll,speed_mps=speed,goal_distance_m=distance,path_index=nearest))
            if distance<.65: reached=True;break
            if collisions or abs(t.rotation.pitch)>20 or abs(t.rotation.roll)>15: break
            if time.monotonic()-previous_progress>10: result['stuck']=True;break
            desired=.7 if distance<3 else 1.0
            vehicle.apply_control(carla.VehicleControl(throttle=max(0,min(.35,.22+.5*(desired-speed))),
                brake=.3 if speed>desired+.2 else 0,steer=max(-.7,min(.7,steer))))
        vehicle.apply_control(carla.VehicleControl(brake=1))
        for _ in range(10): world.wait_for_tick(3)
        result.update(summarize_trial(samples,collisions,reached))
    finally:
        # Attempt every cleanup even if an earlier operation fails.
        errors=destroy_probe_actors(sensor,vehicle)
        result['cleanup_errors']=errors
        result['actors_destroyed']=not errors
        if samples:
            with output.open('w') as f:
                writer=csv.DictWriter(f,fieldnames=list(samples[0]));writer.writeheader();writer.writerows(samples)
        result['telemetry_csv']=str(output)
    return result


def evidence_plots(report, rows, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    from full_mission_parking import slot_polygon
    c=report['candidate'];p=c['parking']
    fig,(ax,profile_ax)=plt.subplots(1,2,figsize=(14,7))
    ax.set_facecolor('#444444')
    for b in report['barriers']:
        polygon=slot_polygon(dict(**b['bbox_center'],yaw=-math.radians(b['bbox_yaw_deg'])),
                             2*b['bbox_extent']['x'],2*b['bbox_extent']['y'])
        ax.add_patch(Polygon([(v['x'],v['y']) for v in polygon],color='red',alpha=.8))
        ax.annotate('BARRIER (restored)',(b['pose']['x'],b['pose']['y']),color='salmon',fontsize=8)
    slot=p['slot_boundary']
    ax.add_patch(Polygon([(v['x'],v['y']) for v in slot],fill=False,edgecolor='white',linewidth=2))
    car=slot_polygon(p['goal_pose'],4.892381668,1.836713314)
    ax.add_patch(Polygon([(v['x'],v['y']) for v in car],fill=False,edgecolor='cyan',linestyle='--'))
    for key,label,color in [('approach_pose','APPROACH','yellow'),('entrance_pose','ENTRANCE','orange'),('goal_pose','GOAL','cyan')]:
        v=p[key];ax.scatter(v['x'],v['y'],color=color);ax.annotate(label,(v['x'],v['y']),color=color,xytext=(5,6),textcoords='offset points')
    planned=np.array(probe_path(p));ax.plot(planned[:,0],planned[:,1],':',color='white',label='Probe reference')
    telemetry=out/'vehicle_telemetry.csv'
    if telemetry.exists() and report.get('vehicle_probe'):
        data=list(csv.DictReader(telemetry.open()))
        ax.plot([float(r['x']) for r in data],[float(r['y']) for r in data],color='#55aaff',label='Measured MKZ motion')
    ax.set_aspect('equal');ax.set_xlabel('ROS map x [m]');ax.set_ylabel('ROS map y [m]');ax.legend()
    ax.set_title('Measured entry and 5.8 x 2.8 m slot')
    for lateral in (-.92,0,.92):
        r=[r for r in rows if r['lateral_m']==lateral]
        profile_ax.plot([r['distance_m'] for r in r],[r['ground_z'] for r in r],'.-',label=f'Lateral {lateral:+.2f} m')
    profile_ax.set_xlabel('Distance from road exit toward slot [m]');profile_ax.set_ylabel('Ground Z [m]')
    profile_ax.set_title('LIVE ray ground profile (spacing <= 0.5 m)');profile_ax.grid();profile_ax.legend()
    fig.tight_layout();fig.savefig(out/'parking_evidence.png',dpi=160);plt.close(fig)


def annotate_capture(raw_path, transform, report, close=False):
    """Calibrated data overlay; retain the untouched CARLA RGB alongside it."""
    import matplotlib.pyplot as plt
    from full_mission_parking import slot_polygon
    pixels=plt.imread(raw_path);height,width=pixels.shape[:2]
    focal=width/(2*math.tan(math.radians(100)/2))
    inverse=np.array(transform.get_inverse_matrix())
    def project(p):
        q=inverse@np.array([p['x'],-p['y'],p['z']+.4,1])
        return (width/2+focal*q[1]/q[0],height/2-focal*q[2]/q[0])
    fig,ax=plt.subplots(figsize=(16,10));ax.imshow(pixels)
    c=report['candidate'];p=c['parking']
    def line(points,color,label=None):
        xy=np.array([project(v) for v in points]);ax.plot(xy[:,0],xy[:,1],color=color,linewidth=2,label=label)
    line(c['reference_path'],'blue','Road route')
    for key,color in [('first_curve','magenta'),('second_curve','darkorange')]:
        curve=c[key];line(c['reference_path'][curve['start_index']:curve['end_index']+1],color,key.replace('_',' '))
    marks=[(c['start_pose'],'START','lime'),(p['entrance_pose'],'ENTRANCE','orange'),
           (p['approach_pose'],'APPROACH','yellow'),(p['goal_pose'],'GOAL','cyan')]
    marks += [(s['stop_pose'],'STOP '+s['opendrive_id'],'red') for s in c['all_traffic_lights']]
    for v,label,color in marks:
        x,y=project(v)
        if not(0<x<width and 0<y<height): continue
        ax.scatter(x,y,color=color,s=55,edgecolors='black',zorder=5)
        ax.annotate(label,(x,y),xytext=(6,-12),textcoords='offset points',color=color,
                    fontsize=10,bbox=dict(facecolor='black',alpha=.7,pad=2))
    line(p['slot_boundary']+[p['slot_boundary'][0]],'white','Slot boundary')
    for b in report['barriers']:
        polygon=slot_polygon(dict(**b['bbox_center'],yaw=-math.radians(b['bbox_yaw_deg'])),2*b['bbox_extent']['x'],2*b['bbox_extent']['y'])
        line(polygon+[polygon[0]],'red')
        if close:
            x,y=project(b['pose']);ax.annotate('BARRIER location',(x,y),xytext=(8,18),textcoords='offset points',color='red',bbox=dict(facecolor='white',alpha=.8))
    ax.set_xlim(0,width);ax.set_ylim(height,0);ax.axis('off')
    ax.set_title('Town05 candidate_0136 | measured-coordinate overlay | barriers '+
                 ('restored' if report.get('barriers_restored') else 'unchanged'))
    ax.legend(loc='lower left');fig.tight_layout()
    fig.savefig(raw_path.with_name(raw_path.stem+'_annotated.png'),dpi=120);plt.close(fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--shortlist',type=Path,default=ROOT/'configs/generated/conditional/full_mission_01_shortlist.yaml')
    parser.add_argument('--candidate',default='candidate_0136')
    parser.add_argument('--output-dir',type=Path,default=ROOT/'configs/generated/validation/candidate_0136')
    parser.add_argument('--host',default='localhost');parser.add_argument('--port',type=int,default=2000)
    parser.add_argument('--model-open-barriers',action='store_true')
    parser.add_argument('--temporarily-hide-entry-barriers',action='store_true')
    parser.add_argument('--drive-probe',action='store_true')
    parser.add_argument('--capture',action='store_true')
    parser.add_argument('--validate-autoware',action='store_true')
    args=parser.parse_args()
    import carla
    c=load_candidate(args.shortlist,args.candidate);out=args.output_dir
    if (out/'validation.yaml').exists():
        out=out.with_name(out.name+'_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
    out.mkdir(parents=True,exist_ok=True)
    report=dict(candidate_id=c['id'],status='not_verified',source_shortlist=str(args.shortlist),
        source_sha256=hashlib.sha256(args.shortlist.read_bytes()).hexdigest(),candidate=c,
        permanent_world_changes=False,temporary_barriers_hidden=False,
        limitations=['Route/trajectory acceptance is separate from physical parking entry.',
                     'A failed probe alone does not prove every vehicle path is impossible.'])
    save_yaml(out/'validation.yaml',report)
    client=carla.Client(args.host,args.port);client.set_timeout(10)
    hidden=[];world=None;spectator_pose=None
    def interrupted(signum,frame): raise KeyboardInterrupt(f'signal {signum}')
    signal.signal(signal.SIGTERM,interrupted)
    try:
        world=client.get_world();road=world.get_map()
        if road.name.rsplit('/',1)[-1] not in ('Town05','Town05_Opt'): raise RuntimeError('Town05 required; map is never reloaded')
        if not client.get_server_version().startswith('0.9.16'): raise RuntimeError('CARLA 0.9.16 required')
        source=yaml.safe_load(args.shortlist.with_name('full_mission_01_survey.yaml').read_text())
        map_hash=hashlib.sha256(road.to_opendrive().encode()).hexdigest()
        if map_hash!=source['opendrive_sha256']: raise RuntimeError('Saved/live OpenDRIVE mismatch')
        report['live']=dict(server_version=client.get_server_version(),world_id=world.id,map=road.name,
                           frame=world.get_snapshot().frame,opendrive_sha256=map_hash)
        path=[road.get_waypoint_xodr(p['road_id'],p['lane_id'],p['s']) for p in c['reference_path']]
        if any(w is None for w in path): raise RuntimeError('Saved waypoint unavailable')
        error=max(location(carla,p).distance(w.transform.location) for p,w in zip(c['reference_path'],path))
        report['reference_path_max_error_m']=error
        if error>.05: raise RuntimeError('Saved/live waypoint mismatch')
        _,pairs=signal_inventory(world)
        report['live_traffic_lights']=route_signals(path,cumulative_distances(path),pairs)
        if [s['opendrive_id'] for s in report['live_traffic_lights']] != [s['opendrive_id'] for s in c['all_traffic_lights']]:
            raise RuntimeError('Saved/live controlling traffic lights differ')
        parking=c['parking'];entry=parking['entrance_pose']
        objects=[o for o in world.get_environment_objects(carla.CityObjectLabel.Any)
                 if o.name.startswith('SM_ParkingBarrier') and o.transform.location.distance(location(carla,entry))<10]
        if len(objects)!=2: raise RuntimeError('Expected exactly two measured entry barriers')
        report['barriers']=[dict(id=o.id,name=o.name,pose=pose(o.transform),
            bbox_center=dict(x=o.bounding_box.location.x,y=-o.bounding_box.location.y,z=o.bounding_box.location.z),
            bbox_extent=dict(x=o.bounding_box.extent.x,y=o.bounding_box.extent.y,z=o.bounding_box.extent.z),
            bbox_yaw_deg=o.bounding_box.rotation.yaw,collision_ray_present=bool(barrier_ray(world,carla,o))) for o in objects]
        report['closed_barrier_bbox_gap_m']=closed_barrier_gap(objects,entry)
        validate_candidates([c],args.validate_autoware,10)
        report['autoware']=c['autoware']
        report['sequence']=dict(first_curve_to_stop_m=round(c['traffic_light']['distance_from_start_m']-c['first_curve']['end_distance_m'],3),
            stop_to_second_curve_m=round(c['second_curve']['start_distance_m']-c['traffic_light']['distance_from_start_m'],3),
            second_curve_to_approach_m=round(c['route_length_m']-c['second_curve']['end_distance_m'],3),
            all_traffic_lights=c['all_traffic_lights'])
        if args.temporarily_hide_entry_barriers:
            if not all(b['collision_ray_present'] for b in report['barriers']):
                raise RuntimeError('Cannot establish original enabled state; refuse barrier mutation')
            hidden=[o.id for o in objects]
            world.enable_environment_objects(set(hidden),False)
            report['temporary_barriers_hidden']=True
            report['hidden_collision_rays_clear']=all(not barrier_ray(world,carla,o) for o in objects)
            if not report['hidden_collision_rays_clear']: raise RuntimeError('Hidden barrier still collides with rays')
        dimensions=yaml.safe_load((ROOT/'configs/carla.yaml').read_text())['dimensions']
        survey=ParkingSurvey(world,road,carla,dimensions,model_open_barriers=args.model_open_barriers)
        report['model_open_barriers']=args.model_open_barriers
        a,b=parking['entrance_road_pose'],parking['goal_pose']
        distance=math.hypot(a['x']-b['x'],a['y']-b['y'])
        line=[np.array([a['x']+u*(b['x']-a['x']),a['y']+u*(b['y']-a['y'])])
              for u in np.linspace(0,1,math.ceil(distance/.5)+1)]
        report['ground_profile'],rows=profile(world,carla,survey,line,out/'ground_profile.csv')
        report['probe_ground_profile'],_=profile(world,carla,survey,probe_path(parking),out/'probe_ground_profile.csv')
        # Cross-gate rays at bumper/body heights measure the central clear opening.
        yaw=entry['yaw'];side=np.array([-math.sin(yaw),math.cos(yaw)])
        center=np.array([entry['x'],entry['y']]);widths=[]
        for height in (.3,.6,1.0,1.4):
            extents=[]
            for sign in (-1,1):
                target=center+sign*8*side
                hits=[h for h in world.cast_ray(location(carla,dict(x=center[0],y=center[1],z=entry['z']+height)),
                    location(carla,dict(x=target[0],y=target[1],z=entry['z']+height))) if not survey.barrier_hit(h)]
                extents.append(min((math.hypot(h.location.x-center[0],-h.location.y-center[1]) for h in hits),default=8))
            widths.append(dict(height_above_entry_m=height,left_m=extents[0],right_m=extents[1],width_m=sum(extents),
                               bounded=all(v<8 for v in extents)))
        report['entrance_cross_sections']=widths
        report['entrance_width_m']=min(v['width_m'] for v in widths)
        report['slot_clearance']=survey.footprint(parking['goal_pose']['x'],-parking['goal_pose']['y'],
            parking['goal_pose']['z'],-parking['goal_pose']['yaw'],lot=True)
        if args.drive_probe:
            if args.model_open_barriers and not args.temporarily_hide_entry_barriers:
                raise RuntimeError('Modeled barriers cannot certify a physical drive: use explicit temporary hide mode')
            # Never take over a stopped synchronous world or change its settings.
            world.wait_for_tick(3)
            report['vehicle_probe']=drive_probe(world,carla,c,out/'vehicle_telemetry.csv')
            dims=report['vehicle_probe']['dimensions_m']
            report['slot_dimension_surplus_m']={k:parking['slot_dimensions_m'][k]-dims[k] for k in ('length','width')}
        report['adjacent_vehicle_space']={}
        goal=parking['goal_pose']
        for sign in (-1,1):
            px=goal['x']-sign*3.2*math.sin(goal['yaw']);py=goal['y']+sign*3.2*math.cos(goal['yaw'])
            report['adjacent_vehicle_space'][str(sign)]=bool(survey.footprint(px,-py,goal['z'],-goal['yaw'],lot=True))
        # Restore before rendering: a renderer crash must not prolong the mutation.
        if hidden:
            world.enable_environment_objects(set(hidden),True)
            report['barriers_restored']=all(bool(barrier_ray(world,carla,o)) for o in objects)
            if not report['barriers_restored']: raise RuntimeError('Barrier restoration ray check failed')
            hidden=[]
        report['status']=physical_verdict(report)
        if report['status']!='not_verified':
            report['conditions']=['Runtime barrier opening required'] if report['temporary_barriers_hidden'] else []
            if c['autoware']['status']!='trajectory_generated': report['conditions'].append('Autoware route/trajectory not verified')
        else:
            report['reason']='Physical probe incomplete or unsuccessful; no unsupported candidate rejection'
        save_yaml(out/'validation.yaml',report)
        evidence_plots(report,rows,out)
        if args.capture:
            spectator_pose=world.get_spectator().get_transform()
            transform=draw(world,path,c,carla,120)
            # Align wide image axis with route x span; avoid unnecessary altitude.
            transform.location.z=100
            transform.rotation.yaw=90
            for curve,color in ((c['first_curve'],carla.Color(255,0,255)),(c['second_curve'],carla.Color(255,160,0))):
                for i in range(curve['start_index'],curve['end_index']):
                    world.debug.draw_line(path[i].transform.location+carla.Location(z=.5),path[i+1].transform.location+carla.Location(z=.5),thickness=.2,color=color,life_time=120)
            for o in objects:
                world.debug.draw_string(o.transform.location+carla.Location(z=2),'BARRIER',color=carla.Color(255,0,0),life_time=120)
            report['capture']=capture(world,transform,out/'route_live.png',carla,10)
            close=carla.Transform(location(carla,parking['goal_pose'],32),carla.Rotation(pitch=-90))
            report['parking_capture']=capture(world,close,out/'parking_live.png',carla,10)
            if 'path' in report['capture']: annotate_capture(out/'route_live.png',transform,report)
            if 'path' in report['parking_capture']: annotate_capture(out/'parking_live.png',close,report,True)
            c['path_index']=0
            overview(road,[path],[c],path,out/'route_overview.png')
    except (RuntimeError,ValueError,KeyboardInterrupt) as exc:
        report['error']=f'{type(exc).__name__}: {exc}'
    finally:
        if hidden:
            try:
                world.enable_environment_objects(set(hidden),True)
                report['barriers_restored']=all(bool(barrier_ray(world,carla,o)) for o in objects)
            except RuntimeError as exc: report['barriers_restored']=False;report['restore_error']=str(exc)
            if not report.get('barriers_restored'): report['status']='not_verified'
        if spectator_pose is not None:
            try: world.get_spectator().set_transform(spectator_pose)
            except RuntimeError as exc: report['spectator_restore_error']=str(exc)
        save_yaml(out/'validation.yaml',report)
    print(yaml.safe_dump({k:v for k,v in report.items() if k not in ('candidate','barriers')},sort_keys=False))
    return 0 if report['status'] in ('VERIFIED','CONDITIONALLY VERIFIED') else 2


if __name__=='__main__':
    raise SystemExit(main())
