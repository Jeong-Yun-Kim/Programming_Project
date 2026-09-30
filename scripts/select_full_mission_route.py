#!/usr/bin/env python3
"""Survey a LIVE Town05 world and select a measured full-mission route draft.

No vehicle control, world ticks, traffic-light changes or map reload by default.
All persisted poses use the project's ROS map convention (negated CARLA y/yaw).
See docs/full_mission_route.md for evidence limits and explicit map-load options.
"""

import argparse
from collections import Counter
from datetime import datetime, timezone
import hashlib
import math
from pathlib import Path
import queue
import sys
import textwrap
import time
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from full_mission_parking import ParkingSurvey
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/project_support'))
from project_support.scenarios import carla_spawn_string, load_scenario


def angle_delta(a, b):
    return (b - a + 180.0) % 360.0 - 180.0


def pose(transform):
    """Same handedness and yaw normalization as generate_scenarios.py."""
    p, r = transform.location, transform.rotation
    yaw = -math.radians(r.yaw)
    return dict(x=round(p.x, 6), y=round(-p.y, 6), z=round(p.z, 6),
                yaw=math.atan2(math.sin(yaw), math.cos(yaw)))


def waypoint_record(w):
    return dict(pose(w.transform), road_id=w.road_id, section_id=w.section_id,
                lane_id=w.lane_id, s=round(w.s, 6), lane_width_m=round(w.lane_width, 4),
                junction_id=w.junction_id if w.is_junction else None)


def cumulative_distances(path):
    result = [0.0]
    for a, b in zip(path, path[1:]):
        result.append(result[-1] + a.transform.location.distance(b.transform.location))
    return result


def curves(path, distances):
    """Group sustained >0.6 deg/m curvature, merge gaps <=6m, require 25 deg."""
    increments = [abs(angle_delta(a.transform.rotation.yaw, b.transform.rotation.yaw))
                  for a, b in zip(path, path[1:])]
    active = [i for i, v in enumerate(increments)
              if v / max(distances[i + 1] - distances[i], 0.01) > 0.6]
    groups = []
    for i in active:
        if groups and distances[i] - distances[groups[-1][-1] + 1] <= 6.0:
            groups[-1].append(i)
        else:
            groups.append([i])
    found = []
    for group in groups:
        a, b = group[0], group[-1] + 1
        change = sum(increments[a:b])
        if change >= 25:
            found.append(dict(start_index=a, end_index=b,
                              start_distance_m=round(distances[a], 3),
                              end_distance_m=round(distances[b], 3),
                              heading_change_deg=round(change, 3),
                              start_pose=waypoint_record(path[a]),
                              end_pose=waypoint_record(path[b])))
    return found, sum(increments)


def enumerate_paths(start, step, max_distance, max_expansions, reverse=False):
    """Directed next() graph; no teleport, reverse lane or implicit lane change."""
    stack = [([start], 0.0, {start.id})]
    paths, expanded, discontinuities = [], 0, []
    while stack and expanded < max_expansions:
        path, distance, visited = stack.pop()
        expanded += 1
        previous = path[-1]
        if distance >= max_distance:
            paths.append(path)
            continue
        following = sorted((previous.previous(step) if reverse else previous.next(step)), key=lambda w: (w.road_id, w.lane_id, w.s))
        valid = []
        for w in following:
            segment = previous.transform.location.distance(w.transform.location)
            if str(w.lane_type) != 'Driving' or w.id in visited:
                continue
            if segment > max(step * 2, 5.0):
                discontinuities.append(dict(from_waypoint=waypoint_record(previous),
                                            to_waypoint=waypoint_record(w), gap_m=segment))
                continue
            valid.append((w, segment))
        if not valid:
            paths.append(path)
        for w, segment in valid:
            stack.append((path + [w], distance + segment, visited | {w.id}))
    return paths, dict(expanded_nodes=expanded, terminal_paths=len(paths),
                       search_truncated=bool(stack), rejected_discontinuities=discontinuities)


def signal_inventory(world):
    records, pairs = [], []
    for actor in sorted(world.get_actors().filter('traffic.traffic_light'), key=lambda a: a.id):
        stops = actor.get_stop_waypoints()
        record = dict(actor_id=actor.id, opendrive_id=actor.get_opendrive_id(),
                      actor_pose=pose(actor.get_transform()), state_at_survey=str(actor.get_state()),
                      stop_waypoints=[waypoint_record(w) for w in stops],
                      affected_waypoints=[waypoint_record(w) for w in actor.get_affected_lane_waypoints()])
        records.append(record)
        pairs.extend((record, w) for w in stops)
    return records, pairs


def route_signals(path, distances, signals, tolerance=3.0):
    """Match stop waypoint by road/section/lane AND heading; never nearest actor."""
    matches = []
    for record, stop in signals:
        indices = [i for i, w in enumerate(path)
                   if (w.road_id, w.section_id, w.lane_id) ==
                   (stop.road_id, stop.section_id, stop.lane_id)
                   and abs(angle_delta(w.transform.rotation.yaw, stop.transform.rotation.yaw)) < 30]
        if not indices:
            continue
        i = min(indices, key=lambda i: path[i].transform.location.distance(stop.transform.location))
        error = path[i].transform.location.distance(stop.transform.location)
        if error > tolerance:
            continue
        t = path[i].transform
        f = t.get_forward_vector()
        v = stop.transform.location - t.location
        d = distances[i] + v.x * f.x + v.y * f.y + v.z * f.z
        if not 0 <= d <= distances[-1]:
            continue
        matches.append(dict(actor_id=record['actor_id'], opendrive_id=record['opendrive_id'],
                            stop_pose=waypoint_record(stop), route_index=i,
                            distance_from_start_m=round(d, 3), match_error_m=round(error, 4),
                            state_at_survey=record['state_at_survey']))
    # Some maps expose more than one actor for a single stop line. Keep the actors
    # in the inventory; route events represent distinct physical stop lines.
    unique = []
    for item in sorted(matches, key=lambda r: (r['distance_from_start_m'], r['actor_id'])):
        if not unique or abs(item['distance_from_start_m'] - unique[-1]['distance_from_start_m']) > 2:
            unique.append(item)
    return unique


class LaneletSurvey:
    """Load this project's OSM local_x/local_y and build Lanelet2 traffic rules.

    This checks lane matching and graph following, not an Autoware route-service
    request or the motion planner's ability to negotiate the route.
    """
    def __init__(self, path):
        self.path = path
        self.error = None
        self.cache = {}
        try:
            import lanelet2
            self.ll = lanelet2
            root = ET.parse(path).getroot()
            points, lines = {}, {}
            for node in root.findall('node'):
                tags = {t.get('k'): t.get('v') for t in node.findall('tag')}
                points[node.get('id')] = lanelet2.core.Point3d(
                    int(node.get('id')), float(tags['local_x']), float(tags['local_y']), float(tags.get('ele', 0)))
            for way in root.findall('way'):
                lines[way.get('id')] = lanelet2.core.LineString3d(
                    int(way.get('id')), [points[n.get('ref')] for n in way.findall('nd')],
                    {t.get('k'): t.get('v') for t in way.findall('tag')})
            lanelets = []
            for relation in root.findall('relation'):
                tags = {t.get('k'): t.get('v') for t in relation.findall('tag')}
                if tags.get('type') != 'lanelet':
                    continue
                members = {m.get('role'): m.get('ref') for m in relation.findall('member')}
                lanelets.append(lanelet2.core.Lanelet(int(relation.get('id')),
                                                    lines[members['left']], lines[members['right']], tags))
            self.map = lanelet2.core.createMapFromLanelets(lanelets)
            rules = lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,
                                                 lanelet2.traffic_rules.Participants.Vehicle)
            self.graph = lanelet2.routing.RoutingGraph(self.map, rules)
        except (ImportError, OSError, KeyError, RuntimeError, ValueError) as exc:
            self.error = str(exc)

    def match(self, w):
        if w.id in self.cache:
            return self.cache[w.id]
        p = pose(w.transform)
        nearest = self.ll.geometry.findNearest(self.map.laneletLayer,
                                               self.ll.core.BasicPoint2d(p['x'], p['y']), 8)
        choices = []
        for distance, lane in nearest:
            center = list(lane.centerline)
            if len(center) < 2 or distance > 0.8:
                continue
            j = min(range(len(center) - 1), key=lambda j: (center[j].x-p['x'])**2 + (center[j].y-p['y'])**2)
            yaw = math.degrees(math.atan2(center[j+1].y-center[j].y, center[j+1].x-center[j].x))
            if abs(angle_delta(math.degrees(p['yaw']), yaw)) < 35:
                choices.append((distance, lane.id))
        value = min(choices)[1] if choices else None
        self.cache[w.id] = value
        return value

    def check(self, path):
        if self.error:
            return dict(status='unverified', reason=self.error, route_service_verified=False)
        sequence, missing = [], []
        for i, w in enumerate(path):
            identifier = self.match(w)
            if identifier is None:
                missing.append(i)
            elif not sequence or sequence[-1] != identifier:
                sequence.append(identifier)
        breaks = []
        for a, b in zip(sequence, sequence[1:]):
            following = {v.id for v in self.graph.following(self.map.laneletLayer[a], False)}
            if b not in following:
                breaks.append([a, b])
        return dict(status='connected' if not missing and not breaks else 'disconnected',
                    lanelet_ids=sequence, unmatched_indices=missing, disconnected_pairs=breaks,
                    route_service_verified=False, method='Lanelet2 local_xy, Vehicle traffic rules, following only')



def evaluate(path, signals, parking, lanelets, original_start):
    distances = cumulative_distances(path)
    turns, heading = curves(path, distances)
    lights = route_signals(path, distances, signals)
    # Select the first actual controlling light; never hide an earlier light.
    light = lights[0] if lights else None
    pre = [c for c in turns if light and c['end_distance_m']+5 < light['distance_from_start_m']]
    post = [c for c in turns if light and c['start_distance_m'] > light['distance_from_start_m']+2]
    length = distances[-1]
    after = length-light['distance_from_start_m'] if light else 0
    failures = []
    if not light: failures.append('no controlling traffic light')
    if light and light['distance_from_start_m'] < 45: failures.append('traffic light too close to start')
    if not pre: failures.append('no completed clear curve before first light')
    if not post: failures.append('no clear curve after light')
    if after < 50: failures.append('less than 50m driving after light')
    if length < 180: failures.append('less than 180m road driving')
    initial = turns[0]['start_distance_m'] if turns else length
    if initial < 30: failures.append('initial straight less than 30m')
    initial_heading = sum(abs(angle_delta(a.transform.rotation.yaw,b.transform.rotation.yaw))
                          for i,(a,b) in enumerate(zip(path,path[1:])) if distances[i] < 28)
    if initial_heading > 8: failures.append('start lies within a curve')
    if light and not .25 <= light['distance_from_start_m']/length <= .72:
        failures.append('first signal outside middle of route')
    if not parking: failures.append('no measured parking entrance and slot')
    connectivity = lanelets.check(path) if lanelets else dict(status='not_checked')
    # Explicit demo-oriented components; shorter is not automatically better.
    components = dict(
        preferred_length=max(0, 20-abs(length-250)*0.12)+(5 if 200<=length<=300 else 0),
        centered_signal=max(0, 20-abs(light['distance_from_start_m']/length-0.5)*60) if light else 0,
        separated_curves=20 if pre and post else 0,
        parking_naturalness=(12 if parking and parking['kind'] in ('measured_paved_space','barrier_lot') else 6) if parking else 0,
        parked_neighbors=8 if parking and parking['both_sides_available'] else 0,
        initial_straight=max(0, 18-abs(initial-45)*.3),
        after_signal_straight=8 if post and post[0]['start_distance_m']-light['distance_from_start_m']>=50 else 0,
        visual_readability=max(0, 8-len({w.junction_id for w in path if w.is_junction})*2),
        implementation_simplicity=8 if len(lights)==1 else max(0, 8-(len(lights)-1)*4),
        lot_entry=12 if parking and parking['kind']=='barrier_lot' else 0)
    sequence = []
    for w in path:
        key = [w.road_id, w.lane_id]
        if not sequence or sequence[-1] != key: sequence.append(key)
    return dict(route_length_m=round(length, 3), initial_straight_m=round(initial,3),
                cumulative_heading_change_deg=round(heading, 3),
                first_curve=pre[0] if pre else (turns[0] if turns else None),
                second_curve=post[0] if post else None, all_curves=turns,
                traffic_light=light, all_traffic_lights=lights, after_light_distance_m=round(after, 3),
                lane_sequence=sequence, lanelet2_static=connectivity,
                autoware=dict(status='not_verified',route_service_verified=False,trajectory_generated=False),
                original_start_preserved=original_start,
                preferred_length_satisfied=200 <= length <= 300, parking=parking,
                score_components={k: round(v, 3) for k, v in components.items()},
                score=round(sum(components.values()) - 40*len(failures), 3),
                eligible=not failures, rejection_reasons=failures)


def draw(world, path, selected, carla, lifetime):
    colors = dict(start=carla.Color(0,255,0), route=carla.Color(0,80,255),
                  stop=carla.Color(255,0,0), entrance=carla.Color(255,128,0), boundary=carla.Color(255,255,255), approach=carla.Color(255,255,0), goal=carla.Color(0,255,255))
    def location(p, lift=0.4):
        return carla.Location(x=p['x'], y=-p['y'], z=p['z']+lift)
    for a,b in zip(path,path[1:]):
        world.debug.draw_line(location(pose(a.transform)),location(pose(b.transform)),
                              thickness=0.12,color=colors['route'],life_time=lifetime)
    marks = [(selected['start_pose'],'START','start')]
    for i,p in enumerate(selected['waypoints'],1): marks.append((p,str(i),'route'))
    marks += [(selected['traffic_light']['stop_pose'],'STOP','stop'),
              (selected['parking']['entrance_pose'],'PARKING ENTRANCE','entrance'),
              (selected['parking']['approach_pose'],'PARKING APPROACH','approach'),
              (selected['parking']['goal_pose'],'PARKING GOAL','goal')]
    for p,label,color in marks:
        world.debug.draw_point(location(p),size=0.25,color=colors[color],life_time=lifetime)
        world.debug.draw_string(location(p,1.2),label,color=colors[color],life_time=lifetime,
                                draw_shadow=True)
    parking = selected['parking']
    parking_points=[parking['approach_pose'],parking['entrance_road_pose'],parking['entrance_pose'],parking['goal_pose']]
    for a,b in zip(parking_points,parking_points[1:]):
        world.debug.draw_line(location(a),location(b),thickness=0.1,
                              color=colors['entrance'],life_time=lifetime)
    boundary=parking['slot_boundary']
    for a,b in zip(boundary,boundary[1:]+boundary[:1]):
        world.debug.draw_line(location(a),location(b),thickness=0.12,
                              color=colors['boundary'],life_time=lifetime)
    all_points = [w.transform.location for w in path] + [location(parking['goal_pose'])]
    xs,ys = [p.x for p in all_points],[p.y for p in all_points]
    height = max(60, (max(xs)-min(xs))*0.75, (max(ys)-min(ys))*1.1)
    spectator = carla.Transform(carla.Location(x=(min(xs)+max(xs))/2,y=(min(ys)+max(ys))/2,z=height),
                                carla.Rotation(pitch=-90,yaw=0))
    world.get_spectator().set_transform(spectator)
    return spectator


def capture(world, transform, output, carla, timeout):
    """Temporary RGB sensor; wait for existing ticks and always destroy our sensor."""
    blueprint = world.get_blueprint_library().find('sensor.camera.rgb')
    for key,value in dict(image_size_x='1600', image_size_y='1000', fov='100', sensor_tick='0.1').items():
        blueprint.set_attribute(key,value)
    sensor = world.spawn_actor(blueprint,transform)
    frames = queue.Queue(maxsize=1)
    def receive(frame):
        if frames.empty():
            try: frames.put_nowait(frame)
            except queue.Full: pass
    try:
        sensor.listen(receive)
        frame = frames.get(timeout=timeout)
        frame.save_to_disk(str(output))
        return dict(path=str(output), frame=frame.frame, sensor_destroyed=True)
    except queue.Empty:
        return dict(error='No image received; synchronous world requires its existing tick owner. No tick was issued.')
    finally:
        sensor.stop()
        sensor.destroy()


def overview(road_map, paths, candidates, selected_path, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(12,10))
    roads=road_map.generate_waypoints(2)
    ax.scatter([w.transform.location.x for w in roads],[-w.transform.location.y for w in roads],
               s=3,color='0.83',label='Town05 driving waypoints')
    for i,candidate in enumerate(candidates):
        path=paths[candidate['path_index']]
        ax.plot([w.transform.location.x for w in path],[-w.transform.location.y for w in path],
                color=['blue','#7b2cbf','#198f8f'][i%3],linewidth=2 if i==0 else 1.1,
                alpha=1 if i==0 else .6,label=candidate['id'])
    if candidates:
        chosen=next((c for c in candidates if paths[c['path_index']] is selected_path),candidates[0])
        p=chosen['parking']
        marks=[(chosen['start_pose'],'START','green'),(chosen['traffic_light']['stop_pose'],'LIGHT STOP','red'),
               (p['entrance_pose'],'ENTRANCE','darkorange'),(p['approach_pose'],'APPROACH','#b59c00'),
               (p['goal_pose'],'PARKING GOAL','#00a9b5')]
        for point,label,color in marks:
            ax.scatter(point['x'],point['y'],s=65,color=color,edgecolors='black',zorder=5)
            ax.annotate(label,(point['x'],point['y']),xytext=(5,6),textcoords='offset points',fontsize=8,color=color)
        for curve,label in [(chosen['first_curve'],'CURVE 1'),(chosen['second_curve'],'CURVE 2')]:
            color='magenta' if label=='CURVE 1' else 'darkorange'
            segment=selected_path[curve['start_index']:curve['end_index']+1]
            ax.plot([w.transform.location.x for w in segment],[-w.transform.location.y for w in segment],color=color,linewidth=3,label=label)
            point=curve['start_pose'];ax.annotate(label,(point['x'],point['y']),fontsize=8,color=color)
        for light in chosen.get('all_traffic_lights',[])[1:]:
            point=light['stop_pose'];ax.scatter(point['x'],point['y'],color='red',s=45,zorder=5)
            ax.annotate('STOP '+light['opendrive_id'],(point['x'],point['y']),fontsize=8,color='red')
        points=[w.transform.location for c in candidates for w in paths[c['path_index']]]
        ax.set_xlim(min(v.x for v in points)-35,max(v.x for v in points)+35)
        ax.set_ylim(min(-v.y for v in points)-35,max(-v.y for v in points)+35)
        ax.set_title(f"Town05 LIVE | recommended {chosen['id']} | {chosen['route_length_m']:.1f} m | Autoware: {chosen['autoware']['status']}\nParking entrance: {p['entrance_status']}")
    ax.set_aspect('equal');ax.set_xlabel('ROS map x [m]');ax.set_ylabel('ROS map y [m]')
    ax.legend(loc='best');ax.grid(alpha=.2)
    fig.tight_layout();fig.savefig(output,dpi=160);plt.close(fig)


def parking_overview(surfaces, chosen, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    fig,ax=plt.subplots(figsize=(11,9));p=chosen['parking'];g=p['goal_pose']
    for (x,y,z),hit in surfaces.cache.items():
        if hit and abs(x-g['x'])<30 and abs(-y-g['y'])<30:
            ax.plot(x,-y,'.',color={'Roads':'#aaaaaa','Ground':'#dbca98','Terrain':'#abbf91',
                'Sidewalks':'#dddddd'}.get(hit[1],'#65473c'),markersize=3,alpha=.5)
    for center,axes,half,low,high,label in surfaces.obstacles:
        if np.linalg.norm(center-np.array([g['x'],-g['y']]))>40: continue
        points=[center+a*half[0]*axes[0]+b*half[1]*axes[1] for a,b in [(-1,-1),(1,-1),(1,1),(-1,1)]]
        ax.add_patch(Polygon([(v[0],-v[1]) for v in points],facecolor='#705647',alpha=.35))
    boundary=p['slot_boundary']
    ax.add_patch(Polygon([(v['x'],v['y']) for v in boundary],facecolor='cyan',edgecolor='black',alpha=.7,label='Measured MKZ slot'))
    from full_mission_parking import slot_polygon
    for side in p['adjacent_stationary_vehicle_poses']:
        ax.add_patch(Polygon([(v['x'],v['y']) for v in slot_polygon(side,4.892,1.837)],
                            facecolor='gray',alpha=.6,label='Available NPC footprint'))
    marks=[(p['approach_pose'],'APPROACH','gold'),(p['entrance_road_pose'],'ROAD EXIT','blue'),
           (p['entrance_pose'],'ENTRANCE','darkorange'),(g,'GOAL','cyan')]
    ax.plot([v['x'] for v,_,_ in marks],[v['y'] for v,_,_ in marks],'--',color='darkorange')
    for point,label,color in marks:
        ax.scatter(point['x'],point['y'],s=80,color=color,edgecolors='black',zorder=5)
        ax.annotate(label,(point['x'],point['y']),xytext=(6,5),textcoords='offset points')
    ax.set_xlim(min(v['x'] for v,_,_ in marks)-12,max(v['x'] for v,_,_ in marks)+12)
    ax.set_ylim(min(v['y'] for v,_,_ in marks)-12,max(v['y'] for v,_,_ in marks)+12)
    ax.set_title(f"{chosen['id']} | {p['kind']} | slot {p['slot_dimensions_m']['length']:.1f} x {p['slot_dimensions_m']['width']:.1f} m\nEntrance: {p['entrance_status']}; parking maneuver requires review")
    ax.set_aspect('equal');ax.set_xlabel('ROS map x [m]');ax.set_ylabel('ROS map y [m]');ax.grid(alpha=.2)
    fig.tight_layout();fig.savefig(output,dpi=160);plt.close(fig)


def save_yaml(path, document):
    path.parent.mkdir(parents=True,exist_ok=True)
    tmp=path.with_suffix(path.suffix+'.tmp')
    tmp.write_text(yaml.safe_dump(document,sort_keys=False,allow_unicode=True),encoding='utf-8')
    tmp.replace(path)


def append_scenario(path, scenario):
    """Append text, retaining every existing byte and the original YAML anchors."""
    original=path.read_text(encoding='utf-8')
    before=yaml.safe_load(original)
    if 'full_mission_01' in before['scenarios']:
        raise ValueError('full_mission_01 already exists; inspect generated draft instead of overwriting')
    # Existing file must end inside the scenarios mapping, as the current repo does.
    addition=textwrap.indent(yaml.safe_dump({'full_mission_01':scenario},sort_keys=False), '  ')
    result=original.rstrip('\n')+'\n'+addition
    after=yaml.safe_load(result)
    if after.get('scenarios',{}).get('full_mission_01') != scenario:
        raise ValueError('Cannot safely append to this YAML layout')
    for key,value in before['scenarios'].items():
        if after['scenarios'].get(key) != value: raise ValueError(f'Existing scenario changed: {key}')
    tmp=path.with_suffix('.yaml.tmp');tmp.write_text(result,encoding='utf-8');tmp.replace(path)


def shortlist_candidates(ranked, limit=3):
    """Prefer distinct road routes/starts over three adjacent slots on one route."""
    selected=[]
    for c in ranked:
        if not c['eligible']: continue
        duplicate=any(c['lane_sequence']==p['lane_sequence'] and
            math.hypot(c['start_pose']['x']-p['start_pose']['x'],
                       c['start_pose']['y']-p['start_pose']['y'])<18 for p in selected)
        if not duplicate:
            selected.append(c)
        if len(selected)==limit: break
    return selected


def major_waypoints(path, candidate):
    distances=cumulative_distances(path)
    indices={min(range(len(path)),key=lambda i:abs(distances[i]-d)) for d in range(35,int(distances[-1]),45)}
    indices.update(c['start_index'] for c in candidate['all_curves'])
    indices.update(c['end_index'] for c in candidate['all_curves'])
    indices.add(candidate['traffic_light']['route_index'])
    indices.discard(0);indices.discard(len(path)-1)
    return [pose(path[i].transform) for i in sorted(indices)]


def candidate_summary(c):
    light=c['traffic_light']
    return dict(id=c['id'],start=c['start_pose'],total_length_m=c['route_length_m'],
        first_curve_distance_m=c['first_curve']['start_distance_m'],
        first_traffic_light_distance_m=light['distance_from_start_m'],
        traffic_light_opendrive_id=light['opendrive_id'],after_light_distance_m=c['after_light_distance_m'],
        second_curve_distance_m=c['second_curve']['start_distance_m'],
        parking_approach=c['parking']['approach_pose'],parking_goal=c['parking']['goal_pose'],
        parking_lot_distance_m=c['parking']['parking_lot_distance_m'],
        parking_kind=c['parking']['kind'],parking_entry_status=c['parking']['entrance_status'],
        autoware_validation_state=c['autoware']['status'])


def main():
    config=yaml.safe_load((ROOT/'configs/carla.yaml').read_text())
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host',default=config['host'])
    parser.add_argument('--port',type=int,default=config['port'])
    parser.add_argument('--timeout',type=float,default=10)
    parser.add_argument('--load-town05',action='store_true')
    parser.add_argument('--output',type=Path,default=ROOT/'configs/generated/full_mission_01.yaml')
    parser.add_argument('--scenarios',type=Path,default=ROOT/'configs/scenarios.yaml')
    parser.add_argument('--lanelet-map',type=Path,default=Path.home()/'autoware_data/maps/Town05/lanelet2_map.osm')
    parser.add_argument('--max-distance',type=float,default=340)
    parser.add_argument('--step',type=float,default=2)
    parser.add_argument('--max-expansions',type=int,default=30000)
    parser.add_argument('--max-parking-approaches',type=int,default=24)
    parser.add_argument('--lifetime',type=float,default=600)
    parser.add_argument('--no-draw',action='store_true')
    parser.add_argument('--capture',action='store_true')
    parser.add_argument('--model-open-barriers',action='store_true',
        help='Read-only conditional preview: disregard identified parking barriers in geometry, mark entry as requiring opening')
    parser.add_argument('--validate-autoware',action='store_true',
        help='Set a route only when current stopped localization matches a shortlisted start; never teleport or engage')
    parser.add_argument('--autoware-timeout',type=float,default=15)
    args=parser.parse_args()
    if args.step<=0 or args.max_distance<180 or args.max_expansions<1 or args.max_parking_approaches<1:
        parser.error('step > 0, max-distance >= 180 and positive search budgets required')
    if args.output.resolve()==args.scenarios.resolve():
        parser.error('Output must be a separate generated draft, never scenarios.yaml')
    import carla
    client=carla.Client(args.host,args.port);client.set_timeout(args.timeout)
    try:
        version=client.get_server_version();world=client.get_world();road_map=world.get_map()
    except RuntimeError as exc:
        parser.exit(2,f'CARLA unavailable: {exc}\nNo new route coordinates were generated.\n')
    if not version.startswith('0.9.16') or not client.get_client_version().startswith('0.9.16'):
        parser.exit(2,'Expected CARLA server/client 0.9.16\n')
    if road_map.name.rsplit('/',1)[-1] not in ('Town05','Town05_Opt'):
        if not args.load_town05: parser.exit(2,f'Current map is {road_map.name}; Town05 required.\n')
        client.set_timeout(60);world=client.load_world('Town05');road_map=world.get_map();client.set_timeout(args.timeout)
    source=load_scenario(args.scenarios,'straight_30m')
    protected=args.scenarios.read_bytes()
    args.output.parent.mkdir(parents=True,exist_ok=True)
    print(f'LIVE {version} {road_map.name}; independent full_mission start search',flush=True)
    lights,signal_pairs=signal_inventory(world)
    lanelets=LaneletSurvey(args.lanelet_map)
    surfaces=ParkingSurvey(world,road_map,carla,config['dimensions'],model_open_barriers=args.model_open_barriers)
    parking_options,parking_inventory=surfaces.options()
    spawn_points=road_map.get_spawn_points()
    inventory=dict(timestamp_utc=datetime.now(timezone.utc).isoformat(),server_version=version,
        client_version=client.get_client_version(),world_id=world.id,map=road_map.name,
        frame=world.get_snapshot().frame,source='live CARLA Python API',
        opendrive_sha256=hashlib.sha256(road_map.to_opendrive().encode()).hexdigest(),
        baseline_start_pose=source['start_pose'],start_policy='independent driving waypoint; baseline unchanged',
        traffic_lights=lights,spawn_points=[pose(t) for t in spawn_points],
        topology_edge_count=len(road_map.get_topology()),lanelet_map=str(args.lanelet_map),
        lanelet_load_error=lanelets.error,barrier_open_model=args.model_open_barriers,world_modified=False,**parking_inventory)
    approaches=[]
    if args.model_open_barriers:
        parking_options=[o for o in parking_options if o[1]['kind']=='barrier_lot']
    for w,parking in sorted(parking_options,key=lambda o:(o[1]['kind']=='barrier_lot',o[1]['both_sides_available']),reverse=True):
        if any(w.transform.location.distance(a.transform.location)<4 and w.lane_id==a.lane_id and w.road_id==a.road_id for a,p in approaches):
            continue
        approaches.append((w,parking))
        if len(approaches)>=args.max_parking_approaches: break
    inventory['approach_search_truncated']=len(approaches)<len({w.id for w,p in parking_options})
    candidates=[];paths=[];seen=set();graphs=[]
    for ai,(approach,parking) in enumerate(approaches):
        backward,graph=enumerate_paths(approach,args.step,args.max_distance,args.max_expansions,reverse=True)
        graphs.append(graph)
        for reverse_path in backward:
            full=list(reversed(reverse_path));distances=cumulative_distances(full)
            for start_index in range(0,len(full),max(1,round(8/args.step))):
                if distances[-1]-distances[start_index]<180: break
                path=full[start_index:]
                if path[0].is_junction: continue
                key=(path[0].id,path[-1].id,tuple((w.road_id,w.lane_id) for w in path if w.is_junction))
                if key in seen: continue
                seen.add(key)
                result=evaluate(path,signal_pairs,parking,None,False)
                # Keep failures in the report, but don't load static lanelets for
                # thousands of paths that fail the requested mission sequence.
                result.update(id=f'candidate_{len(candidates)+1:04d}',path_index=len(paths),
                    execution_ready=False,parking_entry_status=parking['entrance_status'],
                    start_pose=pose(path[0].transform),end_index=len(path)-1,
                    start_source='live Town05 driving waypoint (reverse directed graph)',
                    nearest_spawn_distance_m=round(min(path[0].transform.location.distance(t.location) for t in spawn_points),3))
                paths.append(path);candidates.append(result)
        print(f'Route search {ai+1}/{len(approaches)}: {len(candidates)} candidates; '
              f'{sum(c["eligible"] for c in candidates)} eligible',flush=True)
    inventory['graph']=dict(direction='previous() search; reversed into forward driving routes',
        terminal_paths=sum(g['terminal_paths'] for g in graphs),expanded_nodes=sum(g['expanded_nodes'] for g in graphs),
        search_truncated=any(g['search_truncated'] for g in graphs),approach_count=len(approaches))
    ranked=sorted(candidates,key=lambda c:(c['eligible'],c['score']),reverse=True)
    shortlist=shortlist_candidates(ranked)
    from full_mission_autoware import validate_candidates
    for candidate in shortlist:
        path=paths[candidate['path_index']]
        candidate['lanelet2_static']=lanelets.check(path)
        candidate['waypoints']=major_waypoints(path,candidate)
        candidate['reference_path']=[dict(waypoint_record(w),distance_from_start_m=round(d,3))
            for w,d in zip(path,cumulative_distances(path))]
    validate_candidates(shortlist,args.validate_autoware,args.autoware_timeout)
    # Actual planner rejection is separate from the advisory static graph.
    selectable=[c for c in shortlist if c['autoware']['status']!='route_rejected']
    chosen=selectable[0] if selectable else None
    inventory['ground_ray_count']=surfaces.ray_count
    inventory['clearance_ray_count']=surfaces.clearance_ray_count
    save_yaml(args.output.with_name('full_mission_01_survey.yaml'),inventory)
    report=dict(source='live CARLA Python API',coordinate_system='ROS map: meters, yaw radians; CARLA y/yaw negated',
        candidate_count=len(ranked),eligible_count=sum(c['eligible'] for c in candidates),
        ground_ray_count=surfaces.ray_count,clearance_ray_count=surfaces.clearance_ray_count,
        eligibility_scope='road_sequence_and_modeled_parking_geometry' if args.model_open_barriers else 'road_sequence_and_current_world_parking_geometry',
        selected_id=chosen['id'] if chosen else None,shortlist=[candidate_summary(c) for c in shortlist],
        candidates=ranked,limitations=['Live footprint/corridor samples do not certify a complete parking maneuver.',
            'Static Lanelet2 following-only disconnection is advisory; Autoware state is separate.',
            'Traffic-light actor IDs apply only to this world session.',
            'No RED/GREEN timing or vehicle controller was changed.'])
    save_yaml(args.output.with_name('full_mission_01_candidates.yaml'),report)
    save_yaml(args.output.with_name('full_mission_01_shortlist_summary.yaml'),dict(
        coordinate_system=report['coordinate_system'],selected_id=report['selected_id'],
        eligibility_scope=report['eligibility_scope'],shortlist=report['shortlist']))
    save_yaml(args.output.with_name('full_mission_01_shortlist.yaml'),dict(selected_id=report['selected_id'],
        coordinate_system=report['coordinate_system'],shortlist=shortlist))
    if not chosen:
        save_yaml(args.output,dict(schema_version=1,source=inventory,scenarios={},validation_status='no_eligible_candidate'))
        print('No eligible measured full mission. Rejections:',dict(Counter(r for c in candidates for r in c['rejection_reasons'])))
        return 3
    path=paths[chosen['path_index']]
    start_pose=dict(chosen['start_pose'],z=chosen['start_pose']['z']+.3)
    scenario=dict(map='Town05',vehicle=source['vehicle'],
        **{k:v for k,v in chosen.items() if k not in ('id','path_index','end_index','start_pose')},
        start_pose=start_pose,goal_pose=pose(path[-1].transform),
        timeout_s=240.0,goal_position_tolerance_m=1.5,goal_yaw_tolerance_rad=.2,stopped_speed_mps=.15,
        description='Live Town05 full mission draft; road goal equals driving-lane parking approach.',
        validation_status='conditional_barrier_open_required' if args.model_open_barriers else 'live_geometry_checked; visual_and_vehicle_maneuver_review_pending',
        selection_reason='Highest demo score with initial straight, first controlling light, separated curves and measured parking.')
    document=dict(schema_version=1,coordinate_system=report['coordinate_system'],source=inventory,
        selected_candidate_id=chosen['id'],scenarios={'full_mission_01':scenario})
    if not args.no_draw:
        transform=draw(world,path,scenario,carla,args.lifetime)
        document['debug']=dict(spectator_pose=pose(transform),pitch_deg=-90,life_time_sim_seconds=args.lifetime)
        if args.capture:
            document['capture']=capture(world,transform,args.output.with_name('full_mission_01_live.png'),carla,args.timeout)
            p=scenario['parking']['goal_pose']
            close=carla.Transform(carla.Location(p['x'],-p['y'],p['z']+32),carla.Rotation(pitch=-90,yaw=0))
            document['parking_capture']=capture(world,close,args.output.with_name('full_mission_01_parking_live.png'),carla,args.timeout)
    save_yaml(args.output,document)
    overview(road_map,paths,shortlist,path,args.output.with_name('full_mission_01_overview.png'))
    parking_overview(surfaces,chosen,args.output.with_name('full_mission_01_parking_slot.png'))
    if args.scenarios.read_bytes()!=protected: raise RuntimeError('scenarios.yaml changed during survey')
    print(yaml.safe_dump(dict(shortlist=report['shortlist'],recommended=chosen['id']),sort_keys=False))
    return 0


if __name__=='__main__':
    raise SystemExit(main())
