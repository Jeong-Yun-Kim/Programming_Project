"""Live parking evidence, independent of route/Lanelet2 eligibility.

All geometry is CARLA internally; persisted poses use ROS map coordinates.
A parking annotation or barrier locates the search, never certifies free space.
"""
import math
import xml.etree.ElementTree as ET
from collections import Counter

import numpy as np


def ros_pose(x, y, z, yaw):
    return dict(x=round(float(x), 6), y=round(float(-y), 6), z=round(float(z), 6),
                yaw=math.atan2(math.sin(-yaw), math.cos(-yaw)))


def slot_polygon(p, length=5.8, width=2.8):
    c, s = math.cos(p['yaw']), math.sin(p['yaw'])
    return [dict(x=p['x']+a*c-b*s, y=p['y']+a*s+b*c, z=p['z'])
            for a,b in ((-length/2,-width/2),(length/2,-width/2),
                        (length/2,width/2),(-length/2,width/2))]


def rectangles_overlap(center, axes, half, other):
    """Separating-axis test for two oriented rectangles (including containment)."""
    oc, oa, oh = other
    delta = np.asarray(oc)-center
    return all(abs(np.dot(delta, axis)) <=
               sum(half[i]*abs(np.dot(axes[i], axis)) for i in (0,1)) +
               sum(oh[i]*abs(np.dot(oa[i], axis)) for i in (0,1))
               for axis in (*axes, *oa))


class ParkingSurvey:
    def __init__(self, world, road_map, carla, dimensions, model_open_barriers=False):
        self.world, self.map, self.carla = world, road_map, carla
        self.length = max(5.8, dimensions['length']+0.9)
        self.width = max(2.8, dimensions['width']+0.9)
        self.height = dimensions['height']
        self.model_open_barriers = model_open_barriers
        self.barriers = [o for o in world.get_environment_objects(carla.CityObjectLabel.Any)
                         if o.name.startswith('SM_ParkingBarrier')]
        self.cache, self.ray_count, self.clearance_ray_count = {}, 0, 0
        self.failures = Counter()
        self.obstacles = []
        # Level geometry includes parked mesh vehicles that get_actors() misses.
        # 0.9.16 separates Car/Truck/etc.; querying only the legacy Vehicles
        # name silently omits collision-enabled parked meshes on that version.
        for label in ('Buildings','Walls','Fences','Poles','Vehicles',
                      'Car','Truck','Bus','Train','Motorcycle','Bicycle',
                      'GuardRail','TrafficSigns','TrafficLight','Static','Dynamic'):
            value = getattr(carla.CityObjectLabel, label, None)
            if value is None:
                continue
            for b in world.get_level_bbs(value):
                if model_open_barriers and any(b.location.distance(o.bounding_box.location)<.1 for o in self.barriers):
                    continue
                yaw = math.radians(b.rotation.yaw)
                axes = (np.array([math.cos(yaw),math.sin(yaw)]),
                        np.array([-math.sin(yaw),math.cos(yaw)]))
                self.obstacles.append((np.array([b.location.x,b.location.y]), axes,
                                       (b.extent.x,b.extent.y), b.location.z-b.extent.z,
                                       b.location.z+b.extent.z, label))
        for actor in world.get_actors():
            if actor.type_id.startswith(('vehicle.', 'walker.')):
                t, b = actor.get_transform(), actor.bounding_box
                center = t.transform(b.location)
                yaw = math.radians(t.rotation.yaw+b.rotation.yaw)
                self.obstacles.append((np.array([center.x,center.y]),
                    (np.array([math.cos(yaw),math.sin(yaw)]),np.array([-math.sin(yaw),math.cos(yaw)])),
                    (b.extent.x,b.extent.y),center.z-b.extent.z,center.z+b.extent.z,'actor'))

    def barrier_hit(self, hit):
        if not self.model_open_barriers or str(hit.label)!='Static':
            return False
        for obj in self.barriers:
            b=obj.bounding_box;dx=hit.location.x-b.location.x;dy=hit.location.y-b.location.y
            yaw=math.radians(b.rotation.yaw);c,s=math.cos(yaw),math.sin(yaw)
            if (abs(dx*c+dy*s)<=b.extent.x+.03 and abs(-dx*s+dy*c)<=b.extent.y+.03
                    and abs(hit.location.z-b.location.z)<=b.extent.z+.03):
                return True
        return False

    def ground(self, x, y, z):
        key = (round(x,3), round(y,3), round(z,2))
        if key not in self.cache:
            self.ray_count += 1
            hit = self.world.project_point(self.carla.Location(x=x,y=y,z=z+3),
                                          self.carla.Vector3D(0,0,-1),6)
            if hit is not None and self.barrier_hit(hit):
                below = [h for h in self.world.cast_ray(self.carla.Location(x,y,z+3),
                         self.carla.Location(x,y,z-3)) if not self.barrier_hit(h)]
                hit = max(below,key=lambda h:h.location.z) if below else None
            self.cache[key] = None if hit is None else (hit.location.z, str(hit.label))
        return self.cache[key]

    def footprint(self, x, y, z, yaw, lot=False, entry=False, length=None, width=None):
        length, width = length or self.length, width or self.width
        c,s = math.cos(yaw),math.sin(yaw)
        axes = (np.array([c,s]),np.array([-s,c]))
        center = np.array([x,y])
        if self.obstacles:
            if not hasattr(self, '_obstacle_bounds'):
                self._obstacle_bounds = np.array([[o[0][0],o[0][1],math.hypot(*o[2]),o[3],o[4]]
                                                  for o in self.obstacles])
            bounds = self._obstacle_bounds
            radius = bounds[:,2]+math.hypot(length/2,width/2)
            mask = ((abs(bounds[:,0]-x)<=radius) & (abs(bounds[:,1]-y)<=radius) &
                    (bounds[:,4]>z+.2) & (bounds[:,3]<z+self.height+.2))
            nearby = [self.obstacles[i] for i in np.flatnonzero(mask)]
        else:
            nearby = []
        for oc,oa,oh,low,high,label in nearby:
            if rectangles_overlap(center, axes, (length/2,width/2), (oc,oa,oh)):
                self.failures['obstacle_bbox:'+label] += 1
                return None
        labels = {'Roads','RoadLines'}
        if lot: labels.update(('Ground','Terrain'))
        if entry: labels.add('Sidewalks')
        hits = []
        for a in np.linspace(-length/2,length/2,max(3,math.ceil(length)+1)):
            for b in np.linspace(-width/2,width/2,5):
                px,py = x+a*c-b*s,y+a*s+b*c
                hit = self.ground(px,py,z)
                if hit is None or hit[1] not in labels or abs(hit[0]-z) > .22:
                    self.failures['missing_or_unsuitable_ground'] += 1
                    return None
                if not entry and self.map.get_waypoint(self.carla.Location(px,py,hit[0]),
                        project_to_road=False,lane_type=self.carla.LaneType.Driving):
                    self.failures['slot_overlaps_driving_lane'] += 1
                    return None
                hits.append(hit)
        low,high = min(h[0] for h in hits),max(h[0] for h in hits)
        if high-low > (.20 if entry else .10):
            self.failures['uneven_ground'] += 1
            return None
        for height in (.3,.8,1.35):
            for b in np.linspace(-width/2,width/2,5):
                self.clearance_ray_count += 1
                a = self.carla.Location(x-length/2*c-b*s,y-length/2*s+b*c,high+height)
                e = self.carla.Location(x+length/2*c-b*s,y+length/2*s+b*c,high+height)
                if any(not self.barrier_hit(h) for h in self.world.cast_ray(a,e)):
                    self.failures['obstacle_clearance_ray'] += 1
                    return None
        return dict(ground_sample_count=len(hits),min_z=low,max_z=high,
                    semantic_labels=sorted({h[1] for h in hits}),
                    bbox_clearance_verified=True,clearance_heights_m=[.3,.8,1.35])

    def corridor(self, a, b, lot=True):
        dx,dy = b[0]-a[0],b[1]-a[1]
        length = math.hypot(dx,dy)
        yaw = math.atan2(dy,dx)
        hits,previous,steps = [],None,[]
        # Dense cross-sections distinguish a driveway ramp from a curb step.
        for u in np.linspace(0,1,max(2,math.ceil(length/.3)+1)):
            x,y,z = a[0]+u*dx,a[1]+u*dy,a[2]+u*(b[2]-a[2])
            hit = self.ground(x,y,z)
            if hit is None:
                return None
            if previous is not None:
                steps.append(abs(hit[0]-previous))
                if steps[-1] > .18:
                    self.failures['entrance_large_step'] += 1
                    return None
            previous = hit[0]
            hits.append(hit[0])
        for u in np.linspace(0,1,max(2,math.ceil(length/1.5)+1)):
            x,y,z = a[0]+u*dx,a[1]+u*dy,a[2]+u*(b[2]-a[2])
            if not self.footprint(x,y,z,yaw,lot=lot,entry=True,length=1.5):
                return None
        return dict(width_m=self.width,max_ground_height_change_m=max(hits)-min(hits),
                    ground_sample_spacing_m=.3,clearance_verified=not self.model_open_barriers,
                    modeled_clearance_verified=True,collision_model='parking_barriers_open' if self.model_open_barriers else 'current_world',
                    max_sample_step_m=max(steps,default=0),
                    surface_transition_status='curb_review_required' if max(steps,default=0)>.08 else 'smooth_samples')

    def inventory(self):
        sections, seeds = [],[]
        for road in ET.fromstring(self.map.to_opendrive()).findall('road'):
            lane_sections = road.findall('./lanes/laneSection')
            for i,sec in enumerate(lane_sections):
                end = float(lane_sections[i+1].get('s')) if i+1<len(lane_sections) else float(road.get('length'))
                for lane in sec.findall('./*/lane'):
                    if lane.get('type') != 'parking': continue
                    record = dict(road_id=int(road.get('id')),lane_id=int(lane.get('id')),
                                  section_s=float(sec.get('s')),end_s=end)
                    sections.append(record)
                    for s in np.arange(record['section_s']+4,end-3,10):
                        w = self.map.get_waypoint_xodr(record['road_id'],record['lane_id'],float(s))
                        if w and not w.is_junction and w.lane_width>=self.width:
                            seeds.append(w)
        objects = [o for o in self.world.get_environment_objects(self.carla.CityObjectLabel.Any)
                   if o.name.startswith('SM_ParkingBarrier')]
        groups=[]
        for o in sorted(objects,key=lambda o:o.name):
            nearby=[g for g in groups if any(o.transform.location.distance(p.transform.location)<15 for p in g)]
            if nearby:
                merged=[o]+[p for g in nearby for p in g]
                groups=[g for g in groups if g not in nearby]+[merged]
            else: groups.append([o])
        records=[]
        for i,g in enumerate(groups):
            xyz=np.mean([[o.transform.location.x,o.transform.location.y,o.transform.location.z] for o in g],axis=0)
            records.append(dict(id=f'lot_{i+1:02d}',center=ros_pose(*xyz,0),
                                barrier_ids=[o.id for o in g],barrier_names=[o.name for o in g]))
        return sections,seeds,objects,records

    def options(self):
        sections,seeds,objects,clusters = self.inventory()
        options=[]
        driving=self.map.generate_waypoints(3)
        # Survey every cluster, including the branch near x=-55; no hardcoded goal.
        for cluster in clusters:
            p=cluster['center']; origin=np.array([p['x'],-p['y']])
            nearby=sorted((w for w in driving if not w.is_junction),
                          key=lambda w:math.hypot(w.transform.location.x-origin[0],w.transform.location.y-origin[1]))
            lanes={}
            for w in nearby:
                distance=math.hypot(w.transform.location.x-origin[0],w.transform.location.y-origin[1])
                if distance>22: break
                # Only near-side driving lanes: the lot is on the right.
                yaw=math.radians(w.transform.rotation.yaw)
                delta=origin-np.array([w.transform.location.x,w.transform.location.y])
                if np.dot(delta,[-math.sin(yaw),math.cos(yaw)])>0:
                    lanes.setdefault((w.road_id,w.lane_id),w)
            cluster['nearby_driving_lanes']=[dict(road_id=w.road_id,lane_id=w.lane_id,
                distance_m=round(w.transform.location.distance(self.carla.Location(*origin,p['z'])),3))
                for w in lanes.values()]
            failures_before=self.failures.copy()
            for lane in lanes.values():
                yaw=math.radians(lane.transform.rotation.yaw)
                forward=np.array([math.cos(yaw),math.sin(yaw)])
                inward=np.array([-math.sin(yaw),math.cos(yaw)])
                for offset in sorted(np.arange(-15,15.1,.75),key=abs):
                    entrance=origin+offset*forward
                    loc=self.carla.Location(*entrance,lane.transform.location.z)
                    exit_wp=self.map.get_waypoint(loc,lane_type=self.carla.LaneType.Driving)
                    if not exit_wp or exit_wp.is_junction or abs((exit_wp.transform.rotation.yaw-lane.transform.rotation.yaw+180)%360-180)>20:
                        continue
                    road=exit_wp.transform.location
                    hit=self.ground(*entrance,road.z)
                    if hit is None or abs(hit[0]-road.z)>.22: continue
                    entry=(float(entrance[0]),float(entrance[1]),hit[0])
                    corridor=self.corridor((road.x,road.y,road.z),entry)
                    if not corridor: continue
                    for depth in (7,11,15):
                        for shift in (0,-3.2,3.2):
                            center=entrance+depth*inward+shift*forward
                            goal_yaw=math.atan2(inward[1],inward[0])
                            g=self.ground(*center,hit[0])
                            if g is None: continue
                            clear=self.footprint(*center,g[0],goal_yaw,lot=True)
                            if not clear: continue
                            entry_path=self.corridor(entry,(*center,g[0]))
                            if not entry_path: continue
                            for back in (12,18):
                                for approach in exit_wp.previous(back):
                                    if approach.is_junction: continue
                                    option=self.make_option(approach,exit_wp,entry,(*center,g[0]),goal_yaw,clear,
                                        'barrier_lot',cluster['id'],back,corridor,entry_path)
                                    options.append(option)
            cluster['verified_option_count']=sum(o[1]['lot_id']==cluster['id'] for o in options)
            cluster['rejected_probe_counts']=dict(self.failures-failures_before)
            print(f"Parking {cluster['id']}: {cluster['verified_option_count']} options; {dict(self.failures-failures_before)}",flush=True)
        # OpenDRIVE bays remain useful evidence and alternatives, independently
        # of whether the barrier lots have closed gates or obstructed entrances.
        for slot in seeds:
            t=slot.transform; p=t.location;yaw=math.radians(t.rotation.yaw)
            clear=self.footprint(p.x,p.y,p.z,yaw)
            if not clear: continue
            road=self.map.get_waypoint(p,lane_type=self.carla.LaneType.Driving)
            if road is None or road.is_junction: continue
            if abs((road.transform.rotation.yaw-t.rotation.yaw+180)%360-180)>15: continue
            f=road.transform.get_forward_vector()
            entrance=(p.x-5*f.x,p.y-5*f.y,p.z)
            entrance_wp=self.map.get_waypoint(self.carla.Location(*entrance))
            rp=entrance_wp.transform.location
            corridor=self.corridor((rp.x,rp.y,rp.z),entrance,lot=False)
            if not corridor: continue
            for approach in entrance_wp.previous(12):
                if not approach.is_junction:
                    options.append(self.make_option(approach,entrance_wp,entrance,(p.x,p.y,p.z),yaw,clear,
                        'annotated_parking_lane',f'parking_lane_{slot.road_id}_{slot.lane_id}',12,corridor,{}))
        return options,dict(parking_lane_sections=sections,parking_barrier_clusters=clusters,
            environment_parking_objects=[dict(id=o.id,name=o.name,
                pose=ros_pose(o.transform.location.x,o.transform.location.y,o.transform.location.z,
                              math.radians(o.transform.rotation.yaw))) for o in objects],
            parking_search_rejections=dict(self.failures),parking_option_count=len(options))

    def make_option(self,approach,exit_wp,entry,goal,yaw,clear,kind,lot_id,back,corridor,entry_path):
        a=approach.transform; sides=[]
        for sign in (-1,1):
            x,y=goal[0]-sign*3.2*math.sin(yaw),goal[1]+sign*3.2*math.cos(yaw)
            if self.footprint(x,y,goal[2],yaw,lot=kind=='barrier_lot'):
                sides.append(ros_pose(x,y,goal[2],yaw))
        approach_pose=ros_pose(a.location.x,a.location.y,a.location.z,math.radians(a.rotation.yaw))
        gp=ros_pose(*goal,yaw)
        parking=dict(kind=kind,lot_id=lot_id,approach_pose=approach_pose,
            entrance_pose=ros_pose(*entry,yaw),goal_pose=gp,
            approach_lane=dict(road_id=approach.road_id,lane_id=approach.lane_id,lane_type=str(approach.lane_type)),
            entrance_road_pose=ros_pose(exit_wp.transform.location.x,exit_wp.transform.location.y,
                                      exit_wp.transform.location.z,math.radians(exit_wp.transform.rotation.yaw)),
            approach_to_entrance_road_distance_m=back,
            parking_lot_distance_m=round(math.dist((a.location.x,a.location.y,a.location.z),entry),3),
            entrance_to_slot_distance_m=round(math.dist(entry,goal),3),
            clearance=clear,slot_dimensions_m=dict(length=self.length,width=self.width),
            slot_boundary=slot_polygon(gp,self.length,self.width),
            adjacent_stationary_vehicle_poses=sides,both_sides_available=len(sides)==2,
            road_to_entrance_corridor=corridor,entrance_to_slot_corridor=entry_path,
            entry_surface_verified=True,vehicle_maneuver_verified=False,
            entrance_status='requires_barrier_open' if kind=='barrier_lot' and self.model_open_barriers else 'clearance_checked',
            required_barrier_ids=[o.id for o in self.barriers if math.hypot(o.transform.location.x-entry[0],o.transform.location.y-entry[1])<18]
                if kind=='barrier_lot' and self.model_open_barriers else [],
            world_modified=False,
            goal_status='live slot samples checked; conditional entry model' if self.model_open_barriers and kind=='barrier_lot'
                else 'live free-space samples and obstacle checks passed; visual/maneuver review pending')
        return approach,parking
