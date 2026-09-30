"""Deterministic NPC paths and physics control; never controls ego_vehicle."""
import math
from bisect import bisect_left
import numpy as np
from project_support.traffic_signal_mapping import project


def restored_zero_sample(stopped, current, ego_s):
    """Find an ahead-of-ego road location changed from zero to moving velocity.

    Do not extrapolate a cropped trajectory or use its cached behind-ego tail.
    Autoware may retain 0.25 m/s in that history even after actual resumption.
    """
    zeros = sorted(s for s, v in stopped if abs(v) < .01)
    for s, v in current:
        if not ego_s <= s <= ego_s+4. or v <= .3:
            continue
        index = bisect_left(zeros, s)
        neighbors = zeros[max(0, index-1):index+1]
        if neighbors and min(abs(old-s) for old in neighbors) < .15:
            return s, v
    return None


class ReferenceProjection:
    """Batch the validation-only trajectory projection, keeping ROS callbacks light."""
    def __init__(self, path):
        xy = np.array([[p['x'], p['y']] for p in path])
        self.origins = xy[:-1]
        self.delta = xy[1:]-xy[:-1]
        self.lengths = np.linalg.norm(self.delta, axis=1)
        self.offsets = np.r_[0., np.cumsum(self.lengths)[:-1]]

    def distances(self, points):
        q = np.array(points)[:, None, :]-self.origins[None, :, :]
        u = np.clip(np.sum(q*self.delta, axis=2)/self.lengths**2, 0., 1.)
        residual = q-u[:, :, None]*self.delta
        indices = np.argmin(np.sum(residual**2, axis=2), axis=1)
        return self.offsets[indices]+u[np.arange(len(points)), indices]*self.lengths[indices]


def pose_at(path, distance):
    """Interpolate by measured polyline length, including wrapped headings."""
    travelled = 0.0
    for a, b in zip(path, path[1:]):
        length = math.hypot(b['x']-a['x'], b['y']-a['y'])
        if travelled+length >= distance:
            u = max(0., min(1., (distance-travelled)/length))
            p = {k: a[k]+u*(b[k]-a[k]) for k in ('x', 'y', 'z')}
            p['yaw'] = a['yaw']+u*math.atan2(math.sin(b['yaw']-a['yaw']), math.cos(b['yaw']-a['yaw']))
            return p
        travelled += length
    return {k: path[-1][k] for k in ('x', 'y', 'z', 'yaw')}


def actor_pose(actor):
    p = actor.get_transform()
    return dict(x=p.location.x, y=-p.location.y, z=p.location.z, yaw=-math.radians(p.rotation.yaw))


def speed(actor):
    v = actor.get_velocity()
    return math.hypot(v.x, v.y)


def drive_npc(actor, path, target_speed, carla):
    if actor.attributes.get('role_name') == 'ego_vehicle':
        raise ValueError('NPC controller cannot own ego')
    p = actor_pose(actor)
    # Pure pursuit from rear axle, normalized by measured MKZ wheel steering range.
    rear = dict(x=p['x']-1.38863*math.cos(p['yaw']), y=p['y']-1.38863*math.sin(p['yaw']))
    hit = project(rear, path)
    goal = pose_at(path, hit['s_m']+4.0)
    dx, dy = goal['x']-rear['x'], goal['y']-rear['y']
    lateral = -math.sin(p['yaw'])*dx+math.cos(p['yaw'])*dy
    angle = math.atan2(2*2.86047*lateral, max(dx*dx+dy*dy, .1))
    steer = max(-.65, min(.65, -angle/math.radians(70)))
    current = speed(actor)
    error = target_speed-current
    throttle = min(.6, max(0., .35+.6*error)) if target_speed > .05 else 0.
    brake = min(.65, max(0., -.5*error)) if target_speed > .05 else 1.
    actor.apply_control(carla.VehicleControl(throttle=throttle, brake=brake, steer=steer,
        hand_brake=target_speed <= .05 and current < .05))


def bumper_gap(ego, lead, path):
    front = max(project(dict(x=v.x, y=-v.y), path)['s_m']
                for v in ego.bounding_box.get_world_vertices(ego.get_transform()))
    rear = min(project(dict(x=v.x, y=-v.y), path)['s_m']
               for v in lead.bounding_box.get_world_vertices(lead.get_transform()))
    return rear-front
