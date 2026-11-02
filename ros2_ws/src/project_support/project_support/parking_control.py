"""Low-speed parking follower and measured standstill/gear supervisor."""
import math

import numpy as np

from project_support.hybrid_astar_parking import split_directions, wrap
from project_support.parking_speed import ParkingSpeedProfile


def motion_evidence(rows):
    """Measure physical signed travel, independently of requested gear labels."""
    distances = {1: 0., -1: 0.}
    segments = {}
    changes = []
    for a, b in zip(rows, rows[1:]):
        if b['actual_gear'] != a['actual_gear']:
            changes.append(dict(time_s=b['time_s'], from_gear=a['actual_gear'],
                to_gear=b['actual_gear'], speed_mps=b['speed_mps'],
                previous_speed_mps=a['speed_mps'], previous_brake=a['brake']))
        yaw = a['yaw']+wrap(b['yaw']-a['yaw'])/2
        signed_travel = (b['x']-a['x'])*math.cos(yaw)+(b['y']-a['y'])*math.sin(yaw)
        direction = 1 if signed_travel > 0 else -1
        if (a['actual_gear'] == b['actual_gear'] == direction
                and a['phase'] == 'FOLLOW' and a['segment'] == b['segment']):
            distances[direction] += abs(signed_travel)
            segments[a['segment']] = segments.get(a['segment'], 0.)+abs(signed_travel)
    return dict(forward_distance_m=distances[1], reverse_distance_m=distances[-1],
        actual_reverse_movement_observed=distances[-1] > .5,
        segment_motion_distance_m=segments, actual_gear_transitions=changes)


class ParkingFollower:
    def __init__(self, path, vehicle, max_wheel_angle, profile=None):
        self.profile = profile or ParkingSpeedProfile()
        self.last_command_time = None
        self.segments = split_directions(path)
        if not self.segments:
            raise ValueError('Parking path has no motion segment')
        self.vehicle, self.max_wheel_angle = vehicle, max_wheel_angle
        self.segment = self.index = 0
        self.phase = 'BRAKE'
        self.stopped_since = self.goal_since = None
        self.shift_since = None
        self.gear_requests = []
        self.last_direction = None
        self.gear_changes = []
        self.goal = path[-1]
        self.done = False
        self.last_steer = 0.
        self.target_signed_speed_mps = 0.

    def command(self, pose, speed, actual_gear, t, *, collisions=0, footprint_valid=True):
        """Return throttle, brake, CARLA normalized steer, signed gear.

        BRAKE -> SHIFT -> FOLLOW requires a stable <0.08 m/s stop, a
        brake-held gear request, and feedback of the selected actual gear.
        """
        previous_target = abs(self.target_signed_speed_mps)
        dt = (max(0., min(.1, t-self.last_command_time))
              if self.last_command_time is not None else 0.)
        self.last_command_time = t
        self.target_signed_speed_mps = 0.
        if collisions or not footprint_valid:
            self.done = False
            raise RuntimeError('Parking collision or invalid vehicle footprint')
        if speed < 0 or not all(math.isfinite(v) for v in [*pose[:3], speed, t]):
            raise ValueError('Finite pose/time and nonnegative measured speed required')
        path = self.segments[self.segment]
        direction = int(path[-1][3])
        if self.last_direction is None and actual_gear in (-1, 1):
            self.last_direction = actual_gear
        command = [0., 1., self.last_steer, direction]
        distance = math.hypot(pose[0]-self.goal[0], pose[1]-self.goal[1])
        yaw_error = abs(wrap(pose[2]-self.goal[2]))
        near_goal = distance <= .20 and yaw_error <= math.radians(4)
        # Even at the goal, brake in the actual/previous gear until the normal
        # stop supervisor has confirmed the required gear.
        if (self.phase == 'FOLLOW' and actual_gear == direction
                and self.segment == len(self.segments)-1 and near_goal):
            self.phase = 'PARKED_HOLD'
        if self.phase == 'PARKED_HOLD':
            if actual_gear != direction:
                raise RuntimeError('Gear feedback changed while holding parking goal')
            if distance > .30 or yaw_error > math.radians(5):
                raise RuntimeError('Vehicle drifted outside parking tolerance while stopping')
            self.goal_since = (t if self.goal_since is None else self.goal_since) if speed <= .05 and near_goal else None
            self.done = self.goal_since is not None and t-self.goal_since >= 1.
            return command
        if self.phase == 'BRAKE':
            # Feedback may already have changed during an interrupted SHIFT.
            # Never request the previous gear again while the vehicle moves.
            command[3] = actual_gear if actual_gear in (-1, 1) else (
                self.last_direction if self.last_direction is not None else 1)
            self.stopped_since = (t if self.stopped_since is None else self.stopped_since) if speed < .08 else None
            if self.stopped_since is not None and t-self.stopped_since >= .3:
                self.phase = 'SHIFT'
                self.stopped_since = None
                self.shift_since = None
            return command
        if self.phase == 'SHIFT':
            if speed >= .08:
                self.phase = 'BRAKE'
                self.stopped_since = self.shift_since = None
                return [0., 1., self.last_steer, 1 if actual_gear >= 0 else -1]
            if self.shift_since is None:
                self.shift_since = t
                self.gear_requests.append(dict(time_s=t, from_gear=actual_gear,
                    to_gear=direction, speed_mps=speed, segment=self.segment))
            if t-self.shift_since > 3.:
                raise RuntimeError('Parking gear feedback confirmation timed out')
            if actual_gear == direction:
                self.stopped_since = t if self.stopped_since is None else self.stopped_since
                if t-self.stopped_since >= .2:
                    if self.last_direction is not None and self.last_direction != direction:
                        self.gear_changes.append(dict(time_s=t, from_gear=self.last_direction,
                            to_gear=direction, speed_mps=speed, segment=self.segment,
                            request_time_s=self.shift_since, confirmed_hold_s=t-self.stopped_since))
                    self.last_direction = direction
                    self.phase = 'FOLLOW'
            else:
                self.stopped_since = None
            return command
        if actual_gear != direction:
            raise RuntimeError('Gear feedback changed while following parking segment')
        v = self.vehicle
        xy = np.array(pose[:2])-v.rear_offset*np.array([math.cos(pose[2]), math.sin(pose[2])])
        origins = np.asarray(path)
        axles = origins[:, :2]-v.rear_offset*np.column_stack((np.cos(origins[:, 2]), np.sin(origins[:, 2])))
        # Search locally and monotonically so nearby reverse segments cannot steal progress.
        last = min(len(path), self.index+45)
        self.index += int(np.argmin(np.linalg.norm(axles[self.index:last]-xy, axis=1)))
        nearest_error = float(np.linalg.norm(axles[self.index]-xy))
        if nearest_error > 1.5:
            raise RuntimeError(f'Parking path deviation {nearest_error:.2f} m')
        end_distance = math.hypot(pose[0]-path[-1][0], pose[1]-path[-1][1])
        if self.segment < len(self.segments)-1 and end_distance < .17:
            self.segment += 1
            self.index = 0
            self.phase = 'BRAKE'
            self.stopped_since = None
            return command
        lookahead = .9 if end_distance < 3.0 else 1.3
        target = self.index
        while target < len(path)-1 and np.linalg.norm(axles[target]-xy) < lookahead:
            target += 1
        delta = axles[target]-xy
        ld = max(float(np.linalg.norm(delta)), .3)
        # alpha is measured in the vehicle frame; the curvature expression
        # handles reverse because both velocity and target direction reverse.
        lateral = -math.sin(pose[2])*delta[0]+math.cos(pose[2])*delta[1]
        steering = math.atan2(2*v.wheelbase*lateral, ld*ld)
        # Leave steering reserve beyond the planner's curvature limit. CARLA's
        # Ackermann/tyre response needs feedback correction during the turn.
        feedback_limit = min(.90, self.max_wheel_angle*.85)
        steer = -max(-feedback_limit, min(feedback_limit, steering))/self.max_wheel_angle
        self.last_steer = float(max(-.85, min(.85, steer)))
        desired = min(.85 if direction > 0 else .55,
                      max(.12, .6*max(0., end_distance-.12)))
        if self.profile.distance_based:
            # The existing .12 m stopping allowance is retained. The reference
            # terminates at the exact pose; physical completion remains supervised.
            desired = self.profile.approach_speed(
                max(0., end_distance-.12), direction, self.segment == len(self.segments)-1)
            desired = min(previous_target+self.profile.acceleration*dt,
                          max(previous_target-self.profile.deceleration*dt, desired))
        self.target_signed_speed_mps = direction*desired
        error = desired-speed
        throttle = max(0., min(.30, .20+.55*error))
        brake = min(.65, max(0., -error*.9))
        if brake > .03:
            throttle = 0.
        overspeed = ((self.profile.forward if direction > 0 else self.profile.reverse)+.2
                     if self.profile.distance_based else (1.2 if direction > 0 else .8))
        if speed > overspeed:
            throttle, brake = 0., .6
        return [throttle, brake, self.last_steer, direction]
