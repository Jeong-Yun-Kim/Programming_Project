"""Low-speed parking follower and measured standstill/gear supervisor."""
import math

import numpy as np

from project_support.hybrid_astar_parking import split_directions, wrap


class ParkingFollower:
    def __init__(self, path, vehicle, max_wheel_angle):
        self.segments = split_directions(path)
        if not self.segments:
            raise ValueError('Parking path has no motion segment')
        self.vehicle, self.max_wheel_angle = vehicle, max_wheel_angle
        self.segment = self.index = 0
        self.phase = 'BRAKE'
        self.stopped_since = self.goal_since = None
        self.last_direction = None
        self.gear_changes = []
        self.goal = path[-1]
        self.done = False
        self.last_steer = 0.

    def command(self, pose, speed, actual_gear, t):
        """Return throttle, brake, CARLA normalized steer, signed gear.

        BRAKE -> SHIFT -> FOLLOW requires a stable <0.08 m/s stop, a
        brake-held gear request, and feedback of the selected actual gear.
        """
        path = self.segments[self.segment]
        direction = int(path[-1][3])
        if self.last_direction is None and actual_gear in (-1, 1):
            self.last_direction = actual_gear
        command = [0., 1., self.last_steer, direction]
        distance = math.hypot(pose[0]-self.goal[0], pose[1]-self.goal[1])
        yaw_error = abs(wrap(pose[2]-self.goal[2]))
        if self.segment == len(self.segments)-1 and distance <= .20 and yaw_error <= math.radians(4):
            self.phase = 'PARKED_HOLD'
        if self.phase == 'PARKED_HOLD':
            if distance > .30 or yaw_error > math.radians(5):
                raise RuntimeError('Vehicle drifted outside parking tolerance while stopping')
            self.goal_since = (t if self.goal_since is None else self.goal_since) if speed <= .05 else None
            self.done = self.goal_since is not None and t-self.goal_since >= 1.
            return command
        if self.phase == 'BRAKE':
            command[3] = self.last_direction if self.last_direction is not None else (1 if actual_gear >= 0 else -1)
            self.stopped_since = (t if self.stopped_since is None else self.stopped_since) if speed < .08 else None
            if self.stopped_since is not None and t-self.stopped_since >= .3:
                self.phase = 'SHIFT'
                self.stopped_since = None
            return command
        if self.phase == 'SHIFT':
            if speed >= .08:
                self.phase = 'BRAKE'
                return [0., 1., self.last_steer, 1 if actual_gear >= 0 else -1]
            if actual_gear == direction:
                self.stopped_since = t if self.stopped_since is None else self.stopped_since
                if t-self.stopped_since >= .2:
                    if self.last_direction is not None and self.last_direction != direction:
                        self.gear_changes.append(dict(time_s=t, from_gear=self.last_direction,
                                                      to_gear=direction, speed_mps=speed))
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
        error = desired-speed
        throttle = max(0., min(.30, .20+.55*error))
        brake = min(.65, max(0., -error*.9))
        if brake > .03:
            throttle = 0.
        if speed > (1.2 if direction > 0 else .8):
            throttle, brake = 0., .6
        return [throttle, brake, self.last_steer, direction]
