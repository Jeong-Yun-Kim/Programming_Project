"""Independent exclusive road-command relay and lease supervisor, no optimization."""
import json
import math
import os
import time

from autoware_adapi_v1_msgs.msg import ManualOperatorHeartbeat
from autoware_control_msgs.msg import Control
from autoware_vehicle_msgs.msg import Engage
from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .nmpc.road_control import AUTO_TOPIC, HEARTBEAT_TOPIC, NMPC_TOPIC


class RoadCommandGate(Node):
    def __init__(self):
        super().__init__('nmpc_road_gate', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.active = False
        self.failed = None
        self.last_rejection = None
        self.owner_epoch = 0
        self.engaged = False
        self.engaged_since = -math.inf
        self.phase = 'WAIT_START'
        self.parked = False
        self.state_time = self.engage_time = self.command_time = -math.inf
        self.speed = math.inf
        self.forwarded = {'Stock': 0, 'NMPC': 0}
        self.pub = self.create_publisher(Control, AUTO_TOPIC, 1)
        self.hb = self.create_publisher(ManualOperatorHeartbeat, HEARTBEAT_TOPIC, 1)
        self.status = self.create_publisher(String, '/project/nmpc/road_owner/status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        event = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Control, '/project/nmpc/stock/control_cmd', lambda m:self.command(m, False), 1)
        self.create_subscription(Control, NMPC_TOPIC, lambda m:self.command(m, True), 1)
        self.create_subscription(Odometry, '/localization/kinematic_state', self.state, 1)
        self.create_subscription(Engage, '/api/autoware/get/engage', self.engage, event)
        self.create_subscription(String, '/parking/status', self.parking, event)
        self.create_service(SetBool, '/project/nmpc/road_owner/select', self.select)
        self.stop_client = self.create_client(Trigger, '/vehicle_cmd_gate/service/external_emergency_stop')
        self.timer = self.create_timer(.05, self.watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def state(self, m):
        self.speed, self.state_time = m.twist.twist.linear.x, time.monotonic()

    def engage(self, m):
        if m.engage and not self.engaged:
            self.engaged_since = time.monotonic()
        self.engaged, self.engage_time = m.engage, time.monotonic()

    def parking(self, m):
        self.phase = m.data
        if m.data in ('WAIT_STOP', 'PARKING', 'PARKED', 'PARKING_FAILED'):
            self.parked = True
        elif m.data == 'ROAD_DRIVING' and not self.engaged:
            self.parked = False

    def stopped(self):
        return (not self.engaged and abs(self.speed) < .05
                and time.monotonic() - self.state_time < .5
                and time.monotonic() - self.engage_time < .5)

    def select(self, req, res):
        if not self.stopped() or self.phase in ('PARKING', 'WAIT_STOP'):
            res.success, res.message = False, 'Fresh stopped/disengaged non-parking state required'
            return res
        self.active, self.failed, self.command_time = req.data, None, -math.inf
        self.last_rejection = None
        self.owner_epoch += 1
        self.parked = False
        res.success, res.message = True, 'NMPC' if self.active else 'Stock'
        return res

    def abort(self, reason, *, command=None, source=None, age=None):
        if self.failed:
            return
        self.failed = reason
        self.stop_client.call_async(Trigger.Request())
        if command is not None:
            # Evidence only: the stop is already latched/requested above.
            # Control has no wire lease ID; this key correlates owner selection
            # and the exact command stamp, without changing lease decisions.
            from rosidl_runtime_py.convert import message_to_ordereddict
            wall = time.monotonic()
            self.last_rejection = {
                'reason': reason,
                'event_ros_time_s': self.get_clock().now().nanoseconds * 1e-9,
                'event_wall_time_s': time.time(), 'event_monotonic_s': wall,
                'vehicle_speed_mps': self.speed,
                'state_receipt_age_s': wall - self.state_time,
                'controller_owner': 'NMPC' if self.active else 'Stock',
                'command_source': source,
                'command_stamp': {'sec': command.stamp.sec, 'nanosec': command.stamp.nanosec},
                'command_age_s': age,
                'lease_id': f'{os.getpid()}:{self.owner_epoch}:'
                            f'{command.stamp.sec}.{command.stamp.nanosec:09d}',
                'lease_id_semantics': 'diagnostic owner-epoch/stamp key; no wire lease ID',
                'phase': self.phase, 'engaged': self.engaged,
                'release_acquire_state': {
                    'owner_epoch': self.owner_epoch, 'parking_phase_latched': self.parked,
                    'road_publishers': self.count_publishers(NMPC_TOPIC),
                    'parking_publishers': self.count_publishers('/carla/parking/control'),
                },
                'command': message_to_ordereddict(command),
            }
        self.get_logger().error('Road owner stop: ' + reason)

    def command(self, msg, active):
        if active != self.active or self.failed or self.parked:
            return
        if time.monotonic() - self.state_time > .5 or not math.isfinite(self.speed):
            self.abort('STALE_STATE')
            return
        if active:
            stamp = msg.stamp.sec + msg.stamp.nanosec * 1e-9
            age = self.get_clock().now().nanoseconds * 1e-9 - stamp
            values = [msg.longitudinal.velocity, msg.longitudinal.acceleration,
                      msg.lateral.steering_tire_angle]
            if not all(math.isfinite(v) for v in values) or not -.1 <= age <= .15:
                self.abort('INVALID_NMPC_COMMAND', command=msg, source=NMPC_TOPIC, age=age)
                return
            if self.engaged and self.phase != 'ROAD_DRIVING':
                self.abort('ROAD_INACTIVE', command=msg, source=NMPC_TOPIC, age=age)
                return
            if not self.engaged and (not self.stopped() or abs(values[0]) > 1e-4 or abs(values[1]) > 1e-4):
                self.abort('NONSTATIONARY_SETUP_COMMAND', command=msg, source=NMPC_TOPIC, age=age)
                return
        self.pub.publish(msg)
        self.command_time = time.monotonic()
        self.forwarded['NMPC' if active else 'Stock'] += 1

    def watchdog(self):
        wall = time.monotonic()
        if self.engaged and not self.parked:
            if wall - self.engage_time > .5 or wall - self.state_time > .5:
                self.abort('STALE_STATE_OR_ENGAGE')
            elif wall - max(self.command_time, self.engaged_since) > .25:
                self.abort('COMMAND_LEASE_EXPIRED')
        safe = self.stopped() or (self.engaged and (wall - self.command_time < .25
                                  or (abs(self.speed) < .05 and wall - self.engaged_since < .25))
                                  and wall - self.state_time < .5 and wall - self.engage_time < .5)
        if safe and not self.failed and not self.parked:
            msg = ManualOperatorHeartbeat(stamp=self.get_clock().now().to_msg(), ready=True)
            self.hb.publish(msg)
        self.status.publish(String(data=json.dumps({
            'owner': 'NMPC' if self.active else 'Stock',
            'engaged': self.engaged, 'phase': self.phase, 'failed': self.failed,
            'forwarded': self.forwarded, 'last_rejection': self.last_rejection,
            'owner_epoch': self.owner_epoch, 'pid': os.getpid(),
        })))


def main(args=None):
    rclpy.init(args=args)
    node = RoadCommandGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
