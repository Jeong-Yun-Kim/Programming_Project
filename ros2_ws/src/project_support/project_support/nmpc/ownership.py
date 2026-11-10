"""Stopped ownership handshake with the independently running road command router."""
import time
import threading
import math
from pathlib import Path

import yaml

from .road_control import AUTO_TOPIC, HEARTBEAT_TOPIC, NMPC_TOPIC

GATE = '/vehicle_cmd_gate'


class RoadOwnership:
    def __init__(self, node, directory, spin):
        self.node, self.directory, self.spin = node, Path(directory), spin
        self.report = dict(mode='nmpc_active', events=[], conflict_count=0, restored=False)
        self.lock = threading.RLock()

    def event(self, action, **details):
        with self.lock:
            self.report['events'].append(dict(action=action, wall_time=time.time(),
                sim_time=self.node.get_clock().now().nanoseconds * 1e-9, **details))
            self.save()

    def save(self):
        (self.directory / 'controller_ownership.yaml').write_text(yaml.safe_dump(self.report, sort_keys=False))

    def call(self, kind, service, request):
        client = self.node.create_client(kind, service)
        try:
            if not client.wait_for_service(timeout_sec=5):
                raise RuntimeError('Service unavailable: ' + service)
            future = client.call_async(request)
            deadline = time.monotonic() + 10
            while not future.done() and time.monotonic() < deadline:
                self.spin(.02)
            if not future.done():
                raise RuntimeError('Service timeout: ' + service)
            return future.result()
        finally:
            self.node.destroy_client(client)

    def stopped(self):
        n = self.node
        s = n.inputs.get('state')
        if (not s or s.get('invalid') or not math.isfinite(s['value'][3])
                or time.monotonic() - s['receipt'] > .5 or abs(s['value'][3]) >= .05
                or n.engaged or time.monotonic() - n.engage_receipt > .5
                or n.phase in ('PARKING', 'WAIT_STOP')):
            raise RuntimeError('Ownership change requires fresh stopped, disengaged, non-parking ego')

    def endpoints(self):
        return {topic: [dict(node=p.node_namespace.rstrip('/') + '/' + p.node_name,
                            message_type=p.topic_type, gid=list(p.endpoint_gid), qos=str(p.qos_profile))
                       for p in self.node.get_publishers_info_by_topic(topic)]
                for topic in (AUTO_TOPIC, HEARTBEAT_TOPIC, NMPC_TOPIC,
                              '/control/command/control_cmd', '/control/command/actuation_cmd',
                              '/project/nmpc/stock/control_cmd')}

    def prepare(self):
        from rcl_interfaces.srv import GetParameters, SetParametersAtomically
        from rclpy.parameter import Parameter, parameter_value_to_python
        from std_srvs.srv import Trigger
        self.stopped()
        endpoints = self.endpoints()
        self.event('BEFORE', endpoints=endpoints)
        for topic in (AUTO_TOPIC, HEARTBEAT_TOPIC):
            if [p['node'] for p in endpoints[topic]] != ['/nmpc_road_gate']:
                raise RuntimeError('Requires static NMPC-ready stack; no component hot unload is supported')
        if [p['node'] for p in endpoints['/project/nmpc/stock/control_cmd']] != ['/trajectory_follower']:
            raise RuntimeError('Stock observation source mismatch')
        self.call(Trigger, GATE + '/service/external_emergency_stop', Trigger.Request())
        values = dict(check_external_emergency_heartbeat=True, external_emergency_stop_heartbeat_timeout=.3)
        reply = self.call(SetParametersAtomically, GATE + '/set_parameters_atomically',
            SetParametersAtomically.Request(parameters=[Parameter(k, value=v).to_parameter_msg() for k,v in values.items()]))
        if not reply.result.successful:
            raise RuntimeError(reply.result.reason)
        observed = self.call(GetParameters, GATE + '/get_parameters', GetParameters.Request(names=list(values))).values
        if [parameter_value_to_python(v) for v in observed] != list(values.values()):
            raise RuntimeError('Independent watchdog readback failed')
        self.event('WATCHDOG_VERIFIED', parameters=values)

    def select(self, active):
        from std_srvs.srv import SetBool
        self.stopped()
        reply = self.call(SetBool, '/project/nmpc/road_owner/select', SetBool.Request(data=active))
        if not reply.success:
            raise RuntimeError(reply.message)
        self.event('SELECTED', owner='NMPC' if active else 'Stock', acknowledgement=reply.message)

    def clear_stop(self):
        from std_srvs.srv import Trigger
        self.stopped()
        reply = self.call(Trigger, GATE + '/service/clear_external_emergency_stop', Trigger.Request())
        if not reply.success:
            raise RuntimeError('Cannot clear gate stop: ' + reply.message)

    def restore(self):
        self.stopped()
        if self.node.count_publishers(NMPC_TOPIC):
            raise RuntimeError('Destroy NMPC command publisher before selecting Stock')
        self.select(False)
        self.spin(.4)
        self.clear_stop()
        self.report['restored'] = True
        self.event('RESTORED', endpoints=self.endpoints())
