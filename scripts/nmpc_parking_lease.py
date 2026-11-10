"""Steady-clock publisher isolates the parking lease from solver/RPC delays."""

import threading
import time

from nmpc_parking_log import ParkingEvidence
from project_support.nmpc.parking_gate import ParkingEnvelope, ParkingLeaseGate


class LeasePublisher:
    """Use the runner's single publisher; never write CARLA or change ownership."""

    def __init__(self, owner, folder):
        self.owner = owner
        self.gate = ParkingLeaseGate()
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.state = None
        self.context = None
        self.fault = None
        self.pending_input = None
        self.applied_input = None
        self.applied_context = None
        self.log = ParkingEvidence(folder, 'parking_publications.csv')
        self.thread = threading.Thread(target=self.run, name='parking_command_lease', daemon=True)
        self.thread.start()

    def observe(self, *, segment_id, phase, reference_id, actual_gear, speed, wall):
        road = self.owner.node.count_publishers('/project/nmpc/active/control_cmd')
        parking = self.owner.node.get_publishers_info_by_topic('/carla/parking/control')
        exclusive = (
            road == 0 and len(parking) == 1 and parking[0].node_name == self.owner.node.get_name()
        )
        with self.lock:
            if self.fault:
                raise RuntimeError('PARKING_GATE_' + self.fault)
            self.context = (segment_id, actual_gear, phase, reference_id)
            self.gate.invalidate(self.context)
            self.state = {
                'actual_gear': actual_gear,
                'speed': speed,
                'state_wall': wall,
                'owned': self.owner.owned,
                'exclusive': exclusive,
            }
            self.graph = (road, len(parking))

    def send(self, command, *, created_wall=None, nmpc_input=None):
        with self.lock:
            if self.fault:
                raise RuntimeError('PARKING_GATE_' + self.fault)
            if self.state is None:
                raise RuntimeError('Parking lease has no measured state')
            sid, gear, phase, reference = self.context
            self.gate.offer(
                ParkingEnvelope(
                    tuple(command),
                    sid,
                    gear,
                    phase,
                    reference,
                    time.monotonic() if created_wall is None else created_wall,
                    self.state['state_wall'],
                )
            )
            self.pending_input = nmpc_input

    def previous_input(self):
        """Return the last actually published common input in this same context."""
        with self.lock:
            if self.applied_context == self.context and not self.fault:
                return self.applied_input
            return None

    def run(self):
        while not self.stop_event.wait(0.025):
            with self.lock:
                if self.state is None:
                    continue
                if self.log.error:
                    self.gate.fault = 'EVIDENCE_WRITE_FAILED'
                now = time.monotonic()
                command, status = self.gate.output(now, **self.state)
                self.fault = self.gate.fault
                e = self.gate.envelope
                sid, gear, phase, reference = self.context
                row = {
                    'wall_time': now,
                    'segment_id': sid,
                    'expected_gear': gear,
                    'phase': phase,
                    'reference_id': reference,
                    'actual_gear': self.state['actual_gear'],
                    'speed': self.state['speed'],
                    'command_age': now - e.created_wall if e else '',
                    'state_age': now - self.state['state_wall'],
                    'status': status,
                    'throttle': command[0],
                    'brake': command[1],
                    'steer': command[2],
                    'requested_gear': command[3],
                    'road_publishers': self.graph[0],
                    'parking_publishers': self.graph[1],
                }
                self.owner.pub.publish(self.owner.Command(data=[float(v) for v in command]))
                self.applied_context = self.context
                self.applied_input = (
                    self.pending_input if status == 'APPLIED' and phase == 'FOLLOW' else None
                )
            # Filesystem/journal stalls must never block state updates or the
            # command gate. The evidence worker holds no controller lock.
            try:
                self.log.record(row=row)
            except RuntimeError:
                with self.lock:
                    self.gate.fault = self.fault = 'EVIDENCE_WRITE_FAILED'

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=2.0)
        if self.thread.is_alive():
            raise RuntimeError('Parking lease publisher did not stop')
        if self.state:
            gear = -1.0 if self.state['actual_gear'] < 0 else 1.0
            self.owner.pub.publish(self.owner.Command(data=[0.0, 1.0, 0.0, gear]))
        self.log.close()
