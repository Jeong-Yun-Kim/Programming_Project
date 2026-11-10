"""Stopped process replacement of the existing raw converter, with exact restoration.

No Autoware files, vehicle physics, throttle/brake maps or controller weights are
edited. A whole standalone converter process is used; never unload components.
"""
import os
from pathlib import Path
import signal
import subprocess
import time

import yaml


TARGET = '/autoware_raw_vehicle_cmd_converter'


class SteeringConverter:
    def __init__(self, ownership, root):
        self.owner, self.root = ownership, Path(root)
        self.original = self.original_args = None
        self.child = None
        self.changed = False

    def parameters(self):
        from rcl_interfaces.srv import GetParameters, ListParameters
        from rclpy.parameter import parameter_value_to_python
        names = self.owner.call(ListParameters, TARGET + '/list_parameters', ListParameters.Request()).result.names
        values = self.owner.call(GetParameters, TARGET + '/get_parameters', GetParameters.Request(names=names)).values
        return dict(zip(names, map(parameter_value_to_python, values)))

    def process(self, *, allow_absent=False):
        found = []
        for path in Path('/proc').glob('[0-9]*/cmdline'):
            try:
                args = [p.decode() for p in path.read_bytes().split(b'\0') if p]
            except (OSError, UnicodeDecodeError):
                continue
            if args and Path(args[0]).name == 'autoware_raw_vehicle_cmd_converter_node':
                found.append((int(path.parent.name), args))
        if not found and allow_absent:
            return None
        if len(found) != 1:
            raise RuntimeError('Expected one standalone raw converter: ' + str(found))
        return found[0]

    def stop_process(self, pid):
        self.owner.stopped()
        os.kill(pid, signal.SIGINT)
        until = time.monotonic() + 10
        while time.monotonic() < until:
            try:
                status = Path(f'/proc/{pid}/stat').read_text().split(')')[1].split()[0]
            except FileNotFoundError:
                break
            if status == 'Z':
                break
            self.owner.spin(.05)
        else:
            raise RuntimeError('Converter did not stop; refusing duplicate writer')
        self.owner.spin(.5)
        if self.owner.node.count_publishers('/control/command/actuation_cmd'):
            raise RuntimeError('Old actuation publisher still present')

    def start(self, args, label):
        stream = (self.owner.directory / ('converter_' + label + '.log')).open('x')
        try:
            child = subprocess.Popen(args, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
        finally:
            stream.close()
        self.owner.spin(1.)
        if child.poll() is not None:
            raise RuntimeError('Converter startup failed: ' + label)
        self.owner.event('CONVERTER_STARTED', label=label, pid=child.pid, command=args)
        return child

    def apply(self):
        self.owner.stopped()
        pid, self.original_args = self.process()
        self.original = self.parameters()
        if self.original.get('convert_steer_cmd'):
            raise RuntimeError('Expected original pass-through Stock steering converter')
        (self.owner.directory / 'converter_original.yaml').write_text(yaml.safe_dump(self.original))
        changes = yaml.safe_load((self.root / 'configs/nmpc_actuator.yaml').read_text())['/**']['ros__parameters']
        changes['csv_path_steer_map'] = str(self.root / 'configs/nmpc_steering_map.csv')
        path = self.owner.directory / 'converter_active.yaml'
        path.write_text(yaml.safe_dump({'/**': {'ros__parameters': changes}}))
        self.changed = True
        self.stop_process(pid)
        self.child = self.start(self.original_args + ['--params-file', str(path)], 'active')
        observed = self.parameters()
        if any(observed.get(k) != v for k,v in changes.items()):
            raise RuntimeError('Active converter calibration readback mismatch')
        if any(observed.get(k) != v for k,v in self.original.items() if k not in changes):
            raise RuntimeError('Converter changed unrelated parameters')
        self.owner.event('ACTUATOR_CALIBRATED', changes=changes,
                         throttle_brake_maps_unchanged=True)

    def restore(self):
        if not self.changed:
            return
        self.owner.stopped()
        current = self.process(allow_absent=True)
        if current:
            self.stop_process(current[0])
        self.child = self.start(self.original_args, 'restored')
        if self.parameters() != self.original:
            raise RuntimeError('Original converter restoration mismatch')
        self.changed = False
        self.owner.event('ACTUATOR_RESTORED')
