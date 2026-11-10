"""Reversible, max_vel-only override of the installed smoother component.

Uses the component reload pattern in validate_full_mission_autoware.py. The
installed callback updates node_param_.max_velocity, but not the constructor's
external_velocity_limit_ / max_velocity_with_deceleration_ initial values.
No Autoware source or installed configuration is written.
"""
import copy
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

TARGET = '/planning/scenario_planning/velocity_smoother'
CONTAINER = '/planning/scenario_planning/velocity_smoother_container/_container'


class SmootherOverride:
    def __init__(self, node, folder, spin):
        self.node, self.folder, self.spin = node, folder, spin
        self.original = self.original_load = None
        self.replacement_id = None
        self.restore_needed = False
        self.report = dict(method='component_reload_max_vel_only', restored=False)

    def call(self, kind, service, request):
        client = self.node.create_client(kind, service)
        try:
            if not client.wait_for_service(timeout_sec=15.):
                raise RuntimeError('Service unavailable: '+service)
            future = client.call_async(request)
            deadline = time.monotonic()+30.
            while not future.done() and time.monotonic() < deadline:
                self.spin(.05)
            if not future.done():
                raise RuntimeError('Service timeout (outcome uncertain): '+service)
            return future.result()
        finally:
            self.node.destroy_client(client)

    def parameters(self):
        from rcl_interfaces.srv import GetParameters, ListParameters
        from rclpy.parameter import parameter_value_to_python
        req = ListParameters.Request()
        names = self.call(ListParameters, TARGET+'/list_parameters', req).result.names
        req = GetParameters.Request(names=names)
        values = self.call(GetParameters, TARGET+'/get_parameters', req).values
        return dict(zip(names, values)), {k: parameter_value_to_python(v) for k, v in zip(names, values)}

    def component_id(self):
        from composition_interfaces.srv import ListNodes
        listed = self.call(ListNodes, CONTAINER+'/list_nodes', ListNodes.Request())
        ids = [i for n, i in zip(listed.full_node_names, listed.unique_ids) if n == TARGET]
        if len(ids) > 1:
            raise RuntimeError('Duplicate velocity smoothers; refusing ambiguous mutation')
        return ids[0] if ids else None

    def snapshot(self, name, values):
        (self.folder/name).write_text(yaml.safe_dump({TARGET: {'ros__parameters': values}}, sort_keys=False))

    def apply(self, maximum):
        from ament_index_python.packages import get_package_share_directory
        from composition_interfaces.srv import LoadNode, UnloadNode
        from rcl_interfaces.msg import Parameter as ParamMsg
        from rcl_interfaces.srv import SetParametersAtomically
        from rclpy.parameter import Parameter

        identifier = self.component_id()
        self.report['initial_component_id'] = identifier
        if identifier is None:
            raise RuntimeError('Expected one velocity smoother in existing stack')
        values, self.original = self.parameters()
        if 'max_vel' not in values:
            raise RuntimeError('Installed smoother has no max_vel parameter')
        # Read actual installed launch remaps rather than inventing a second map.
        launch = Path(get_package_share_directory('tier4_planning_launch'))/'launch/scenario_planning/scenario_planning.launch.xml'
        components = [n for n in ET.parse(launch).iter('composable_node') if n.get('name') == 'velocity_smoother']
        if len(components) != 1 or components[0].find('extra_arg') is not None:
            raise RuntimeError('Unsupported installed smoother component options')
        component = components[0]
        remaps = {r.get('from'): r.get('to') for r in component.findall('remap')}
        if len(remaps) != 6 or any(not v.startswith('/') or '$(' in v for v in remaps.values()):
            raise RuntimeError('Installed remaps differ from verified reload pattern')
        pubs = dict(self.node.get_publisher_names_and_types_by_node('velocity_smoother', '/planning/scenario_planning'))
        subs = dict(self.node.get_subscriber_names_and_types_by_node('velocity_smoother', '/planning/scenario_planning'))
        if any(v not in (pubs if '/output/' in k else subs) for k, v in remaps.items()):
            raise RuntimeError('Live remaps do not match installed launch; refusing reload')
        req = LoadNode.Request()
        req.package_name, req.plugin_name = component.get('pkg'), component.get('plugin')
        req.node_name, req.node_namespace = 'velocity_smoother', '/planning/scenario_planning'
        req.parameters = [ParamMsg(name=k, value=v) for k, v in values.items()]
        req.remap_rules = [k+':='+v for k, v in remaps.items()]
        self.original_load = req
        self.snapshot('velocity_smoother_original.yaml', self.original)
        changed = dict(self.original, max_vel=maximum)
        self.snapshot('velocity_smoother_main.yaml', changed)
        (self.folder/'velocity_smoother_remaps.yaml').write_text(yaml.safe_dump(remaps))
        self.report.update(original_max_vel=self.original['max_vel'], configured_max_vel=maximum,
                           remaps=remaps, installed_launch=str(launch))
        # Record actual runtime parameter behavior at a stopped ego. Regardless
        # of acknowledgement, reinstantiate constructor caches before driving.
        self.restore_needed = True
        probe = SetParametersAtomically.Request(parameters=[Parameter('max_vel', value=maximum).to_parameter_msg()])
        response = self.call(SetParametersAtomically, TARGET+'/set_parameters_atomically', probe)
        self.report['runtime_set_accepted'] = response.result.successful
        self.report['runtime_set_reason'] = response.result.reason
        self.spin(1.)
        _, actual = self.parameters()
        self.report['runtime_readback_max_vel'] = actual.get('max_vel')
        self.report['runtime_current_limit_mps'] = getattr(self.node, 'current_limit', None)
        self.report['reload_reason'] = 'Callback leaves constructor-initialized external velocity caps unchanged'
        self.unload(identifier)
        main = copy.deepcopy(req)
        main.parameters = [Parameter(k, value=maximum).to_parameter_msg() if k == 'max_vel'
                           else ParamMsg(name=k, value=v) for k, v in values.items()]
        response = self.call(LoadNode, CONTAINER+'/load_node', main)
        if not response.success:
            raise RuntimeError('Main smoother load failed: '+response.error_message)
        self.replacement_id = response.unique_id
        self.report['replacement_component_id'] = response.unique_id
        _, observed = self.parameters()
        self.snapshot('velocity_smoother_main_readback.yaml', observed)
        if observed != changed:
            raise RuntimeError('Reload changed parameters other than max_vel or readback differs')
        self.report['max_vel_only_verified'] = True
        self.spin(.5)
        self.report['reloaded_current_limit_mps'] = getattr(self.node, 'current_limit', None)

    def unload(self, identifier):
        from composition_interfaces.srv import UnloadNode
        req = UnloadNode.Request(unique_id=identifier)
        if not self.call(UnloadNode, CONTAINER+'/unload_node', req).success:
            raise RuntimeError('Velocity smoother unload failed')

    def restore(self):
        if not self.restore_needed:
            return
        from composition_interfaces.srv import LoadNode
        # Re-list handles interrupted/time-out loads without creating duplicates.
        identifier = self.component_id()
        if identifier is not None:
            self.unload(identifier)
        result = self.call(LoadNode, CONTAINER+'/load_node', self.original_load)
        if not result.success:
            raise RuntimeError('Original smoother restore failed: '+result.error_message)
        self.report['restored_component_id'] = result.unique_id
        _, observed = self.parameters()
        self.snapshot('velocity_smoother_restored.yaml', observed)
        if observed != self.original:
            raise RuntimeError('Original smoother parameter restoration mismatch')
        self.restore_needed = False
        self.report['restored'] = True
