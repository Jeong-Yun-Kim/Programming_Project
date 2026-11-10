"""Static opt-in remapping. Never hot unload controller components."""
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET


def nmpc_ready_control_launch(installed):
    tree = ET.parse(installed)
    stock = [n for n in tree.iter('composable_node') if n.get('name') == 'trajectory_follower']
    if len(stock) != 1:
        raise ValueError('Unsupported installed Stock component')
    remap = [n for n in stock[0].findall('remap') if n.get('from') == '~/output/control_cmd']
    if len(remap) != 1 or remap[0].get('to') != '/trajectory_follower/control_cmd':
        raise ValueError('Unsupported installed Stock output')
    remap[0].set('to', '/project/nmpc/stock/control_cmd')
    selectors = [n for n in tree.iter('include') if 'external_cmd_selector.launch.py' in n.get('file', '')]
    if len(selectors) != 1:
        raise ValueError('Unsupported external selector include')
    ET.SubElement(selectors[0], 'arg', name='output/heartbeat', value='/project/nmpc/stock/heartbeat')
    gates = [n for n in tree.iter('node') if n.get('name') == 'vehicle_cmd_gate']
    if len(gates) != 1:
        raise ValueError('Unsupported vehicle gate')
    for param in gates[0].findall('param'):
        if param.get('name') == 'check_external_emergency_heartbeat':
            param.set('value', 'true')
    ET.SubElement(gates[0], 'param', name='external_emergency_stop_heartbeat_timeout', value='0.3')
    folder = Path(tempfile.mkdtemp(prefix='project_nmpc_launch_'))
    target = folder / 'carla_interface.launch.xml'
    tree.write(target, encoding='unicode')
    return str(target)
