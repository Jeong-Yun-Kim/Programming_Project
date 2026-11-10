"""Real ROS message adaptation and application-publication isolation checks."""

import ast
import csv
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/project_support'))


def test_publisher_allowlist_and_no_vehicle_authority():
    path = ROOT / 'ros2_ws/src/project_support/project_support/nmpc_shadow_node.py'
    tree = ast.parse(path.read_text())
    published = [
        n.args[1].value
        for n in ast.walk(tree)
        if isinstance(n, ast.Call)
        and isinstance(n.func, ast.Attribute)
        and n.func.attr == 'create_publisher'
    ]
    assert sorted(published) == [
        '/project/nmpc/shadow/predicted_path',
        '/project/nmpc/shadow/status',
    ]
    forbidden = {'create_client', 'tick', 'apply_control', 'apply_settings', 'destroy_actor'}
    assert not any(
        isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr in forbidden
        for n in ast.walk(tree)
    )


def test_runtime_shadow_solve_freshness_handoff_and_topics(tmp_path, monkeypatch):
    # Do not skip a requested ROS validation when the workspace is not sourced.
    import rclpy
    from autoware_planning_msgs.msg import Trajectory, TrajectoryPoint
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from project_support.nmpc_shadow_node import NMPCShadowNode

    monkeypatch.setenv('ROS_DOMAIN_ID', '198')
    rclpy.init(
        args=[
            '--ros-args',
            '-p',
            'project_root:=' + str(ROOT),
            '-p',
            'output_root:=' + str(tmp_path),
        ]
    )
    node = NMPCShadowNode()
    try:
        node.timer.cancel()
        pubs = node.get_publisher_names_and_types_by_node(node.get_name(), node.get_namespace())
        assert {topic for topic, _ in pubs} <= {
            '/parameter_events',
            '/project/nmpc/shadow/predicted_path',
            '/project/nmpc/shadow/status',
        }
        state = Odometry()
        state.header.frame_id = 'map'
        state.pose.pose.orientation.w = 1.0
        state.twist.twist.linear.x = 1.0
        reference = Trajectory()
        reference.header.frame_id = 'map'
        for i in range(51):
            p = TrajectoryPoint()
            p.pose.orientation.w = 1.0
            p.pose.position.x = i * 0.2
            p.longitudinal_velocity_mps = 2.0
            reference.points.append(p)
        node.on_state(state)
        node.on_reference(reference)
        node.on_phase(String(data='ROAD_DRIVING'))
        node.cycle()
        assert node.evidence.solves == 1 and node.evidence.successes == 1
        rows = list(csv.DictReader((node.directory / 'solver.csv').open()))
        assert rows[-1]['status'] == 'SUCCESS'
        assert rows[-1]['a_stock'] == ''
        assert 'zero_initialization' in rows[-1]['previous_input_source']
        node.inputs['reference']['receipt'] -= 3
        node.cycle()
        assert node.evidence.statuses['STALE_REFERENCE'] == 1
        assert node.evidence.solves == 1
        node.on_reference(Trajectory())
        node.cycle()
        assert node.evidence.statuses['INVALID_REFERENCE'] == 1
        node.on_phase(String(data='WAIT_STOP'))
        node.on_reference(reference)
        node.on_phase(String(data='ROAD_DRIVING'))
        node.cycle()
        assert node.handoff_latched
        assert node.evidence.statuses['NMPC_SHADOW_ROAD_INACTIVE'] == 1
        assert node.evidence.solves == 1
    finally:
        node.evidence.close()
        node.destroy_node()
        rclpy.shutdown()
