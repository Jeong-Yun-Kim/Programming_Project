"""Read-only trajectory timing summaries; ROS and monotonic clocks stay separate."""

TRAJECTORY_TOPICS = {
    'planning': '/planning/trajectory',
    'path_optimizer': '/planning/scenario_planning/lane_driving/motion_planning/path_optimizer/trajectory',
    # Confirmed output of motion_velocity_planner by live graph and launch remap.
    'motion_velocity': '/planning/scenario_planning/lane_driving/trajectory',
    'smoother_input': '/planning/scenario_planning/scenario_selector/trajectory',
    'smoother_output': '/planning/scenario_planning/velocity_smoother/trajectory',
}


def stale_reasons(snapshot):
    """Keep the existing two independent 2 s watchdogs; no grace or restamping."""
    if not snapshot['point_count'] or snapshot['receipt_age_s'] is None:
        return ['missing_trajectory']
    return [name for name in ('receipt_age_s', 'header_age_s')
            if snapshot[name] is not None and snapshot[name] > 2.]


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def trajectory_snapshot(message, receipt_wall, ros_now, wall_now, publisher_count=None):
    result = dict(receipt_wall_s=receipt_wall,
                  receipt_age_s=wall_now-receipt_wall if receipt_wall is not None else None,
                  header_stamp_s=None, header_age_s=None, point_count=0,
                  max_velocity_mps=None, first_point=None, last_point=None,
                  publisher_count=publisher_count)
    if message is None:
        return result
    stamp = stamp_seconds(message.header.stamp)
    points = [getattr(p, 'point', p) for p in message.points]
    def position(point):
        p = point.pose.position
        return dict(x=p.x, y=p.y, z=p.z)
    result.update(header_stamp_s=stamp, header_age_s=ros_now-stamp,
                  point_count=len(points),
                  max_velocity_mps=max((p.longitudinal_velocity_mps for p in points), default=None),
                  first_point=position(points[0]) if points else None,
                  last_point=position(points[-1]) if points else None)
    return result
