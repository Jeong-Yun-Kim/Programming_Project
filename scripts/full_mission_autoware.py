"""Optional real ADAPI validation; never substitute Lanelet2 static connectivity.

ADAPI SetRoutePoints uses current localization as start. Do not report another
candidate start as verified, reset localization, clear a user's route or engage.
"""
import math
import time


def pose_error(actual, expected):
    q=actual.orientation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    return (math.hypot(actual.position.x-expected['x'],actual.position.y-expected['y']),
            abs((yaw-expected['yaw']+math.pi)%(2*math.pi)-math.pi))


def stamp_ns(stamp):
    return stamp.sec*1_000_000_000+stamp.nanosec


def validate_candidates(candidates, enabled=False, timeout=15):
    for c in candidates:
        c['autoware']=dict(status='not_verified',route_service_verified=False,
            trajectory_generated=False,reason='Autoware service discovery pending')
    if not candidates: return
    context=node=None
    try:
        import rclpy
        from rclpy.context import Context
        from rclpy.parameter import Parameter
        from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
        from nav_msgs.msg import Odometry
        from geometry_msgs.msg import Pose
        from autoware_adapi_v1_msgs.srv import SetRoutePoints
        from autoware_planning_msgs.msg import Trajectory,LaneletRoute
        context=Context();rclpy.init(context=context)
        node=rclpy.create_node('full_mission_route_validation',context=context,
                              parameter_overrides=[Parameter('use_sim_time',value=True)])
        client=node.create_client(SetRoutePoints,'/api/routing/set_route_points')
        if not client.wait_for_service(timeout_sec=min(timeout,2)):
            for c in candidates: c['autoware']['reason']='Autoware route service unavailable'
            return
        for c in candidates: c['autoware']['route_service_available']=True
        if not enabled:
            for c in candidates: c['autoware']['reason']='Service available; use --validate-autoware with ego at candidate start'
            return
        state={}
        def receive(name,msg): state[name]=(time.monotonic(),msg)
        node.create_subscription(Odometry,'/localization/kinematic_state',lambda m:receive('odom',m),10)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(LaneletRoute,'/planning/mission_planning/route',lambda m:receive('route',m),qos)
        node.create_subscription(Trajectory,'/planning/trajectory',lambda m:receive('trajectory',m),10)
        def spin_until(predicate, seconds):
            end=time.monotonic()+seconds
            while time.monotonic()<end and not predicate(): rclpy.spin_once(node,timeout_sec=.1)
            return predicate()
        spin_until(lambda:'odom' in state, min(timeout,3))
        def message(p):
            result=Pose();result.position.x=p['x'];result.position.y=p['y'];result.position.z=p['z']
            result.orientation.z=math.sin(p['yaw']/2);result.orientation.w=math.cos(p['yaw']/2)
            return result
        submitted=False
        for c in candidates:
            result=c['autoware']
            if submitted:
                result['reason']='A route was already submitted; next candidate needs its own localization session'
                continue
            if 'odom' not in state or time.monotonic()-state['odom'][0]>1:
                result['reason']='No fresh localization';continue
            odom=state['odom'][1];distance,yaw=pose_error(odom.pose.pose,c['start_pose'])
            result.update(start_position_error_m=distance,start_yaw_error_rad=yaw)
            if odom.header.frame_id!='map' or distance>1 or yaw>math.radians(10):
                result['reason']='Current localization does not match candidate start';continue
            velocity=odom.twist.twist.linear
            if math.sqrt(velocity.x**2+velocity.y**2+velocity.z**2)>.05:
                result['reason']='Vehicle must be stopped for route validation';continue
            if 'route' in state and state['route'][1].segments:
                result['reason']='Existing route retained; clear it explicitly before validation';continue
            request=SetRoutePoints.Request();request.header.frame_id='map'
            request.header.stamp=node.get_clock().now().to_msg()
            if stamp_ns(request.header.stamp)==0:
                result['reason']='Simulation clock unavailable';continue
            request.option.allow_goal_modification=False
            request.goal=message(c['parking']['approach_pose'])
            request.waypoints=[message(p) for p in c['waypoints']]
            sent=time.monotonic();future=client.call_async(request);submitted=True
            result['request']=dict(start=c['start_pose'],waypoints=c['waypoints'],goal=c['parking']['approach_pose'])
            if not spin_until(future.done,timeout):
                result['reason']='Route service response timeout; request may still complete';continue
            response=future.result()
            result['response']=dict(success=response.status.success,code=response.status.code,message=response.status.message)
            if not response.status.success:
                result['status']='route_rejected' if response.status.code in (3,4) else 'not_verified'
                result['reason']='Autoware rejected route request';continue
            result.update(status='route_set',route_service_verified=True,reason='Route set; waiting for matching new route and trajectory')
            def fresh_trajectory():
                if 'route' not in state or 'trajectory' not in state: return False
                route_time,route=state['route'];trajectory_time,trajectory=state['trajectory']
                if route_time<sent or trajectory_time<route_time or not route.segments or len(trajectory.points)<5: return False
                if route.header.frame_id!='map' or trajectory.header.frame_id!='map': return False
                if stamp_ns(route.header.stamp)<stamp_ns(request.header.stamp): return False
                if stamp_ns(trajectory.header.stamp)<stamp_ns(route.header.stamp): return False
                if pose_error(route.start_pose,c['start_pose'])[0]>1: return False
                if pose_error(route.goal_pose,c['parking']['approach_pose'])[0]>.5: return False
                # A short planning horizon is normal, but must start near this start.
                if min(pose_error(p.pose,c['start_pose'])[0] for p in trajectory.points)>5: return False
                length=sum(math.hypot(a.pose.position.x-b.pose.position.x,a.pose.position.y-b.pose.position.y)
                           for a,b in zip(trajectory.points,trajectory.points[1:]))
                return length>=5
            if spin_until(fresh_trajectory,timeout):
                result.update(status='trajectory_generated',trajectory_generated=True,
                    trajectory_point_count=len(state['trajectory'][1].points),
                    reason='Route service succeeded and a fresh matching route/trajectory was received')
            else:
                result['reason']='Route set succeeded; fresh matching trajectory not observed within timeout'
    except (ImportError,RuntimeError,OSError) as exc:
        for c in candidates:
            c['autoware']['reason']=f'Autoware validation unavailable: {type(exc).__name__}: {exc}'
    finally:
        if node is not None: node.destroy_node()
        if context is not None and context.ok(): context.shutdown()
