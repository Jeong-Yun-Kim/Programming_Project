"""Request or release the stationary demonstration route without engaging the vehicle."""

import argparse
import json
from pathlib import Path
import time

from autoware_adapi_v1_msgs.msg import RouteState
from autoware_adapi_v1_msgs.srv import ClearRoute, SetRoutePoints
from autoware_planning_msgs.msg import LaneletRoute
from autoware_vehicle_msgs.msg import Engage
from nav_msgs.msg import Odometry
from project_support.baseline_manager import pose_message
from project_support.scenarios import load_scenario
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile

ROOT = Path(__file__).resolve().parents[1]
SCENARIO = (
    ROOT
    / "configs/generated/validation/candidate_0136_verified/autoware_validation_scenario.yaml"
)


def route(action, receipt):
    node = rclpy.create_node(
        "final_demo_stationary_route",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    messages = {}
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def subscribe(kind, topic, name, qos):
        def receive(msg):
            messages[name] = (msg, time.monotonic())

        node.create_subscription(kind, topic, receive, qos)

    def wait(predicate, description):
        end = time.monotonic() + 15
        while not predicate():
            if time.monotonic() >= end:
                raise RuntimeError(description)
            rclpy.spin_once(node, timeout_sec=0.1)

    try:
        subscribe(RouteState, "/api/routing/state", "state", latched)
        subscribe(Engage, "/api/autoware/get/engage", "engaged", latched)
        subscribe(Odometry, "/localization/kinematic_state", "odom", 10)
        subscribe(LaneletRoute, "/planning/mission_planning/route", "route", latched)
        setting = action == "set"
        method = SetRoutePoints if setting else ClearRoute
        service = (
            "/api/routing/set_route_points" if setting else "/api/routing/clear_route"
        )
        client = node.create_client(method, service)
        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError(f"No {service}")
        required = (
            {"state", "engaged", "odom"}
            if setting
            else {"state", "engaged", "odom", "route"}
        )
        wait(
            lambda: required <= messages.keys(),
            "Missing state for stationary route operation",
        )
        odom, received = messages["odom"]
        if (
            messages["engaged"][0].engage
            or abs(odom.twist.twist.linear.x) >= 0.05
            or time.monotonic() - received >= 0.5
        ):
            raise RuntimeError(
                "Stationary, disengaged ego with fresh odometry required"
            )
        req = method.Request()
        if setting:
            if receipt.exists() or messages["state"][0].state != RouteState.UNSET:
                raise RuntimeError("Preview requires an unused receipt and UNSET route")
            scenario = load_scenario(SCENARIO, "full_mission_01_validation")
            req.header.stamp = node.get_clock().now().to_msg()
            req.header.frame_id = "map"
            req.option.allow_goal_modification = True
            req.goal = pose_message(scenario["goal_pose"])
            req.waypoints = [pose_message(p) for p in scenario["waypoints"]]
        else:
            saved = json.loads(receipt.read_text())
            if (
                messages["state"][0].state != RouteState.SET
                or bytes(messages["route"][0].uuid.uuid).hex() != saved["uuid"]
            ):
                raise RuntimeError("Current route differs from this session preview")
        future = client.call_async(req)
        wait(future.done, f"{service} timed out")
        response = future.result().status
        if not response.success:
            raise RuntimeError(
                f"{service} rejected ({response.code}): {response.message}"
            )
        expected = RouteState.SET if setting else RouteState.UNSET
        wait(
            lambda: messages["state"][0].state == expected,
            "Route state did not transition",
        )
        if setting:
            wait(lambda: "route" in messages, "No preview route UUID")
            with receipt.open("x") as out:
                json.dump(
                    {
                        "uuid": bytes(messages["route"][0].uuid.uuid).hex(),
                        "goal": scenario["goal_pose"],
                        "waypoints": scenario["waypoints"],
                    },
                    out,
                )
    finally:
        node.destroy_node()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("set", "clear"))
    parser.add_argument("receipt", type=Path)
    args = parser.parse_args()
    rclpy.init()
    try:
        route(args.action, args.receipt)
    finally:
        rclpy.shutdown()
