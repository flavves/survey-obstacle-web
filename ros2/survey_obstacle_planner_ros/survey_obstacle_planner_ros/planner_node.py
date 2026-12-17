"""ROS 2 node wrapping survey-obstacle-planner for nav_msgs/Path and MAVROS output."""

from __future__ import annotations

import json

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import String

from .converters import plan_mission_request

try:
    from mavros_msgs.msg import Waypoint as MavrosWaypoint
    from mavros_msgs.msg import WaypointList as MavrosWaypointList

    _HAS_MAVROS = True
except ImportError:
    _HAS_MAVROS = False


class SurveyObstaclePlannerNode(Node):
    """Subscribes to JSON survey mission requests and publishes collision-free ROS 2 paths."""

    def __init__(self) -> None:
        super().__init__("survey_obstacle_planner")

        self.declare_parameter("frame_id", "map")
        self.declare_parameter("default_clearance", 2.0)
        self.declare_parameter("default_altitude", 30.0)
        self.declare_parameter("auto_optimize", False)

        self._sub_request = self.create_subscription(
            String,
            "~/mission_request",
            self._on_mission_request,
            10,
        )
        self._pub_path = self.create_publisher(Path, "~/path", 10)
        self._pub_response = self.create_publisher(String, "~/mission_response", 10)
        self._pub_mavros = (
            self.create_publisher(MavrosWaypointList, "~/mavros_waypoints", 10) if _HAS_MAVROS else None
        )

        self.get_logger().info(
            f"SurveyObstaclePlannerNode ready (mavros_msgs={'enabled' if _HAS_MAVROS else 'not installed'})."
        )

    def _on_mission_request(self, msg: String) -> None:
        frame_default = str(self.get_parameter("frame_id").value)
        default_clearance = float(self.get_parameter("default_clearance").value)
        default_altitude = float(self.get_parameter("default_altitude").value)
        auto_optimize = bool(self.get_parameter("auto_optimize").value)

        try:
            response = plan_mission_request(
                msg.data,
                default_clearance=default_clearance,
                default_altitude=default_altitude,
                auto_optimize=auto_optimize,
            )
        except Exception as exc:
            self.get_logger().error(f"Failed to process mission request: {exc}")
            err_msg = String()
            err_msg.data = json.dumps({"ok": False, "error": str(exc)})
            self._pub_response.publish(err_msg)
            return

        resp_msg = String()
        resp_msg.data = json.dumps(response)
        self._pub_response.publish(resp_msg)

        if not response.get("ok"):
            self.get_logger().warning(f"Mission planning rejected: {response.get('error')}")
            return

        now = self.get_clock().now().to_msg()
        frame_id = str(response.get("frame_id") or frame_default)

        path_msg = Path()
        path_msg.header.stamp = now
        path_msg.header.frame_id = frame_id
        for p in response["enu_poses"]:
            ps = PoseStamped()
            ps.header.stamp = now
            ps.header.frame_id = frame_id
            ps.pose.position.x = float(p["x"])
            ps.pose.position.y = float(p["y"])
            ps.pose.position.z = float(p["z"])
            ps.pose.orientation.x = float(p["qx"])
            ps.pose.orientation.y = float(p["qy"])
            ps.pose.orientation.z = float(p["qz"])
            ps.pose.orientation.w = float(p["qw"])
            path_msg.poses.append(ps)
        self._pub_path.publish(path_msg)

        if self._pub_mavros is not None:
            wl = MavrosWaypointList()
            wl.current_seq = 0
            for item in response["mavros_waypoints"]:
                wp = MavrosWaypoint()
                wp.frame = int(item["frame"])
                wp.command = int(item["command"])
                wp.is_current = bool(item["is_current"])
                wp.autocontinue = bool(item["autocontinue"])
                wp.param1 = float(item["param1"])
                wp.param2 = float(item["param2"])
                wp.param3 = float(item["param3"])
                wp.param4 = float(item["param4"])
                wp.x_lat = float(item["x_lat"])
                wp.y_long = float(item["y_long"])
                wp.z_alt = float(item["z_alt"])
                wl.waypoints.append(wp)
            self._pub_mavros.publish(wl)

        stats = response["stats"]
        self.get_logger().info(
            f"Published collision-free path: {stats['waypoint_count']} waypoints, "
            f"{stats['total_distance']:.1f} m ({stats['transect_count']} transects)."
        )


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = SurveyObstaclePlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
