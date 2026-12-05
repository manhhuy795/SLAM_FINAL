#!/usr/bin/env python3
"""Autonomously drive a safe 0.60 m x 0.60 m loop inside a 1 m x 1 m area and save the SLAM map."""
import subprocess
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose

WAYPOINTS = [
    (0.60, 0.00),
    (0.60, 0.60),
    (0.00, 0.60),
    (0.00, 0.00),
]


class AutoMapper(Node):
    def __init__(self):
        super().__init__("auto_map_1m")
        self.cli = ActionClient(self, NavigateToPose, "/navigate_to_pose")

    def go(self, x: float, y: float) -> bool:
        self.cli.wait_for_server()
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.w = 1.0
        self.get_logger().info(f"Going to ({x:.2f}, {y:.2f})...")
        send_f = self.cli.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_f)
        handle = send_f.result()
        if not handle or not handle.accepted:
            self.get_logger().warn("Goal rejected!")
            return False
        res_f = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_f)
        status = res_f.result().status
        self.get_logger().info(f"Reached ({x:.2f}, {y:.2f}) status={status}")
        return status == 4  # SUCCEEDED


def main():
    rclpy.init()
    node = AutoMapper()
    try:
        for x, y in WAYPOINTS:
            if not node.go(x, y):
                node.get_logger().warn(f"Stopped early at ({x:.2f}, {y:.2f})")
                break
        node.get_logger().info("Saving map to ~/map_1m ...")
        subprocess.run(
            [
                "ros2", "run", "nav2_map_server", "map_saver_cli",
                "-f", "/home/huy/map_1m",
                "--ros-args", "-p", "save_map_timeout:=10.0",
            ],
            check=False,
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
