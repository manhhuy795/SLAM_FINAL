import unittest

from web_bridge.http_auth import build_bridge_headers, resolve_bridge_token


class BridgeHttpAuthTests(unittest.TestCase):
    def test_resolve_bridge_token_priority(self):
        self.assertEqual(resolve_bridge_token("explicit", {"WRMS_ROS_BRIDGE_TOKEN": "ros", "WRMS_FLEET_API_TOKEN": "fl"}), "explicit")
        self.assertEqual(resolve_bridge_token("", {"WRMS_ROS_BRIDGE_TOKEN": "ros", "WRMS_FLEET_API_TOKEN": "fl"}), "ros")
        self.assertEqual(resolve_bridge_token("", {"WRMS_FLEET_API_TOKEN": "fl"}), "fl")
        self.assertEqual(resolve_bridge_token("", {}), "")

    def test_build_bridge_headers_attaches_x_ros_token_when_set(self):
        self.assertEqual(
            build_bridge_headers("bridge-secret", {"Content-Type": "application/json"}),
            {"X-Ros-Token": "bridge-secret", "Content-Type": "application/json"},
        )
        self.assertEqual(
            build_bridge_headers("", {"Content-Type": "application/json"}),
            {"Content-Type": "application/json"},
        )
        self.assertEqual(build_bridge_headers("   "), {})


if __name__ == "__main__":
    unittest.main()
