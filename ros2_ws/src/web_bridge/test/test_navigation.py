"""Action race regressions. Run with ROS 2 sourced; no Gazebo required."""

from concurrent.futures import Future
from types import SimpleNamespace
import math
import unittest
from unittest.mock import Mock

try:
    from action_msgs.msg import GoalStatus
    from web_bridge.web_bridge_node import WebBridge
except ModuleNotFoundError as error:
    if error.name not in {"rclpy", "action_msgs"}:
        raise
    WebBridge = None


def completed(value):
    future = Future()
    future.set_result(value)
    return future


@unittest.skipIf(WebBridge is None, "Requires sourced ROS 2 environment")
class NavigationCallbacksTest(unittest.TestCase):
    def setUp(self):
        self.bridge = WebBridge.__new__(WebBridge)
        self.bridge._navigation_command = {"id": 7}
        self.bridge._navigation_goal_handle = None
        self.bridge._navigation_state = "SENDING"
        self.bridge._navigation_feedback = {}
        self.bridge._cancel_requested = False
        self.bridge._cancel_in_flight = False
        self.bridge._enqueue = Mock()
        self.bridge.nav_client = Mock()
        self.bridge.nav_client.server_is_ready.return_value = True
        self.bridge._get_json = Mock(return_value={
            "command": "CANCEL", "id": 8, "navigation_command_id": 7,
        })
        self.result = Future()
        self.cancel = Future()
        self.handle = Mock(accepted=True)
        self.handle.get_result_async.return_value = self.result
        self.handle.cancel_goal_async.return_value = self.cancel

    def accept(self):
        self.bridge._goal_response_callback(completed(self.handle))

    def finish(self, status):
        self.result.set_result(SimpleNamespace(
            status=status, result=SimpleNamespace(error_code=0, error_msg=""),
        ))

    def test_cancel_while_sending_waits_for_handle_and_action_result(self):
        self.bridge._poll_navigation_command()
        self.assertTrue(self.bridge._cancel_requested)
        self.assertEqual(self.bridge._navigation_state, "SENDING")
        self.accept()
        self.handle.cancel_goal_async.assert_called_once()
        self.cancel.set_result(SimpleNamespace(goals_canceling=[object()]))
        self.assertIsNotNone(self.bridge._navigation_command)
        self.finish(GoalStatus.STATUS_CANCELED)
        self.assertIsNone(self.bridge._navigation_command)
        self.assertEqual(self.bridge._enqueue.call_args.args[1]["state"], "CANCELLED")

    def test_rejected_cancel_does_not_discard_running_goal(self):
        self.accept()
        self.bridge._poll_navigation_command()
        self.cancel.set_result(SimpleNamespace(goals_canceling=[]))
        self.assertIs(self.bridge._navigation_goal_handle, self.handle)
        self.assertEqual(self.bridge._navigation_state, "NAVIGATING")
        self.assertFalse(self.bridge._cancel_requested)
        self.finish(GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(self.bridge._enqueue.call_args.args[1]["state"], "SUCCEEDED")

    def test_late_cancel_response_cannot_clear_next_goal(self):
        self.accept()
        self.bridge._poll_navigation_command()
        self.finish(GoalStatus.STATUS_SUCCEEDED)
        self.bridge._navigation_command = {"id": 9}
        self.cancel.set_result(SimpleNamespace(goals_canceling=[]))
        self.assertEqual(self.bridge._navigation_command["id"], 9)

    def test_cancel_for_another_goal_is_ignored(self):
        self.bridge._get_json.return_value["navigation_command_id"] = 6
        self.accept()
        self.bridge._poll_navigation_command()
        self.handle.cancel_goal_async.assert_not_called()


@unittest.skipIf(WebBridge is None, "Requires sourced ROS 2 environment")
class HomeReverseApproachTest(unittest.TestCase):
    """HOME command -> NavigateToPose(pre-pose) -> Spin -> BackUp, one backend command."""

    def setUp(self):
        from builtin_interfaces.msg import Time as TimeMsg
        from web_bridge.home_approach import HomeApproachConfig

        b = WebBridge.__new__(WebBridge)
        b._navigation_command = {"id": 11, "x": 0.0, "y": 0.0, "yaw": 3.14}
        b._navigation_goal_handle = None
        b._navigation_state = "SENDING"
        b._navigation_feedback = {}
        b._cancel_requested = False
        b._cancel_in_flight = False
        b._enqueue = Mock()
        b.get_logger = Mock()
        b.get_clock = Mock()
        b.get_clock.return_value.now.return_value.to_msg.return_value = TimeMsg()
        b.map_frame = "map"
        b.home_cfg = HomeApproachConfig(
            enabled=True, reverse_mode="backup", pre_distance=0.30, max_backup=0.45, max_cycles=1,
        ).validate()
        b._home_seq = None
        b._home_started = None
        b._home_recoveries = 0
        b._home_last_error_code = 0
        b._home_settle = lambda continuation: continuation()  # odom settle covered on robot
        self.handles = []
        for name in ("nav_client", "spin_client", "backup_client"):
            client = Mock()
            client.server_is_ready.return_value = True
            client.send_goal_async.side_effect = self._accept
            setattr(b, name, client)
        self.poses = []
        b._lookup_pose = lambda: self.poses.pop(0) if self.poses else None
        self.bridge = b

    def _accept(self, goal, feedback_callback=None):
        handle = Mock(accepted=True)
        handle.result_future = Future()
        handle.get_result_async.return_value = handle.result_future
        handle.cancel_goal_async.return_value = Future()
        self.handles.append(handle)
        return completed(handle)

    def _pose(self, x, y, yaw):
        self.poses.append({"x": x, "y": y, "yaw": yaw})

    def _finish(self, status=None):
        if status is None:
            status = GoalStatus.STATUS_SUCCEEDED
        self.handles[-1].result_future.set_result(SimpleNamespace(
            status=status, result=SimpleNamespace(error_code=0, error_msg=""),
        ))

    def test_home_goal_runs_pre_pose_spin_backup_and_reports_one_success(self):
        self._pose(0.80, 0.06, 3.14)
        self.bridge._send_navigation_goal(self.bridge._navigation_command)
        nav_goal = self.bridge.nav_client.send_goal_async.call_args.args[0]
        self.assertAlmostEqual(nav_goal.pose.pose.position.x, 0.30)
        self.assertAlmostEqual(nav_goal.pose.pose.position.y, 0.0)

        self._pose(0.31, 0.01, -3.05)
        self._finish()
        spin_goal = self.bridge.spin_client.send_goal_async.call_args.args[0]
        self.assertAlmostEqual(spin_goal.target_yaw, 3.05, places=3)
        # Only NAVIGATING progress so far: no terminal state for the HOME command yet.
        states = {c.args[1]["state"] for c in self.bridge._enqueue.call_args_list}
        self.assertEqual(states, {"NAVIGATING"})

        self._pose(0.31, 0.01, 0.02)
        self._finish()
        backup_goal = self.bridge.backup_client.send_goal_async.call_args.args[0]
        self.assertAlmostEqual(backup_goal.target.x, 0.31, places=3)
        self.assertAlmostEqual(backup_goal.speed, 0.18, places=3)

        self._pose(0.01, 0.0, 0.02)  # residual check after BackUp
        self._pose(0.01, 0.0, 0.02)  # terminal pose
        self._finish()
        payload = self.bridge._enqueue.call_args.args[1]
        self.assertEqual(payload["state"], "SUCCEEDED")
        self.assertEqual(payload["command_id"], 11)
        self.assertIsNone(self.bridge._navigation_command)
        self.assertIsNone(self.bridge._home_seq)

    def test_cancel_during_spin_stops_sequence(self):
        self._pose(0.80, 0.06, 3.14)
        self.bridge._send_navigation_goal(self.bridge._navigation_command)
        self._pose(0.30, 0.0, 3.14)
        self._finish()
        self.bridge._cancel_requested = True
        self.bridge._cancel_navigation_goal()
        self.handles[-1].cancel_goal_async.assert_called_once()
        self._finish(GoalStatus.STATUS_CANCELED)
        self.assertEqual(self.bridge._enqueue.call_args.args[1]["state"], "CANCELLED")
        self.bridge.backup_client.send_goal_async.assert_not_called()

    def _closed_loop(self):
        from web_bridge.home_approach import HomeApproachConfig

        b = self.bridge
        b.home_cfg = HomeApproachConfig(enabled=True).validate()
        b.home_reverse_stall_sec = 1.5
        b._home_reverse_timer = None
        b._latest_hardware_status = {}
        b._latest_odom = {"linear_mps": -0.17}
        b._last_odom = None
        b.cmd_vel_nav_pub = Mock()
        self.timers = []

        def create_timer(period, callback, clock=None):
            timer = Mock()
            timer.callback = callback
            self.timers.append(timer)
            return timer

        b.create_timer = create_timer
        b.destroy_timer = Mock()
        return b

    def _tick(self):
        self.timers[-1].callback()

    def test_closed_loop_reverse_publishes_cmd_vel_nav_then_succeeds(self):
        b = self._closed_loop()
        self._pose(0.80, 0.06, 3.14)
        b._send_navigation_goal(b._navigation_command)
        self._pose(0.31, 0.02, 0.30)  # 17 deg off: inside the 0.45 rad closed-loop gate
        self._finish()
        b.spin_client.send_goal_async.assert_not_called()
        b.backup_client.send_goal_async.assert_not_called()
        self._pose(0.30, 0.02, 0.30)
        self._tick()
        twist = b.cmd_vel_nav_pub.publish.call_args.args[0]
        self.assertAlmostEqual(twist.linear.x, -0.18)
        self.assertLessEqual(abs(twist.angular.z), 0.40 + 1e-9)
        self._pose(0.02, 0.0, 0.0)  # reached the stop lead
        self._pose(0.02, 0.0, 0.0)  # residual check
        self._pose(0.02, 0.0, 0.0)  # terminal pose
        self._tick()
        stop = b.cmd_vel_nav_pub.publish.call_args.args[0]
        self.assertEqual((stop.linear.x, stop.angular.z), (0.0, 0.0))
        self.assertEqual(b._enqueue.call_args.args[1]["state"], "SUCCEEDED")
        self.assertIsNone(b._home_reverse_timer)

    def test_closed_loop_reverse_stops_on_cancel_and_estop(self):
        for flag in ("cancel", "estop"):
            self.setUp()
            b = self._closed_loop()
            self._pose(0.80, 0.06, 3.14)
            b._send_navigation_goal(b._navigation_command)
            self._pose(0.30, 0.0, 0.0)
            self._finish()
            self._pose(0.30, 0.0, 0.0)
            self._tick()
            if flag == "cancel":
                b._cancel_requested = True
            else:
                b._latest_hardware_status = {"emergency_stop": True}
            self._tick()
            stop = b.cmd_vel_nav_pub.publish.call_args.args[0]
            self.assertEqual((stop.linear.x, stop.angular.z), (0.0, 0.0), flag)
            self.assertIsNone(b._home_reverse_timer, flag)
            self.assertEqual(b._enqueue.call_args.args[1]["state"], "CANCELLED", flag)
            self.assertEqual(b.nav_client.send_goal_async.call_count, 1, flag)  # no fallback

    def test_nose_to_wall_departure_reverses_straight_then_sends_goal(self):
        from types import SimpleNamespace as NS
        from web_bridge.departure import DepartureConfig

        b = self._closed_loop()
        b.depart_cfg = DepartureConfig(enabled=True).validate()

        def scan(front):
            ranges = [front if (i <= 30 or i >= 330) else 2.0 for i in range(360)]
            return NS(ranges=ranges, angle_min=0.0, angle_increment=math.radians(1.0),
                      range_min=0.02, range_max=12.0)

        b._navigation_command = {"id": 21, "x": 0.82, "y": -0.82, "yaw": 0.0}
        b._depart_scan_callback(scan(0.222))  # field case: HOME, nose 1 cm from the wall
        self._pose(-0.018, -0.027, 2.83)       # departure start pose
        b._send_navigation_goal(b._navigation_command)
        b.nav_client.send_goal_async.assert_not_called()
        self._pose(-0.018, -0.027, 2.83)
        self._tick()
        twist = b.cmd_vel_nav_pub.publish.call_args.args[0]
        self.assertEqual((twist.linear.x, twist.angular.z), (-0.18, 0.0))
        b._depart_scan_callback(scan(0.37))
        self._pose(0.08, -0.06, 2.83)
        self._tick()
        stop = b.cmd_vel_nav_pub.publish.call_args.args[0]
        self.assertEqual((stop.linear.x, stop.angular.z), (0.0, 0.0))
        self.assertIsNone(b._depart_timer)
        goal = b.nav_client.send_goal_async.call_args.args[0]
        self.assertAlmostEqual(goal.pose.pose.position.x, 0.82)

    def test_departure_cancel_reports_cancelled_without_goal(self):
        from types import SimpleNamespace as NS
        from web_bridge.departure import DepartureConfig

        b = self._closed_loop()
        b.depart_cfg = DepartureConfig(enabled=True).validate()
        ranges = [0.22 if (i <= 30 or i >= 330) else 2.0 for i in range(360)]
        b._depart_scan_callback(NS(ranges=ranges, angle_min=0.0, angle_increment=math.radians(1.0),
                                   range_min=0.02, range_max=12.0))
        b._navigation_command = {"id": 22, "x": 0.82, "y": -0.82, "yaw": 0.0}
        self._pose(0.0, 0.0, 3.1)
        b._send_navigation_goal(b._navigation_command)
        b._cancel_requested = True
        self._tick()
        self.assertEqual(b._enqueue.call_args.args[1]["state"], "CANCELLED")
        b.nav_client.send_goal_async.assert_not_called()

    def test_non_home_goal_is_plain_navigate_to_pose(self):
        self.bridge._navigation_command = {"id": 12, "x": 0.80, "y": 0.06, "yaw": 0.0}
        self.bridge._send_navigation_goal(self.bridge._navigation_command)
        self.assertIsNone(self.bridge._home_seq)
        goal = self.bridge.nav_client.send_goal_async.call_args.args[0]
        self.assertAlmostEqual(goal.pose.pose.position.x, 0.80)



@unittest.skipIf(WebBridge is None, "Requires sourced ROS 2 environment")
class ArrivalMeasurementTest(unittest.TestCase):
    """SUCCEEDED waits (timer, no blocking) for a still robot, then posts both snapshots."""

    def setUp(self):
        import time as _time
        from web_bridge.measurement import MapOdomHistory

        b = WebBridge.__new__(WebBridge)
        b._navigation_command = {"id": 21}
        b._navigation_goal_handle = None
        b._navigation_state = "NAVIGATING"
        b._navigation_feedback = {"navigation_time": 12.5, "number_of_recoveries": 0}
        b._cancel_requested = False
        b._cancel_in_flight = False
        b._home_seq = None
        b._home_started = None
        b._enqueue = Mock()
        b.get_logger = Mock()
        b.get_clock = Mock()
        b.get_clock.return_value.now.return_value.nanoseconds = 5_000_000_000
        b.robot_base_frame = "base_link"
        b._arrival_measurement = True
        b._arrival_timer = None
        b._run_config = {"USE_EKF": "0"}
        b._map_odom_history = MapOdomHistory()
        now = _time.monotonic()
        b._map_odom_history.add(now - 1.5, (0.0, 0.0, 0.0))
        b._map_odom_history.add(now - 0.5, (0.02, 0.0, 0.0))
        self.frames = {"base_link": (1.08, 0.66, 1.5), "odom": (0.02, 0.0, 0.0)}
        b._lookup_frame_pose = lambda frame, stamp=None: self.frames.get(frame)

        def lookup_stamped(target, source):
            # map->odom future-stamped 0.5 s ahead of odom->base_link, as slam_toolbox does.
            from web_bridge.measurement import se2_compose, se2_inverse
            if (target, source) == ("map", "odom"):
                return self.frames["odom"], 100.5
            if (target, source) == ("odom", "base_link"):
                return se2_compose(se2_inverse(self.frames["odom"]), self.frames["base_link"]), 100.0
            return None, None

        b._lookup_transform_stamped = lookup_stamped
        b.map_frame = "map"
        b._latest_odom = {"linear_mps": 0.16, "angular_radps": 0.0}
        b._last_odom = now
        self.timers = []

        def create_timer(period, callback, clock=None):
            timer = Mock(callback=callback)
            self.timers.append(timer)
            return timer

        b.create_timer = create_timer
        b.destroy_timer = Mock()
        self.bridge = b

    def finish(self, status):
        future = Future()
        future.set_result(SimpleNamespace(status=status, result=SimpleNamespace(error_code=0, error_msg="")))
        self.bridge._result_callback(future, 21)

    def test_succeeded_waits_for_settle_then_posts_both_snapshots(self):
        import time as _time

        b = self.bridge
        self.finish(GoalStatus.STATUS_SUCCEEDED)
        b._enqueue.assert_not_called()  # terminal held back until settled
        self.assertEqual(len(self.timers), 1)
        self.frames.update({"base_link": (1.10, 0.69, 1.52), "odom": (0.02, 0.03, 0.0)})
        b._latest_odom = {"linear_mps": 0.0, "angular_radps": 0.0}
        end = _time.monotonic() + 0.7
        while b._enqueue.call_count == 0 and _time.monotonic() < end:
            b._last_odom = _time.monotonic()
            self.timers[-1].callback()
            _time.sleep(0.05)
        payload = b._enqueue.call_args.args[1]
        self.assertEqual(payload["state"], "SUCCEEDED")
        arrival = payload["arrival"]
        for key, value in {"x": 1.08, "y": 0.66, "yaw": 1.5}.items():
            self.assertAlmostEqual(arrival["succ"]["pose"][key], value, places=9)
        self.assertAlmostEqual(arrival["succ"]["vx"], 0.16)
        self.assertAlmostEqual(arrival["settled"]["pose"]["x"], 1.10, places=9)
        self.assertEqual(arrival["tf_pose_source"], "composed")
        self.assertAlmostEqual(arrival["map_odom_stamp_lead_s"], 0.5)
        self.assertAlmostEqual(arrival["last_map_odom_corr_age_s"], 0.5, delta=0.1)
        self.assertLessEqual(arrival["decomp_residual_cm"], 1e-6)
        self.assertFalse(arrival["settle_timeout"])
        self.assertGreaterEqual(arrival["settle_s"], 0.5)
        self.assertAlmostEqual(arrival["map_odom_jump_cm"], 3.0, places=6)
        self.assertAlmostEqual(arrival["map_odom_drift_2s_cm"], 2.0, places=6)
        self.assertEqual(arrival["run_config"]["USE_EKF"], "0")
        self.assertIsNone(b._navigation_command)
        self.assertIsNone(b._arrival_timer)

    def test_failed_posts_immediately_with_succ_snapshot_only(self):
        self.finish(GoalStatus.STATUS_ABORTED)
        payload = self.bridge._enqueue.call_args.args[1]
        self.assertEqual(payload["state"], "FAILED")
        self.assertIsNone(payload["arrival"]["settled"])
        self.assertAlmostEqual(payload["arrival"]["succ"]["pose"]["x"], 1.08, places=9)
        self.assertEqual(self.timers, [])

    def test_disabled_measurement_keeps_old_payload(self):
        self.bridge._arrival_measurement = False
        self.finish(GoalStatus.STATUS_SUCCEEDED)
        self.assertNotIn("arrival", self.bridge._enqueue.call_args.args[1])


if __name__ == "__main__":
    unittest.main()
