"""Real pyserial over Linux PTY + ROS topics. No physical motors are connected."""

import os
from queue import Queue
import time
import unittest
from unittest.mock import patch

import pytest

try:
    import pty
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from std_msgs.msg import Bool
    from tf2_msgs.msg import TFMessage
except ImportError:
    pytest.skip("pty and ROS2 Jazzy packages required for hardware node tests", allow_module_level=True)

from amr_hardware.node import HardwareBridgeNode


class HardwareNodeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = Context()
        # Never exercise /cmd_vel in the simulation/default domain.
        rclpy.init(context=cls.context, domain_id=101 + os.getpid() % 80)

    @classmethod
    def tearDownClass(cls):
        cls.context.shutdown()

    def drain(self):
        try:
            while True:
                self.writes += os.read(self.master, 4096).decode("ascii")
        except BlockingIOError:
            pass

    def spin_until(self, predicate, timeout=8.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.01)
            self.drain()
            if predicate():
                return True
        return False

    def setUp(self):
        self.master, self.slave = pty.openpty()
        os.set_blocking(self.master, False)
        self.writes = ""
        self.node = HardwareBridgeNode(context=self.context, parameter_overrides=[
            Parameter("serial_port", value=os.ttyname(self.slave)),
            Parameter("cmd_vel_timeout", value=0.3),
            Parameter("encoder_timeout", value=5.0),
            Parameter("wheel_radius", value=0.1),
            Parameter("wheel_separation", value=0.5),
            Parameter("encoder_ticks_per_revolution", value=100.0),
        ])
        self.probe = rclpy.create_node("hardware_test_probe", context=self.context)
        self.odom, self.status, self.tf = [], [], []
        self.probe.create_subscription(Odometry, "/odom", self.odom.append, 10)
        self.probe.create_subscription(
            DiagnosticArray, "/hardware/status", self.status.append, 10,
        )
        self.probe.create_subscription(TFMessage, "/tf", self.tf.append, 10)
        self.cmd = self.probe.create_publisher(Twist, "/cmd_vel", 1)
        self.estop = self.probe.create_publisher(Bool, "/hardware/emergency_stop", 10)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.executor.add_node(self.probe)
        self.assertTrue(self.spin_until(
            lambda: self.cmd.get_subscription_count() == 1
            and self.estop.get_subscription_count() == 1
            and self.node.odom_publisher.get_subscription_count() == 1
        ))

    def tearDown(self):
        self.node.shutdown_hardware()
        self.executor.shutdown()
        self.node.destroy_node()
        self.probe.destroy_node()
        os.close(self.master)
        os.close(self.slave)

    def feedback(self, line=None):
        if line is None:
            line = (b"ENC,99,1,0,0,1000\nENC,99,2,0,0,1050\n"
                    b"ENC,99,3,0,0,1100\n")
        os.write(self.master, line)
        self.assertTrue(self.spin_until(lambda: self.node.last_encoder_time is not None))

    def arm(self):
        self.feedback()
        self.estop.publish(Bool(data=False))
        if not self.node.calibrated_vel:
            self.assertTrue(
                self.spin_until(
                    lambda: self.node._estop_release_pending and self.node._diag_query is not None
                )
            )
            seq = self.node._diag_query
            os.write(
                self.master,
                f"DIAG,{seq},0,NONE,0,0,0,NONE,1,0,0,0\n".encode("ascii"),
            )
        self.assertTrue(self.spin_until(lambda: not self.node.safety.emergency_stop))

    def send_velocity(self):
        message = Twist()
        message.linear.x, message.angular.z = 0.1, 0.2
        self.cmd.publish(message)
        self.assertTrue(self.spin_until(lambda: "VEL," in self.writes))

    def test_serial_to_odom_and_real_tf_watchdog_estop(self):
        self.arm()
        self.send_velocity()
        self.assertIn(",0.050000,0.150000\n", self.writes)
        os.write(self.master, b"ENC,99,4,100,")
        self.node._read_serial()
        self.assertEqual(self.node.malformed_packets, 0)
        os.write(self.master, b"-100,2000\n")
        self.assertTrue(self.spin_until(lambda: bool(self.odom) and bool(self.tf)))
        self.assertGreater(self.odom[-1].pose.pose.position.x, 0.0)
        self.assertAlmostEqual(self.odom[-1].pose.pose.position.x, 0.2 * 3.141592653589793)
        self.assertAlmostEqual(self.odom[-1].pose.pose.position.y, 0.0)
        self.assertAlmostEqual(self.odom[-1].pose.pose.orientation.z, 0.0)
        self.assertAlmostEqual(self.odom[-1].pose.pose.orientation.w, 1.0)
        self.assertAlmostEqual(self.node.odometry.yaw, 0.0)
        transform = self.tf[-1].transforms[0]
        self.assertEqual(transform.header.frame_id, "odom")
        self.assertEqual(transform.child_frame_id, "base_link")
        self.assertAlmostEqual(transform.transform.translation.x, self.odom[-1].pose.pose.position.x)
        self.assertAlmostEqual(transform.transform.translation.y, 0.0)
        self.assertAlmostEqual(transform.transform.rotation.z, 0.0)
        self.assertAlmostEqual(transform.transform.rotation.w, 1.0)
        self.assertEqual(transform.header.stamp, self.odom[-1].header.stamp)
        self.assertTrue(self.spin_until(lambda: not self.node.safety.motion_command_active))
        self.assertTrue(self.writes.splitlines()[-1].startswith("STOP,"))
        self.estop.publish(Bool(data=True))
        self.assertTrue(self.spin_until(lambda: self.node.safety.emergency_stop))
        self.writes = ""
        self.node._on_cmd_vel(Twist())
        self.drain()
        self.assertNotIn("VEL,", self.writes)
        self.assertTrue(self.spin_until(lambda: any(
            value.key == "emergency_stop" and value.value == "true"
            for msg in self.status for value in msg.status[0].values
        )))

    def test_reconnect_and_reset_latch_stop_preserve_pose(self):
        self.arm()
        self.feedback(b"ENC,99,4,10,-10,2000\n")
        self.assertTrue(self.spin_until(lambda: bool(self.odom)))
        x = self.node.odometry.x
        self.assertGreater(x, 0.0)
        self.assertAlmostEqual(self.node.odometry.yaw, 0.0)
        os.write(self.master, b"ENC,100,1,0,0,10\n")
        self.assertTrue(self.spin_until(lambda: self.node.safety.emergency_stop))
        self.assertEqual(self.node.odometry.x, x)
        self.assertIn("reset", self.node.fault_reason)
        self.node._disconnect("test cable removal")
        self.node._connect()
        self.assertIsNotNone(self.node.connection)
        self.assertTrue(self.node.safety.emergency_stop)
        self.assertIsNone(self.node.last_encoder_time)
        self.node._on_emergency_stop(Bool(data=False))
        self.assertTrue(self.node.safety.emergency_stop)
        self.arm()
        self.send_velocity()
        self.assertEqual(self.node.odometry.x, x)

    def test_calibrated_vel_does_not_replay_after_bridge_reconnect(self):
        self.node._disconnect("switch to calibrated VEL")
        self.node.calibrated_vel=True
        self.node._connect()
        self.arm()
        self.writes=""
        self.drain()
        self.assertNotIn(",0\n",self.writes)
        command=Twist()
        command.linear.x=.10
        self.node._on_cmd_vel(command)
        seq=self.node._cal_query
        self.drain()
        self.assertIn(",0,PROD\n",self.writes)
        self.assertNotIn("\nVEL,",self.writes)
        frame=f"CAL_VEL,{seq},READY,0,0,NONE,12.4,0,0,OFF,0,0,0,0,0,0,OFF,0,0,0,0,0,0,0\n"
        os.write(self.master,frame.encode("ascii"))
        self.assertTrue(self.spin_until(lambda:self.node._cal_gate=="READY"))
        self.node._on_cmd_vel(command)
        self.drain()
        self.assertIn(",0.100000,0.100000\n",self.writes)
        self.node._disconnect("test cable removal")
        self.node._connect()
        self.feedback()
        self.drain();self.writes=""
        self.node._on_cmd_vel(command)
        self.drain()
        self.assertTrue(self.node.safety.emergency_stop)
        self.assertNotIn("VEL,",self.writes)
        self.assertNotIn(",0,PROD\n",self.writes)

    def test_malformed_feedback_timeout_and_duplicate_packets(self):
        self.arm()
        old_time = self.node.last_encoder_time
        os.write(self.master, b"ENC,99,1,0,0,1000\n")
        self.assertTrue(self.spin_until(lambda: self.node.reader.duplicate_total == 1))
        self.assertEqual(self.node.last_encoder_time, old_time)
        os.write(self.master, b"invalid\n" * self.node.max_malformed_packets)
        self.assertTrue(self.spin_until(lambda: self.node.connection is None))
        self.assertTrue(self.node.safety.emergency_stop)
        self.assertIn("malformed", self.node.connection_error)
        self.node._connect()
        self.feedback()
        self.node.reader.last_valid_time = time.monotonic() - 6
        self.node._watchdog()
        self.assertTrue(self.node.safety.emergency_stop)
        self.assertIn("encoder timeout", self.node.fault_reason)
        self.assertEqual(self.node.encoder_timeout_total, 1)

    def test_startup_sync_and_executor_backlog_publish_once(self):
        os.write(self.master, b"partial startup\nboot banner\nENC,99,1,0,0,1000\n"
                              b"ENC,99,2,0,0,1050\nENC,99,3,0,0,1100\n")
        self.assertTrue(self.spin_until(lambda: self.node.last_packet is not None))
        self.assertEqual(self.node.startup_rejected_total + self.node.reader.startup_rejected_total, 2)
        self.assertTrue(self.node.safety.emergency_stop)
        baseline = len(self.odom)
        for sequence in range(4, 28):
            count = (sequence - 3) * 10
            os.write(self.master, f"ENC,99,{sequence},{count},{-count},{1000 + (sequence - 1) * 50}\n".encode())
            time.sleep(0.05)  # The ROS executor is intentionally not spun for 1.2 seconds.
        before_spin_ns = self.node.get_clock().now().nanoseconds
        self.assertTrue(self.spin_until(lambda: len(self.odom) > baseline and bool(self.tf)))
        self.assertEqual(len(self.odom) - baseline, 1)
        self.assertGreater(self.odom[-1].pose.pose.position.x, 0.0)
        self.assertAlmostEqual(self.odom[-1].pose.pose.position.x,
                               240 / 100 * 2 * 3.141592653589793 * 0.1)
        self.assertAlmostEqual(self.odom[-1].pose.pose.position.y, 0.0)
        self.assertAlmostEqual(self.odom[-1].pose.pose.orientation.z, 0.0)
        self.assertAlmostEqual(self.odom[-1].pose.pose.orientation.w, 1.0)
        self.assertAlmostEqual(self.node.odometry.yaw, 0.0)
        self.assertEqual(self.odom[-1].header.stamp, self.tf[-1].transforms[0].header.stamp)
        stamp = self.odom[-1].header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        self.assertLess(abs(stamp_ns - before_spin_ns), 500_000_000)
        self.assertGreaterEqual(self.node.reader.max_packet_backlog, 24)
        self.assertTrue(self.node.safety.emergency_stop)

    def test_queue_overflow_latches_stop_without_velocity(self):
        self.node.reader.events = Queue(maxsize=1)
        self.drain()
        self.writes = ""
        os.write(self.master, b"ENC,99,1,0,0,1000\nENC,99,2,0,0,1050\n"
                              b"ENC,99,3,0,0,1100\nENC,99,4,10,-10,1150\n")
        deadline = time.monotonic() + 2
        while not self.node._reader_fault_event.is_set() and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertTrue(self.node._reader_fault_event.is_set())
        self.drain()
        self.assertIn("STOP,", self.writes)
        self.assertIn("ESTOP,", self.writes)
        self.assertNotIn("VEL,", self.writes)
        self.node._read_serial()
        self.assertTrue(self.node.safety.emergency_stop)
        self.assertIsNone(self.node.connection)

    def test_failed_connect_short_write_nonfinite_and_shutdown(self):
        self.node._disconnect("test")
        with patch("amr_hardware.node.serial.Serial", side_effect=OSError("missing")):
            self.node._connect()
        self.assertIsNone(self.node.connection)
        self.node._connect()
        self.arm()
        message = Twist()
        message.linear.x = float("nan")
        self.node._on_cmd_vel(message)
        self.assertTrue(self.node.safety.emergency_stop)
        with patch.object(self.node.connection, "write", return_value=0):
            self.node._send_stop()
        self.assertIsNone(self.node.connection)
        self.node._connect()
        self.node.shutdown_hardware()
        self.drain()
        self.assertIsNone(self.node.connection)
        self.assertTrue(self.node.safety.emergency_stop)
        lines = self.writes.splitlines()
        self.assertTrue(lines[-2].startswith("STOP,"))
        self.assertTrue(lines[-1].startswith("ESTOP,") and lines[-1].endswith(",1"))


if __name__ == "__main__":
    unittest.main()
