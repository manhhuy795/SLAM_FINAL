"""Offline gates for the read-only Pi 5 acceptance checks."""

import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
import sys


spec = importlib.util.spec_from_file_location(
    "pi5_verify", Path(__file__).parents[1] / "scripts" / "pi5_verify.py")
verify = importlib.util.module_from_spec(spec)
spec.loader.exec_module(verify)


class Pi5VerifyTest(unittest.TestCase):
    def test_raw_sync_keeps_startup_noise_separate(self):
        class FakeSerial:
            def __init__(self, *args, **kwargs):
                self.chunks = [b"startup\n"] + [
                    f"ENC,7,{i},0,0,{i * 50}\n".encode("ascii") for i in range(1, 101)]

            def __enter__(self):
                return self

            def __exit__(self, *args):
                pass

            def read(self, size):
                return self.chunks.pop(0) if self.chunks else b""

        ticks = iter(range(0, 2_000_000_000, 25_000_000))
        with TemporaryDirectory() as directory, \
                patch.dict(sys.modules, {"serial": SimpleNamespace(
                    Serial=FakeSerial, SerialException=Exception)}), \
                patch.object(verify.time, "monotonic_ns", side_effect=lambda: next(ticks)):
            args = SimpleNamespace(serial="/dev/fake", duration=1, output=Path(directory))
            self.assertEqual(verify.run_raw(args), 0)
            result = json.loads((Path(directory) / "summary.json").read_text())
            self.assertEqual(result["startup_rejected"], 1)
            self.assertEqual(result["malformed"], 0)

    def test_raw_requires_fresh_complete_20hz_stream(self):
        result = dict(valid=6000, malformed=0, sequence_missing=0, duplicate=0,
                      boot_change=0, mcu_timestamp_invalid=0,
                      max_host_gap_ms=51, median_mcu_period_ms=50)
        self.assertEqual(verify.raw_failures(result, 300), [])
        result.update(malformed=1, sequence_missing=2, max_host_gap_ms=900)
        self.assertEqual(set(verify.raw_failures(result, 300)), {
            "malformed ENC after sync", "missing sequence", "host gap >= 0.5 s"})

    def test_ros_rejects_timeout_and_false_estop(self):
        result = dict(odom_count=6000, max_odom_gap_ms=51, max_stamp_gap_ms=50,
                      tf_matching_odom=6000, status_count=600, offline_count=0,
                      unsafe_count=0, strict_malformed_max=0, encoder_timeout_max=0,
                      sequence_gap_max=0, boot_change_max=0, max_serial_gap_ms=52,
                      control_publishers_max=0, source_mismatch_count=0,
                      last_status={"last_fault_time": "none"})
        self.assertEqual(verify.ros_failures(result, 300), [])
        result.update(encoder_timeout_max=1, unsafe_count=1)
        self.assertIn("encoder timeout", verify.ros_failures(result, 300))
        self.assertIn("E-STOP inactive or wheel target nonzero",
                      verify.ros_failures(result, 300))

    def _write_config(self, directory, **overrides):
        import yaml

        params = {
            "serial_port": "/dev/ttyAMA2",
            "baudrate": 115200,
            "encoder_ticks_per_revolution": 897.475,
            "left_encoder_ticks_per_revolution": 899.95,
            "right_encoder_ticks_per_revolution": 895.0,
            "gear_ratio": 1.0,
            "left_encoder_sign": 1,
            "right_encoder_sign": -1,
            "wheel_radius": 0.0325,
            "wheel_separation": 0.25,
            "cmd_vel_timeout": 0.5,
            "encoder_timeout": 0.5,
        }
        params.update(overrides)
        cfg_path = Path(directory) / "hardware_test.yaml"
        cfg_path.write_text(
            yaml.safe_dump({"amr_hardware": {"ros__parameters": params}}),
            encoding="utf-8",
        )
        return cfg_path

    def test_valid_repository_config_and_prepare_script_no_rstrip(self):
        pkg_root = Path(__file__).parents[1]
        repo_cfg = pkg_root / "config" / "hardware.yaml"
        params = verify.validate_hardware_config(repo_cfg, expected_serial="/dev/ttyAMA2")
        self.assertEqual(params["serial_port"], "/dev/ttyAMA2")
        self.assertEqual(params["baudrate"], 115200)
        self.assertEqual(params["encoder_ticks_per_revolution"], 897.475)
        self.assertEqual(params["left_encoder_ticks_per_revolution"], 899.95)
        self.assertEqual(params["right_encoder_ticks_per_revolution"], 895.0)
        self.assertEqual(params["gear_ratio"], 1.0)
        self.assertEqual(params["left_encoder_sign"], 1)
        self.assertEqual(params["right_encoder_sign"], -1)

        prepare_sh = (pkg_root / "scripts" / "pi5_prepare.sh").read_text(encoding="utf-8")
        self.assertNotIn("rstrip", prepare_sh)
        self.assertIn("pi5_verify.py", prepare_sh)

    def test_config_rejects_wrong_cpr_including_trailing_zero_values(self):
        with TemporaryDirectory() as directory:
            for bad_cpr in (9370.0, 937000.0, 9370, 893.0, 600.0, 0.0, -937.0,
                            "937.0", "937", True, False, None, float("nan"),
                            float("inf"), float("-inf")):
                with self.subTest(bad_cpr=bad_cpr):
                    cfg = self._write_config(
                        directory, encoder_ticks_per_revolution=bad_cpr
                    )
                    with self.assertRaises(ValueError):
                        verify.validate_hardware_config(cfg)

    def test_config_rejects_swapped_wheel_cpr_and_second_gear_ratio(self):
        with TemporaryDirectory() as directory:
            for overrides in ({"left_encoder_ticks_per_revolution": 895.0,
                               "right_encoder_ticks_per_revolution": 899.95}, {"gear_ratio": 46.0}):
                with self.subTest(overrides=overrides), self.assertRaises(ValueError):
                    verify.validate_hardware_config(self._write_config(directory, **overrides))

    def test_config_rejects_wrong_encoder_signs_and_types(self):
        with TemporaryDirectory() as directory:
            for bad_left in (-1, 0, 2, 10, 1.0, "1", True, False, None):
                with self.subTest(bad_left=bad_left):
                    cfg = self._write_config(directory, left_encoder_sign=bad_left)
                    with self.assertRaises(ValueError):
                        verify.validate_hardware_config(cfg)

            for bad_right in (1, 0, -2, -10, -1.0, "-1", True, False, None):
                with self.subTest(bad_right=bad_right):
                    cfg = self._write_config(directory, right_encoder_sign=bad_right)
                    with self.assertRaises(ValueError):
                        verify.validate_hardware_config(cfg)

    def test_config_rejects_wrong_uart_port_baudrate_and_geometry(self):
        with TemporaryDirectory() as directory:
            for bad_port in ("/dev/ttyACM0", "/dev/ttyUSB0", "/dev/ttyAMA0",
                             "/dev/ttyS0", "", 123, True, None):
                with self.subTest(bad_port=bad_port):
                    cfg = self._write_config(directory, serial_port=bad_port)
                    with self.assertRaises(ValueError):
                        verify.validate_hardware_config(cfg)

            for key, bad_val in (
                ("baudrate", 9600),
                ("baudrate", 115200.0),
                ("baudrate", "115200"),
                ("baudrate", True),
                ("wheel_radius", 0.325),
                ("wheel_radius", "0.0325"),
                ("wheel_radius", float("nan")),
                ("wheel_separation", 2.5),
                ("wheel_separation", True),
                ("cmd_vel_timeout", 5.0),
                ("cmd_vel_timeout", 0.05),
                ("encoder_timeout", 5.0),
                ("encoder_timeout", False),
                ("calibrated_vel", True),
                ("calibrated_vel", "false"),
            ):
                with self.subTest(key=key, bad_val=bad_val):
                    cfg = self._write_config(directory, **{key: bad_val})
                    with self.assertRaises(ValueError):
                        verify.validate_hardware_config(cfg)

    def test_resolve_pi_config_priority(self):
        with TemporaryDirectory() as directory:
            pkg = Path(directory)
            (pkg / "config").mkdir()
            default_cfg = pkg / "config" / "hardware.yaml"
            default_cfg.write_text("amr_hardware: {}\n", encoding="utf-8")
            self.assertEqual(verify.resolve_pi_config(pkg), default_cfg)

            pi_cfg = pkg / "config" / "hardware_pi.yaml"
            pi_cfg.write_text("amr_hardware: {}\n", encoding="utf-8")
            self.assertEqual(verify.resolve_pi_config(pkg), pi_cfg)

            explicit = pkg / "custom.yaml"
            self.assertEqual(verify.resolve_pi_config(pkg, explicit), explicit)

    def _make_dummy_package(self, pkg_dir: Path, marker="v1"):
        (pkg_dir / "amr_hardware").mkdir(parents=True, exist_ok=True)
        (pkg_dir / "config").mkdir(parents=True, exist_ok=True)
        (pkg_dir / "package.xml").write_text(
            "<package><name>amr_hardware</name></package>\n", encoding="utf-8"
        )
        (pkg_dir / "setup.py").write_text(f"# setup {marker}\n", encoding="utf-8")
        (pkg_dir / "amr_hardware" / "node.py").write_text(
            f"VERSION = {marker!r}\n", encoding="utf-8"
        )
        (pkg_dir / "config" / "hardware_pi.yaml").write_text(
            f"# pi config {marker}\n", encoding="utf-8"
        )

    def test_backup_and_rollback_safety_and_repeatable_restore(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            pkg_dir = root / "ros2_ws" / "src" / "amr_hardware"
            backup_root = root / "backups"
            self._make_dummy_package(pkg_dir, marker="original_pi")

            # Reject backup root inside package_dir
            with self.assertRaises(ValueError):
                verify.create_package_backup(pkg_dir, pkg_dir / "nested_backup")

            # Create valid backup outside package_dir
            backup_path = verify.create_package_backup(pkg_dir, backup_root)
            self.assertTrue((backup_path / "package.xml").is_file())

            # Simulate bad deployment modifying node.py
            (pkg_dir / "amr_hardware" / "node.py").write_text(
                "VERSION = 'broken_deploy_1'\n", encoding="utf-8"
            )

            # Missing backup directory must fail and preserve current package
            with self.assertRaises(ValueError):
                verify.rollback_package(pkg_dir, backup_dir=root / "nonexistent_bkp")
            self.assertIn(
                "broken_deploy_1",
                (pkg_dir / "amr_hardware" / "node.py").read_text(encoding="utf-8"),
            )

            # Backup missing package.xml must fail and preserve current package
            invalid_bkp = root / "invalid_bkp"
            invalid_bkp.mkdir()
            with self.assertRaises(ValueError):
                verify.rollback_package(pkg_dir, backup_dir=invalid_bkp)
            self.assertIn(
                "broken_deploy_1",
                (pkg_dir / "amr_hardware" / "node.py").read_text(encoding="utf-8"),
            )

            # Simulated swap error must restore pre-rollback package
            real_replace = verify.os.replace
            calls = []

            def fail_second_replace(src, dst):
                calls.append((src, dst))
                if len(calls) == 2:
                    raise OSError("simulated rename failure")
                return real_replace(src, dst)

            with patch.object(verify.os, "replace", side_effect=fail_second_replace):
                with self.assertRaises(OSError):
                    verify.rollback_package(pkg_dir, backup_dir=backup_path)
            self.assertTrue((pkg_dir / "package.xml").is_file())
            self.assertIn(
                "broken_deploy_1",
                (pkg_dir / "amr_hardware" / "node.py").read_text(encoding="utf-8"),
            )

            # Rollback #1 succeeds
            verify.rollback_package(pkg_dir, backup_dir=backup_path)
            self.assertIn(
                "original_pi",
                (pkg_dir / "amr_hardware" / "node.py").read_text(encoding="utf-8"),
            )
            self.assertIn(
                "original_pi",
                (pkg_dir / "config" / "hardware_pi.yaml").read_text(encoding="utf-8"),
            )

            # Modify again and test Rollback #2 via backup_root pointer (multiple rollbacks)
            (pkg_dir / "amr_hardware" / "node.py").write_text(
                "VERSION = 'broken_deploy_2'\n", encoding="utf-8"
            )
            verify.rollback_package(pkg_dir, backup_root=backup_root)
            self.assertIn(
                "original_pi",
                (pkg_dir / "amr_hardware" / "node.py").read_text(encoding="utf-8"),
            )

    def test_monitored_control_topics_match_deployment_docs_and_detect_unauthorized_publishers(self):
        from types import ModuleType

        pkg_root = Path(__file__).parents[1]
        deploy_doc = (pkg_root / "PI5_DEPLOYMENT.md").read_text(encoding="utf-8")
        self.assertIn(verify.ISOLATED_CMD_VEL_TOPIC, deploy_doc)
        self.assertIn(verify.ISOLATED_ESTOP_TOPIC, deploy_doc)
        self.assertNotIn("/pi5_isolated_cmd_vel", deploy_doc)
        self.assertNotIn("/pi5_isolated_estop", deploy_doc)

        for forbidden_topic in verify.MONITORED_CONTROL_TOPICS:
            with self.subTest(forbidden_topic=forbidden_topic), TemporaryDirectory() as directory:
                self.assertEqual(
                    verify.max_control_publishers(
                        lambda t: 1 if t == forbidden_topic else 0
                    ),
                    1,
                )

                class FakeMonitorNode:
                    def __init__(self, name):
                        self.callbacks = {}

                    def create_subscription(self, msg_type, topic, cb, qos):
                        self.callbacks[topic] = cb

                    def count_publishers(self, topic):
                        return 1 if topic == forbidden_topic else 0

                    def get_publishers_info_by_topic(self, topic):
                        return [SimpleNamespace(node_name="amr_hardware")]

                    def destroy_node(self):
                        pass

                status_msg = SimpleNamespace(
                    status=[
                        SimpleNamespace(
                            name="amr_hardware/base",
                            values=[
                                SimpleNamespace(key="serial_connected", value="true"),
                                SimpleNamespace(key="encoder_online", value="true"),
                                SimpleNamespace(key="emergency_stop", value="true"),
                                SimpleNamespace(key="left_target_mps", value="0.000000"),
                                SimpleNamespace(key="right_target_mps", value="0.000000"),
                                SimpleNamespace(key="last_fault_time", value="none"),
                            ],
                        )
                    ]
                )

                def fake_spin_once(node, timeout_sec=0.1):
                    node.callbacks["/hardware/status"](status_msg)

                stubs = {
                    "rclpy": ModuleType("rclpy"),
                    "rclpy.node": ModuleType("rclpy.node"),
                    "diagnostic_msgs": ModuleType("diagnostic_msgs"),
                    "diagnostic_msgs.msg": ModuleType("diagnostic_msgs.msg"),
                    "nav_msgs": ModuleType("nav_msgs"),
                    "nav_msgs.msg": ModuleType("nav_msgs.msg"),
                    "tf2_msgs": ModuleType("tf2_msgs"),
                    "tf2_msgs.msg": ModuleType("tf2_msgs.msg"),
                }
                stubs["rclpy"].init = lambda: None
                stubs["rclpy"].shutdown = lambda: None
                stubs["rclpy"].spin_once = fake_spin_once
                stubs["rclpy.node"].Node = FakeMonitorNode
                stubs["diagnostic_msgs.msg"].DiagnosticArray = object
                stubs["nav_msgs.msg"].Odometry = object
                stubs["tf2_msgs.msg"].TFMessage = object

                with patch.dict(sys.modules, stubs):
                    args = SimpleNamespace(duration=1, output=Path(directory))
                    rc = verify.run_ros(args)
                self.assertEqual(rc, 1)
                summary = json.loads((Path(directory) / "summary.json").read_text(encoding="utf-8"))
                self.assertFalse(summary["pass"])
                self.assertEqual(summary["control_publishers_max"], 1)
                self.assertIn("control publisher present", summary["failures"])

    def test_calibratable_geometry_ranges_allowed_while_safety_and_profile_locked(self):
        with TemporaryDirectory() as directory:
            for radius in (0.020, 0.0318, 0.0325, 0.0342, 0.050):
                for separation in (0.15, 0.244, 0.25, 0.262, 0.40):
                    with self.subTest(radius=radius, separation=separation):
                        cfg = self._write_config(
                            directory,
                            wheel_radius=radius,
                            wheel_separation=separation,
                            gear_ratio=1.0,
                            max_linear_velocity=0.20,
                            max_wheel_velocity=0.30,
                        )
                        params = verify.validate_hardware_config(cfg)
                        self.assertEqual(params["wheel_radius"], radius)
                        self.assertEqual(params["wheel_separation"], separation)

            for key, out_of_range in (
                ("wheel_radius", 0.019),
                ("wheel_radius", 0.051),
                ("wheel_separation", 0.14),
                ("wheel_separation", 0.41),
                ("max_wheel_velocity", 0.36),
                ("max_linear_velocity", 0.40),
                ("cmd_vel_timeout", 0.51),
                ("encoder_timeout", 0.51),
            ):
                with self.subTest(key=key, out_of_range=out_of_range):
                    cfg = self._write_config(directory, **{key: out_of_range})
                    with self.assertRaises(ValueError):
                        verify.validate_hardware_config(cfg)

    def test_smoke_vs_reliability_raw_and_ros_thresholds(self):
        # Raw: 1 dropped packet, 1 malformed line, slight rate/period jitter in 30s smoke test -> WARN, not FAIL
        raw_sample = dict(
            valid=560,
            startup_rejected=2,
            malformed=1,
            sequence_missing=1,
            duplicate=1,
            boot_change=0,
            mcu_timestamp_invalid=0,
            max_host_gap_ms=280.0,
            median_mcu_period_ms=56.0,
        )
        smoke_raw = verify.evaluate_raw(dict(raw_sample), duration=30, profile="smoke")
        self.assertTrue(smoke_raw["pass"])
        self.assertEqual(smoke_raw["status"], "WARN")
        self.assertEqual(smoke_raw["failures"], [])
        self.assertGreater(len(smoke_raw["warnings"]), 0)
        self.assertAlmostEqual(
            smoke_raw["metrics"]["packet_loss_rate"], 1 / 561, places=6
        )

        # Same raw sample under reliability profile -> FAIL
        rel_raw = verify.evaluate_raw(dict(raw_sample), duration=30, profile="reliability")
        self.assertFalse(rel_raw["pass"])
        self.assertEqual(rel_raw["status"], "FAIL")
        self.assertIn("missing sequence", rel_raw["failures"])
        self.assertIn("malformed ENC after sync", rel_raw["failures"])

        # Smoke raw still FAILS when watchdog gap >= 500ms or packet loss > 5%
        bad_smoke_raw = dict(raw_sample, sequence_missing=40, max_host_gap_ms=520.0)
        verify.evaluate_raw(bad_smoke_raw, duration=30, profile="smoke")
        self.assertFalse(bad_smoke_raw["pass"])
        self.assertEqual(bad_smoke_raw["status"], "FAIL")
        self.assertIn("host gap >= 0.5 s", bad_smoke_raw["failures"])
        self.assertIn("excessive packet loss rate (> 5%)", bad_smoke_raw["failures"])

        # ROS: 1 sequence gap, 1 malformed packet, slight rate jitter in 30s smoke test -> WARN, not FAIL
        ros_sample = dict(
            odom_count=560,
            status_count=60,
            max_odom_gap_ms=270.0,
            max_stamp_gap_ms=60.0,
            tf_matching_odom=550,
            offline_count=0,
            unsafe_count=0,
            strict_malformed_max=1,
            encoder_timeout_max=0,
            sequence_gap_max=1,
            boot_change_max=0,
            max_serial_gap_ms=260.0,
            control_publishers_max=0,
            unconnected_control_publishers_max=0,
            source_mismatch_count=0,
            first_status={"last_fault_time": "none"},
            last_status={
                "serial_connected": "true",
                "encoder_online": "true",
                "serial_error": "",
                "malformed_consecutive": "0",
                "last_fault_time": "none",
            },
        )
        smoke_ros = verify.evaluate_ros(dict(ros_sample), duration=30, profile="smoke")
        self.assertTrue(smoke_ros["pass"])
        self.assertEqual(smoke_ros["status"], "WARN")
        self.assertEqual(smoke_ros["failures"], [])
        self.assertGreater(len(smoke_ros["warnings"]), 0)

        rel_ros = verify.evaluate_ros(dict(ros_sample), duration=30, profile="reliability")
        self.assertFalse(rel_ros["pass"])
        self.assertEqual(rel_ros["status"], "FAIL")
        self.assertIn("sequence gap", rel_ros["failures"])
        self.assertIn("malformed packet after startup sync", rel_ros["failures"])

    def test_unconnected_publisher_and_historical_recovered_fault_warn_without_fail(self):
        # 1. Publisher on /cmd_vel when amr_hardware is subscribed only to /pi5_test_no_cmd_vel
        conn, unconn = verify.inspect_control_publishers(
            count_publishers=lambda t: 1 if t == "/cmd_vel" else 0,
            get_subscriptions_info=lambda t: (
                [SimpleNamespace(node_name="amr_hardware")]
                if t == "/pi5_test_no_cmd_vel"
                else [SimpleNamespace(node_name="other_listener")]
            ),
        )
        self.assertEqual(conn, 0)
        self.assertEqual(unconn, 1)

        # 2. Historical recovered fault before test window vs active fault during test window
        healthy_with_history = dict(
            odom_count=6000,
            status_count=600,
            max_odom_gap_ms=51.0,
            max_stamp_gap_ms=50.0,
            tf_matching_odom=6000,
            offline_count=0,
            unsafe_count=0,
            strict_malformed_max=0,
            encoder_timeout_max=0,
            sequence_gap_max=0,
            boot_change_max=0,
            max_serial_gap_ms=52.0,
            control_publishers_max=0,
            unconnected_control_publishers_max=1,
            source_mismatch_count=0,
            historical_recovered_counts={"encoder_timeout": 1, "sequence_gap": 3},
            first_status={
                "serial_connected": "true",
                "encoder_online": "true",
                "serial_error": "",
                "malformed_consecutive": "0",
                "last_fault_time": "1700000000.123",
            },
            last_status={
                "serial_connected": "true",
                "encoder_online": "true",
                "serial_error": "",
                "malformed_consecutive": "0",
                "last_fault_time": "1700000000.123",
            },
        )
        evaluated = verify.evaluate_ros(healthy_with_history, duration=300, profile="reliability")
        self.assertTrue(evaluated["pass"])
        self.assertEqual(evaluated["status"], "WARN")
        self.assertEqual(evaluated["failures"], [])
        self.assertIn("unconnected control publisher present", evaluated["warnings"])
        self.assertIn("historical recovered fault", evaluated["warnings"])

        # New fault timestamp during test window must still FAIL
        active_fault = dict(
            healthy_with_history,
            last_status=dict(
                healthy_with_history["last_status"],
                last_fault_time="1700000150.999",
            ),
        )
        evaluated_fail = verify.evaluate_ros(active_fault, duration=300, profile="reliability")
        self.assertFalse(evaluated_fail["pass"])
        self.assertEqual(evaluated_fail["status"], "FAIL")
        self.assertIn("status reports a fault", evaluated_fail["failures"])

    def test_historical_vs_in_window_serial_gap_and_deployment_smoke_profile(self):
        pkg_root = Path(__file__).parents[1]
        deploy_doc = (pkg_root / "PI5_DEPLOYMENT.md").read_text(encoding="utf-8")
        self.assertIn("--profile smoke", deploy_doc)

        base_sample = dict(
            odom_count=6000,
            status_count=600,
            max_odom_gap_ms=52.0,
            max_stamp_gap_ms=50.0,
            tf_matching_odom=6000,
            offline_count=0,
            unsafe_count=0,
            strict_malformed_max=0,
            encoder_timeout_max=0,
            sequence_gap_max=0,
            boot_change_max=0,
            max_serial_gap_ms=680.0,
            historical_serial_gap_ms=680.0,
            control_publishers_max=0,
            unconnected_control_publishers_max=0,
            source_mismatch_count=0,
            first_status={
                "serial_connected": "true",
                "encoder_online": "true",
                "serial_error": "",
                "malformed_consecutive": "0",
                "last_fault_time": "none",
                "max_serial_callback_gap_ms": "680.0",
            },
            last_status={
                "serial_connected": "true",
                "encoder_online": "true",
                "serial_error": "",
                "malformed_consecutive": "0",
                "last_fault_time": "none",
                "max_serial_callback_gap_ms": "680.0",
            },
        )
        # Historical max_serial_callback_gap_ms (680 ms) unchanged during test window -> WARN, not FAIL
        for profile in ("smoke", "reliability"):
            with self.subTest(profile=profile, case="historical_serial_gap"):
                res = verify.evaluate_ros(dict(base_sample), duration=300, profile=profile)
                self.assertTrue(res["pass"])
                self.assertEqual(res["status"], "WARN")
                self.assertNotIn("late serial callback", res["failures"])
                self.assertIn("historical recovered fault", res["warnings"])

        # New peak serial gap occurring inside the test window (680 -> 750 ms) -> FAIL
        for profile in ("smoke", "reliability"):
            with self.subTest(profile=profile, case="new_in_window_serial_gap"):
                in_window_gap = dict(
                    base_sample,
                    max_serial_gap_ms=750.0,
                    last_status=dict(
                        base_sample["last_status"],
                        max_serial_callback_gap_ms="750.0",
                    ),
                )
                res = verify.evaluate_ros(in_window_gap, duration=300, profile=profile)
                self.assertFalse(res["pass"])
                self.assertEqual(res["status"], "FAIL")
                self.assertIn("late serial callback", res["failures"])

        # Encoder timeout, connection loss, unsafe ESTOP, or /odom gap >= 500 ms -> always FAIL
        for label, override, expected_failure in (
            ("encoder_timeout", {"encoder_timeout_max": 1}, "encoder timeout"),
            ("offline", {"offline_count": 1}, "serial/encoder went offline"),
            ("unsafe_estop", {"unsafe_count": 1}, "E-STOP inactive or wheel target nonzero"),
            ("odom_gap_500ms", {"max_odom_gap_ms": 500.0}, "odometry host gap >= 0.5 s"),
        ):
            for profile in ("smoke", "reliability"):
                with self.subTest(profile=profile, case=label):
                    sample = dict(base_sample, **override)
                    res = verify.evaluate_ros(sample, duration=300, profile=profile)
                    self.assertFalse(res["pass"])
                    self.assertEqual(res["status"], "FAIL")
                    self.assertIn(expected_failure, res["failures"])

    def test_malformed_total_delta_not_masked_by_startup_rejected_total(self):
        from types import ModuleType

        def make_status(malformed_total, startup_rejected_total=3):
            return SimpleNamespace(
                status=[
                    SimpleNamespace(
                        name="amr_hardware/base",
                        values=[
                            SimpleNamespace(key="serial_connected", value="true"),
                            SimpleNamespace(key="encoder_online", value="true"),
                            SimpleNamespace(key="emergency_stop", value="true"),
                            SimpleNamespace(key="left_target_mps", value="0.000000"),
                            SimpleNamespace(key="right_target_mps", value="0.000000"),
                            SimpleNamespace(key="malformed_total", value=str(malformed_total)),
                            SimpleNamespace(key="startup_rejected_total", value=str(startup_rejected_total)),
                            SimpleNamespace(key="encoder_timeout_total", value="0"),
                            SimpleNamespace(key="sequence_gap_total", value="0"),
                            SimpleNamespace(key="boot_change_total", value="0"),
                            SimpleNamespace(key="max_serial_callback_gap_ms", value="50.0"),
                            SimpleNamespace(key="last_fault_time", value="none"),
                        ],
                    )
                ]
            )

        for profile, expected_rc, expected_status in (
            ("reliability", 1, "FAIL"),
            ("smoke", 0, "WARN"),
        ):
            with self.subTest(profile=profile), TemporaryDirectory() as directory:
                class FakeMonitorNode:
                    def __init__(self, name):
                        self.callbacks = {}

                    def create_subscription(self, msg_type, topic, cb, qos):
                        self.callbacks[topic] = cb

                    def count_publishers(self, topic):
                        return 0

                    def get_publishers_info_by_topic(self, topic):
                        return [SimpleNamespace(node_name="amr_hardware")]

                    def destroy_node(self):
                        pass

                clock = {"ns": 1_000_000_000}

                def next_ns():
                    return clock["ns"]

                step = {"n": 0}

                def fake_spin_once(node, timeout_sec=0.1):
                    if step["n"] == 0:
                        node.callbacks["/hardware/status"](
                            make_status(malformed_total=0, startup_rejected_total=3)
                        )
                    else:
                        i = step["n"]
                        clock["ns"] += 50_000_000
                        stamp = SimpleNamespace(sec=0, nanosec=i * 50_000_000)
                        node.callbacks["/odom"](
                            SimpleNamespace(header=SimpleNamespace(stamp=stamp))
                        )
                        node.callbacks["/tf"](
                            SimpleNamespace(
                                transforms=[
                                    SimpleNamespace(
                                        header=SimpleNamespace(
                                            frame_id="odom", stamp=stamp
                                        ),
                                        child_frame_id="base_link",
                                    )
                                ]
                            )
                        )
                        if i == 60:
                            node.callbacks["/hardware/status"](
                                make_status(malformed_total=1, startup_rejected_total=3)
                            )
                    step["n"] += 1

                stubs = {
                    "rclpy": ModuleType("rclpy"),
                    "rclpy.node": ModuleType("rclpy.node"),
                    "diagnostic_msgs": ModuleType("diagnostic_msgs"),
                    "diagnostic_msgs.msg": ModuleType("diagnostic_msgs.msg"),
                    "nav_msgs": ModuleType("nav_msgs"),
                    "nav_msgs.msg": ModuleType("nav_msgs.msg"),
                    "tf2_msgs": ModuleType("tf2_msgs"),
                    "tf2_msgs.msg": ModuleType("tf2_msgs.msg"),
                }
                stubs["rclpy"].init = lambda: None
                stubs["rclpy"].shutdown = lambda: None
                stubs["rclpy"].spin_once = fake_spin_once
                stubs["rclpy.node"].Node = FakeMonitorNode
                stubs["diagnostic_msgs.msg"].DiagnosticArray = object
                stubs["nav_msgs.msg"].Odometry = object
                stubs["tf2_msgs.msg"].TFMessage = object

                with patch.dict(sys.modules, stubs), patch.object(
                    verify.time, "monotonic_ns", side_effect=next_ns
                ):
                    args = SimpleNamespace(
                        duration=3, output=Path(directory), profile=profile
                    )
                    rc = verify.run_ros(args)
                self.assertEqual(rc, expected_rc)
                summary = json.loads(
                    (Path(directory) / "summary.json").read_text(encoding="utf-8")
                )
                self.assertEqual(summary["strict_malformed_max"], 1)
                self.assertEqual(summary["status"], expected_status)
                if profile == "reliability":
                    self.assertIn(
                        "malformed packet after startup sync", summary["failures"]
                    )
                else:
                    self.assertIn(
                        "minor malformed packet after startup sync (<= 2%)",
                        summary["warnings"],
                    )


if __name__ == "__main__":
    unittest.main()
