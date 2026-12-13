import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _hardware_node(context):
    overrides = {
        "publish_odom_tf": ParameterValue(LaunchConfiguration("publish_odom_tf"), value_type=bool),
        "imu_yaw_sign": ParameterValue(LaunchConfiguration("imu_yaw_sign"), value_type=int),
    }
    # Empty = keep hardware.yaml. Set from start_robot.sh (FW_RAMP_MPS2 / FW_RAMP_PROP in
    # backend.env) to roll the firmware ramp back without colcon build or reflash.
    ramp = LaunchConfiguration("firmware_ramp_mps2").perform(context).strip()
    if ramp:
        overrides["firmware_ramp_mps2"] = float(ramp)
    prop = LaunchConfiguration("firmware_ramp_proportional").perform(context).strip().lower()
    if prop:
        if prop not in ("true", "false", "1", "0"):
            raise ValueError("firmware_ramp_proportional must be true/false/1/0")
        overrides["firmware_ramp_proportional"] = prop in ("true", "1")
    breakaway = LaunchConfiguration("firmware_breakaway_assist").perform(context).strip().lower()
    if breakaway:
        # true/false, or a number = on with that hold PWM (tune without a reflash).
        if breakaway not in ("true", "false", "1", "0"):
            if not breakaway.isdigit():
                raise ValueError("firmware_breakaway_assist must be true/false/1/0 or a hold PWM (80-150)")
            overrides["firmware_breakaway_hold_pwm"] = int(breakaway)
        overrides["firmware_breakaway_assist"] = breakaway not in ("false", "0")
    return [Node(
        package="amr_hardware",
        executable="hardware_node",
        name="amr_hardware",
        output="screen",
        parameters=[LaunchConfiguration("params_file"), overrides],
    )]


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("amr_hardware"),
        "config",
        "hardware.yaml",
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=default_params,
            description="Physical AMR hardware parameters",
        ),
        DeclareLaunchArgument(
            "publish_odom_tf",
            default_value="true",
            description="Publish odom->base_link TF directly (set false when using EKF)",
        ),
        DeclareLaunchArgument(
            "imu_yaw_sign",
            default_value="1",
            description="Sign multiplier (+1 or -1) for MPU6050 gyro Z (REP-103 CCW positive)",
        ),
        DeclareLaunchArgument("firmware_ramp_mps2", default_value="",
                              description="Override firmware ramp (m/s^2); empty = hardware.yaml"),
        DeclareLaunchArgument("firmware_ramp_proportional", default_value="",
                              description="Override proportional ramp (true/false); empty = hardware.yaml"),
        DeclareLaunchArgument("firmware_breakaway_assist", default_value="",
                              description="Override breakaway assist (true/false/hold PWM 80-150); empty = hardware.yaml"),
        OpaqueFunction(function=_hardware_node),
    ])
