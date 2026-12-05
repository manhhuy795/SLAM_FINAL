import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("amr_hardware"),
        "config",
        "hardware.yaml",
    )
    params_file = LaunchConfiguration("params_file")
    publish_odom_tf = LaunchConfiguration("publish_odom_tf")
    imu_yaw_sign = LaunchConfiguration("imu_yaw_sign")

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
        Node(
            package="amr_hardware",
            executable="hardware_node",
            name="amr_hardware",
            output="screen",
            parameters=[
                params_file,
                {
                    "publish_odom_tf": ParameterValue(publish_odom_tf, value_type=bool),
                    "imu_yaw_sign": ParameterValue(imu_yaw_sign, value_type=int),
                },
            ],
        ),
    ])
