"""Start station-relative aircraft PID and independent winch tension control."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start_controller(context):
    topic = LaunchConfiguration("station_odometry_topic").perform(context)
    # The Humble launch CLI rejects a literally empty argument value.
    if topic == "none":
        topic = ""
    parameters = [LaunchConfiguration("params_file")]
    car_params = LaunchConfiguration("car_winch_params_file").perform(context)
    if car_params != "none":
        parameters.append(car_params)
    parameters.append({
        "station_odometry_topic": ParameterValue(topic, value_type=str),
        "winch.enabled": ParameterValue(
            LaunchConfiguration("winch_enabled"), value_type=bool),
    })
    return [Node(
        package="tethered_drone",
        executable="tethered_drone_node",
        name="controller",
        output="screen",
        parameters=parameters,
    )]


def generate_launch_description():
    params_file = os.path.join(get_package_share_directory("tethered_drone"),
                               "config", "tethered_drone_params.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=params_file),
        DeclareLaunchArgument("car_winch_params_file", default_value=os.path.join(
            get_package_share_directory("tethered_drone"), "config", "tethered_car_winch_params.yaml"),
            description="Car winch speed overrides, independent of odometry; use none for a fixed station"),
        DeclareLaunchArgument("station_odometry_topic", default_value="none",
                              description="Optional legacy car state input; none disables station odometry for fixed or moving stations"),
        DeclareLaunchArgument("winch_enabled", default_value="true"),
        OpaqueFunction(function=start_controller),
    ])
