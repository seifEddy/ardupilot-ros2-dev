"""Start station-relative control, winch tension control and covariance imaging."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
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
    if topic and car_params != "none":
        parameters.append(car_params)
    parameters.append({
        "station_odometry_topic": ParameterValue(topic, value_type=str),
        "winch.enabled": ParameterValue(
            LaunchConfiguration("winch_enabled"), value_type=bool),
    })
    return [
        Node(
            package="tethered_drone",
            executable="tethered_drone_node",
            name="controller",
            output="screen",
            parameters=parameters,
        ),
        Node(
            package="tethered_drone",
            executable="ekf_diagnostics.py",
            name="ekf_diagnostics",
            parameters=[{"use_sim_time": True}],
            output="screen",
            condition=IfCondition(LaunchConfiguration("filter_diagnostics")),
        ),
        Node(
            package="tethered_drone",
            executable="plot_ekf_covariance.py",
            name="plot_ekf_covariance",
            output="screen",
            condition=IfCondition(LaunchConfiguration("plot_covariance")),
        ),
        Node(
            package="rqt_image_view",
            executable="rqt_image_view",
            arguments=["/gz/tether/ekf/covariance_image"],
            output="screen",
            condition=IfCondition(LaunchConfiguration("plot_covariance")),
        ),
    ]


def generate_launch_description():
    params_file = os.path.join(get_package_share_directory("tethered_drone"),
                               "config", "tethered_drone_params.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=params_file),
        DeclareLaunchArgument("car_winch_params_file", default_value=os.path.join(
            get_package_share_directory("tethered_drone"), "config", "tethered_car_winch_params.yaml"),
            description="Moving-station speed overrides; use none to keep only params_file"),
        DeclareLaunchArgument("station_odometry_topic", default_value="/car/state",
                              description="Car state input; use /car/ground_truth for clean state or none for a fixed station"),
        DeclareLaunchArgument("winch_enabled", default_value="true"),
        DeclareLaunchArgument("filter_diagnostics", default_value="true",
                              description="Publish simulation truth acceleration and aligned EKF comparisons"),
        DeclareLaunchArgument("plot_covariance", default_value="true",
                              description="Start the covariance heatmap and its rqt image viewer"),
        OpaqueFunction(function=start_controller),
    ])
