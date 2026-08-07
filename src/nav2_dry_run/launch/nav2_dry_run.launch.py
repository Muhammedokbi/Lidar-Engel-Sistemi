#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():

    package_share = get_package_share_directory("nav2_dry_run")

    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key="",
            param_rewrites={
                "use_sim_time": use_sim_time,
                "autostart": autostart,
            },
            convert_types=True,
        ),
        allow_substs=True,
    )

    private_tf_topic = "/nav2_dry_run/tf"
    private_tf_static_topic = "/nav2_dry_run/tf_static"

    common_remappings = [
        ("/tf", private_tf_topic),
        ("/tf_static", private_tf_static_topic),
    ]

    raw_preview_topic = "/nav2_dry_run/cmd_vel_raw"
    final_preview_topic = "/nav2_dry_run/cmd_vel"

    lifecycle_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "velocity_smoother",
    ]

    return LaunchDescription([

        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(
                package_share,
                "config",
                "nav2_params.yaml",
            ),
            description="Full path to Nav2 dry-run parameter file",
        ),

        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
        ),

        DeclareLaunchArgument(
            "autostart",
            default_value="true",
        ),

        # Private map -> odom for Nav2 only.
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="nav2_map_to_odom_static",
            output="screen",
            arguments=[
                "--x", "0.0",
                "--y", "0.0",
                "--z", "0.0",
                "--roll", "0.0",
                "--pitch", "0.0",
                "--yaw", "0.0",
                "--frame-id", "map",
                "--child-frame-id", "odom",
            ],
            remappings=common_remappings,
        ),

        # Physical vehicle-base -> lidar transform, but published only into
        # Nav2's private TF tree.
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="nav2_base_to_lidar_static",
            output="screen",
            arguments=[
                "--x", "0.124",
                "--y", "0.0",
                "--z", "0.65",
                "--qx", "0.0",
                "--qy", "0.0",
                "--qz", "0.0",
                "--qw", "1.0",
                "--frame-id", "nav2_base_link",
                "--child-frame-id", "lidar_link",
            ],
            remappings=common_remappings,
        ),

        # Converts LIO-SAM lidar pose to Nav2 vehicle-base pose and publishes
        # both reliable odometry and private odom -> nav2_base_link TF.
        Node(
            package="nav2_dry_run",
            executable="lio_odom_bridge",
            name="lio_odom_bridge",
            output="screen",
            parameters=[{
                "input_odom_topic": "/lio_sam/mapping/odometry",
                "output_odom_topic": "/nav2_dry_run/odometry",
                "odom_frame": "odom",
                "output_child_frame": "nav2_base_link",
                "base_to_lidar_x": 0.124,
                "base_to_lidar_y": 0.0,
                "base_to_lidar_z": 0.65,
                "base_to_lidar_qx": 0.0,
                "base_to_lidar_qy": 0.0,
                "base_to_lidar_qz": 0.0,
                "base_to_lidar_qw": 1.0,
            }],
            remappings=common_remappings,
        ),

        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=[configured_params],
            remappings=common_remappings + [
                ("cmd_vel", raw_preview_topic),
            ],
        ),

        Node(
            package="nav2_smoother",
            executable="smoother_server",
            name="smoother_server",
            output="screen",
            parameters=[configured_params],
            remappings=common_remappings,
        ),

        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[configured_params],
            remappings=common_remappings,
        ),

        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[configured_params],
            remappings=common_remappings + [
                ("cmd_vel", raw_preview_topic),
            ],
        ),

        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[configured_params],
            remappings=common_remappings,
        ),

        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            parameters=[configured_params],
            remappings=common_remappings + [
                ("cmd_vel", raw_preview_topic),
                ("cmd_vel_smoothed", final_preview_topic),
            ],
        ),

        Node(
            package="nav2_dry_run",
            executable="command_reporter",
            name="nav2_command_reporter",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "input_topic": final_preview_topic,
                "instruction_topic": "/nav2_dry_run/instruction",
                "plan_topic": "/plan",
                "plan_summary_topic": "/nav2_dry_run/plan_summary",
                "wheelbase_m": 1.74,
                "report_rate_hz": 2.0,
                "stale_timeout_s": 1.0,
            }],
        ),

        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "autostart": autostart,
                "node_names": lifecycle_nodes,
            }],
        ),
    ])
