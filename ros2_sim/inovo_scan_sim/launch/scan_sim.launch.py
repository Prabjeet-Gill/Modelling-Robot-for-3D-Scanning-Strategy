"""
Launch the Inovo scan simulation in RViz.

  ros2 launch inovo_scan_sim scan_sim.launch.py path:=hemisphere scanner:=true

Arguments
  path           hemisphere | square | spiral          (default hemisphere)
  scanner        true | false  (Polyga scanner fitted)  (default true)
  scanner_model  "Compact S1" | "Compact C210" | ...    (default "Compact S1")
  loop           true | false  (repeat the motion)      (default false)
  rviz           true | false  (open RViz)              (default true)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from inovo_scan_sim.description import build_urdf


def _true(value):
    return str(value).lower() in ("true", "1", "yes", "on")


def _setup(context):
    share = get_package_share_directory("inovo_scan_sim")
    path = LaunchConfiguration("path").perform(context)
    scanner = _true(LaunchConfiguration("scanner").perform(context))
    model = LaunchConfiguration("scanner_model").perform(context)
    loop = _true(LaunchConfiguration("loop").perform(context))
    rviz = _true(LaunchConfiguration("rviz").perform(context))

    urdf = build_urdf(with_scanner=scanner, scanner_model=model)

    actions = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}], output="screen"),
        Node(package="inovo_scan_sim", executable="scan_path", name="scan_path_node",
             parameters=[os.path.join(share, "config", "scan_paths.yaml"),
                         {"path": path, "scanner": scanner, "scanner_model": model,
                          "loop": loop}],
             output="screen"),
    ]
    if rviz:
        actions.append(Node(package="rviz2", executable="rviz2", output="log",
                            arguments=["-d", os.path.join(share, "rviz", "scan_sim.rviz")]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("path", default_value="hemisphere",
                              description="hemisphere, square or spiral"),
        DeclareLaunchArgument("scanner", default_value="true",
                              description="true = Polyga scanner fitted, false = bare flange"),
        DeclareLaunchArgument("scanner_model", default_value="Compact S1"),
        DeclareLaunchArgument("loop", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        OpaqueFunction(function=_setup),
    ])
