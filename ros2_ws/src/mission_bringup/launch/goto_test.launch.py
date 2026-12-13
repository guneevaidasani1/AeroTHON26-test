# goto_test.launch.py — takeoff -> fly to point B -> hover -> land, one command:
#
#   ros2 launch mission_bringup goto_test.launch.py lat:=<B lat> lon:=<B lon>
#
# Starts: MAVROS and goto_test (the mission's gradual takeoff, then a GPS
# leg to B). mission_params.yaml is read as-is; the arguments below override
# it for this run only.
#
#   lat, lon   point B in degrees (required)
#   alt        flight altitude (m)
#   speed      ground speed on the leg (m/s)
#   tolerance  "arrived" radius around B (m)
#   hover      hover time over B before landing (s)
#   max_dist   refuse to take off if B is further than this (m)
#   back       true = fly back to the lift-off point before landing
#   rc_switch  true = wait for the RC start switch, and CH7 low = pilot
#              takes over; default: true on the drone, false in SITL
#   fcu_url    MAVROS link
#   sim        true = SITL: fcu_url defaults to SITL's
#
# SITL:
#   ros2 launch mission_bringup goto_test.launch.py sim:=true lat:=.. lon:=..
#
# Why the overrides go in a second YAML file named "mission_node": a value
# that mission_params.yaml sets under "mission_node:" beats a plain
# parameters=[{...}] dict (that one is a wildcard "/**" entry, which ROS 2
# ranks lower than an entry for the exact node name). Putting the overrides
# under "mission_node:" too, in a later file, makes them win.

import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _mission_node_section(mission_params: str) -> dict:
    with open(mission_params) as f:
        return yaml.safe_load(f)["mission_node"]["ros__parameters"]


def _start_mission(context, mission_params):
    def arg(name):
        return context.perform_substitution(LaunchConfiguration(name))

    sim = arg("sim") == "true"
    overrides = {"mission_node": {"ros__parameters": {
        "cruise_altitude_m": float(arg("alt")),
        "goto_lat": float(arg("lat")),
        "goto_lon": float(arg("lon")),
        "goto_speed_ms": float(arg("speed")),
        "goto_tolerance_m": float(arg("tolerance")),
        "goto_hover_s": float(arg("hover")),
        "goto_max_dist_m": float(arg("max_dist")),
        "goto_return_home": arg("back") == "true",
        "require_rc_switch": arg("rc_switch") == "true",
        # SITL simulates a 3S pack (12.6 V); the 4S limit applies on hardware
        "battery_critical_v": 10.5 if sim else float(
            _mission_node_section(mission_params)["battery_critical_v"]),
    }}}
    fd, overrides_file = tempfile.mkstemp(prefix="goto_test_", suffix=".yaml")
    with os.fdopen(fd, "w") as f:
        yaml.safe_dump(overrides, f)

    mission = Node(
        package="mission_manager",
        executable="goto_test",
        name="mission_node",                # reads the mission_node: yaml section
        output="screen",
        parameters=[mission_params, overrides_file],     # later file wins
    )
    return [TimerAction(period=5.0, actions=[mission])]


def generate_launch_description():
    mission_params = os.path.join(
        get_package_share_directory("mission_bringup"), "config", "mission_params.yaml")

    sim = LaunchConfiguration("sim")
    args = [
        DeclareLaunchArgument("sim", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument(
            "fcu_url", default_value=PythonExpression(
                ["'tcp://127.0.0.1:5760' if '", sim, "' == 'true' else '/dev/ttyAMA2:921600'"])),
        DeclareLaunchArgument("lat"),               # no default: B must be given
        DeclareLaunchArgument("lon"),
        DeclareLaunchArgument("alt", default_value="5.0"),
        DeclareLaunchArgument("speed", default_value="1.0"),
        DeclareLaunchArgument("tolerance", default_value="2.0"),
        DeclareLaunchArgument("hover", default_value="5.0"),
        DeclareLaunchArgument("max_dist", default_value="100.0"),
        DeclareLaunchArgument("back", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument(
            "rc_switch", default_value=PythonExpression(
                ["'false' if '", sim, "' == 'true' else 'true'"]),
            choices=["true", "false"]),
    ]

    mavros = IncludeLaunchDescription(
        AnyLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare("mavros"), "launch", "apm.launch"])
        ]),
        launch_arguments={"fcu_url": LaunchConfiguration("fcu_url")}.items(),
    )

    return LaunchDescription(args + [
        mavros,
        OpaqueFunction(function=_start_mission, args=[mission_params]),
    ])
