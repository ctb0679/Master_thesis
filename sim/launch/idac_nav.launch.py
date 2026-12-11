"""navbim + Nav2 controller for the simulated robot in the IDAC Gazebo world (step 4).

Start the simulation first (sim/launch/idac_sim.launch.py for the A300,
sim/launch/idac_sim_ugv02.launch.py for the UGV02), then this with the same
robot (robot:=a300, the default, or robot:=ugv02; names in sim/scripts/sim_robots.py). Open
every terminal with `bash sim/sim_shell.sh` (ROS Jazzy + navbim's
local_setup, ROS_DOMAIN_ID 42, Cyclone DDS; reasons in navbim_setup_log.md F,
"Gazebo + navbim: how to start").

Starts:
  - sim/scripts/tf_relay.py: /<robot ns>/tf(_static) -> /tf(_static), only for
    RViz and navbim's room tracker (controller + navbim_goto.py read the robot's
    TF directly, they do not depend on it)
  - navbim bringup (ifc:=IDAC_Model) with use_sim_time, without navbim's own
    robot model (use_robot_description:=False, navbim change B7) and with a
    parameter file made from navbim's own navbim_params.yaml + the robot's
    navbim_overrides (sim_robots.py; A300: bigger robot_radius, UGV02: none)
  - Nav2 controller_server (A300: sim/config/controller.yaml, UGV02:
    sim/config/controller_ugv02.yaml) + its lifecycle manager

Then drive the robot with sim/scripts/navbim_goto.py (robot pose from TF ->
navbim /navbim_compute_path_to_pose -> Nav2 /follow_path):
  /usr/bin/python3 sim/scripts/navbim_goto.py --room Lobby
  /usr/bin/python3 sim/scripts/navbim_goto.py --xy 36.68 23.96
(/navigate_to_pose cannot be used: navbim's planner needs the start pose in the
goal, use_start=True, and navbim's BT does not fill it in.)

Usage:
  ros2 launch sim/launch/idac_nav.launch.py            # with navbim's RViz
  ros2 launch sim/launch/idac_nav.launch.py rviz:=False
  ros2 launch sim/launch/idac_nav.launch.py robot:=ugv02 rviz:=False
"""
import os
import sys
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
TF_RELAY = os.path.join(SIM_DIR, 'scripts', 'tf_relay.py')
sys.path.insert(0, os.path.join(SIM_DIR, 'scripts'))
from sim_robots import ROBOTS, robot as robot_profile  # noqa: E402  (sim/scripts is not a package)


def sim_params_file(overrides):
    """navbim's params with `overrides` [(node, parameter path, value)] applied,
    written to a temp file."""
    src = os.path.join(get_package_share_directory('navbim_bringup'),
                       'params', 'navbim_params.yaml')
    with open(src) as f:
        params = yaml.safe_load(f)
    for node, path, value in overrides:
        d = params[node]['ros__parameters']
        for key in path[:-1]:
            d = d[key]
        if path[-1] not in d:
            raise KeyError(f'{node}: {".".join(path)} not in {src}')
        d[path[-1]] = value
    out = tempfile.NamedTemporaryFile('w', prefix='navbim_params_sim_', suffix='.yaml',
                                      delete=False)
    yaml.safe_dump(params, out, sort_keys=False)
    out.close()
    return out.name


def nav_nodes(context):
    use_sim_time = LaunchConfiguration('use_sim_time')
    r = robot_profile(LaunchConfiguration('robot').perform(context))

    tf_relay = ExecuteProcess(
        name='tf_relay',
        cmd=['/usr/bin/python3', TF_RELAY, '--ros-args',
             '-p', ['use_sim_time:=', use_sim_time],
             '-p', f'robot_namespace:={r["namespace"]}'],
        output='screen')

    navbim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('navbim_bringup'), 'launch', 'bringup_launch.py')),
        launch_arguments={
            'ifc': LaunchConfiguration('ifc'),
            'use_sim_time': use_sim_time,
            'use_robot_description': 'False',
            'params_file': sim_params_file(r['navbim_overrides']),
            'use_rviz': LaunchConfiguration('rviz'),
        }.items())

    controller = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[r['controller_params'], {'use_sim_time': use_sim_time}],
        # TF straight from the robot (map -> odom -> base_link), not via
        # tf_relay.py, which once hung after the first message. navbim_goto.py
        # sends the path in "map" (ifc = map), so "ifc" is not needed here.
        remappings=[('cmd_vel', r['cmd_vel']),
                    ('/tf', r['tf']),
                    ('/tf_static', r['tf_static'])])

    # Started 5 s after the controller: if the lifecycle manager asks
    # "configure" before the two processes have discovered each other, the
    # answer is lost ("failed to send response to /controller_server/change_state")
    # and the controller stays inactive, rejecting every FollowPath goal.
    controller_lifecycle = TimerAction(period=5.0, actions=[Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_controller',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time,
                     'autostart': True,
                     'node_names': ['controller_server']}])])

    return [tf_relay, navbim, controller, controller_lifecycle]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='True'),
        DeclareLaunchArgument('ifc', default_value='IDAC_Model'),
        DeclareLaunchArgument('rviz', default_value='True'),
        DeclareLaunchArgument('robot', default_value='a300', choices=list(ROBOTS),
                              description='simulated robot (sim/scripts/sim_robots.py)'),
        OpaqueFunction(function=nav_nodes),
    ])
