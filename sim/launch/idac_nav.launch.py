"""navbim + Nav2 controller for the A300 in the IDAC Gazebo world (step 4).

Start the simulation first (sim/launch/idac_sim.launch.py), then this. In every
terminal (reasons in navbim_setup_log.md F, "Gazebo + navbim: how to start"):
  source /opt/ros/jazzy/setup.bash
  source ~/Junaidali/navbim_ws/install/local_setup.bash     # local_setup, not setup
  export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \\
         RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \\
         CYCLONEDDS_URI=file://$HOME/Junaidali/Master_thesis/sim/config/cyclonedds.xml

Starts:
  - sim/scripts/tf_relay.py: /a300_00000/tf(_static) -> /tf(_static), only for
    RViz and navbim's room tracker (controller + navbim_goto.py read the robot's
    TF directly, they do not depend on it)
  - navbim bringup (ifc:=IDAC_Model) with use_sim_time, without navbim's own
    robot model (use_robot_description:=False, navbim change B7) and with a
    parameter file made from navbim's own navbim_params.yaml, see SIM_OVERRIDES
  - Nav2 controller_server (sim/config/controller.yaml) + its lifecycle manager

Then drive the robot with sim/scripts/navbim_goto.py (robot pose from TF ->
navbim /navbim_compute_path_to_pose -> Nav2 /follow_path):
  /usr/bin/python3 sim/scripts/navbim_goto.py --room Lobby
  /usr/bin/python3 sim/scripts/navbim_goto.py --xy 36.68 23.96
(/navigate_to_pose cannot be used: navbim's planner needs the start pose in the
goal, use_start=True, and navbim's BT does not fill it in.)

Usage:
  ros2 launch sim/launch/idac_nav.launch.py            # with navbim's RViz
  ros2 launch sim/launch/idac_nav.launch.py rviz:=False
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
CONTROLLER_PARAMS = os.path.join(SIM_DIR, 'config', 'controller.yaml')
TF_RELAY = os.path.join(SIM_DIR, 'scripts', 'tf_relay.py')

# Changes to navbim_params.yaml for the simulation: (node, parameter path, value).
SIM_OVERRIDES = [
    # A300 is 0.665 x 0.995 m (data/robot/profiles/a300.json); navbim's 0.2 is a
    # placeholder. 0.3 keeps the 0.885 m doors passable on the 0.1 m grid.
    ('global_costmap', ('robot_radius',), 0.3),
    # must be > the inscribed radius the costmap computes (0.304), else it errors
    ('global_costmap', ('inflation_layer', 'inflation_radius'), 0.55),
    # the saved pre-planned door-to-door paths were planned with radius 0.2,
    # so plan again with the A300 radius instead of reusing them
    ('gpp_bim', ('reuse_paths',), False),
]


def sim_params_file():
    """navbim's params with SIM_OVERRIDES applied, written to a temp file."""
    src = os.path.join(get_package_share_directory('navbim_bringup'),
                       'params', 'navbim_params.yaml')
    with open(src) as f:
        params = yaml.safe_load(f)
    for node, path, value in SIM_OVERRIDES:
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


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    tf_relay = ExecuteProcess(
        name='tf_relay',
        cmd=['/usr/bin/python3', TF_RELAY, '--ros-args',
             '-p', ['use_sim_time:=', use_sim_time]],
        output='screen')

    navbim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('navbim_bringup'), 'launch', 'bringup_launch.py')),
        launch_arguments={
            'ifc': LaunchConfiguration('ifc'),
            'use_sim_time': use_sim_time,
            'use_robot_description': 'False',
            'params_file': sim_params_file(),
            'use_rviz': LaunchConfiguration('rviz'),
        }.items())

    controller = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[CONTROLLER_PARAMS, {'use_sim_time': use_sim_time}],
        # TF straight from the robot (map -> odom -> base_link), not via
        # tf_relay.py, which once hung after the first message. navbim_goto.py
        # sends the path in "map" (ifc = map), so "ifc" is not needed here.
        remappings=[('cmd_vel', '/a300_00000/cmd_vel'),
                    ('/tf', '/a300_00000/tf'),
                    ('/tf_static', '/a300_00000/tf_static')])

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

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='True'),
        DeclareLaunchArgument('ifc', default_value='IDAC_Model'),
        DeclareLaunchArgument('rviz', default_value='True'),
        tf_relay,
        navbim,
        controller,
        controller_lifecycle,
    ])
