"""Clearpath A300 in the IDAC building world (Gazebo Harmonic, ROS 2 Jazzy).

clearpath_gz's simulation.launch.py only accepts its built-in worlds, so this
file does the same two steps itself:
  1. clearpath_gz/gz_sim.launch.py with the full path to sim/worlds/idac.sdf
  2. clearpath_gz/robot_spawn.launch.py with world name "idac"
     (must match <world name="idac"> in the SDF; used in the sensor topics)

Usage:
  ros2 launch sim/launch/idac_sim.launch.py               # GUI, spawn in Corridor
  ros2 launch sim/launch/idac_sim.launch.py headless:=true
  ros2 launch sim/launch/idac_sim.launch.py x:=36.68 y:=23.96   # spawn in Lobby

Also starts sim/scripts/ground_truth_localization.py (map -> odom from Gazebo's
true pose); localization:=none leaves it out.

headless:=true starts only the Gazebo server (gz sim -s) itself, with the same
GZ_SIM_RESOURCE_PATH and /clock bridge as clearpath_gz/gz_sim.launch.py. The
apt clearpath_gz (2.9.4, DGX Spark 2026-12-09) has no headless option: it
always starts the GUI, and without a display (or an OpenGL context) the GUI
crashes and takes the server down. headless:=false still uses clearpath_gz.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition, LaunchConfigurationEquals, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

WORLD_NAME = 'idac'
SIM_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
WORLD_FILE = os.path.join(SIM_DIR, 'worlds', WORLD_NAME)  # gz_sim adds ".sdf"
GT_SCRIPT = os.path.join(SIM_DIR, 'scripts', 'ground_truth_localization.py')

# Default spawn = Corridor centre from data/IDAC_Model_preplanned.json (navbim map frame)
ARGUMENTS = [
    DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
    DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
    DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
    DeclareLaunchArgument('setup_path',
                          default_value=[EnvironmentVariable('HOME'), '/clearpath/']),
    DeclareLaunchArgument('x', default_value='35.585'),
    DeclareLaunchArgument('y', default_value='19.163'),
    DeclareLaunchArgument('z', default_value='0.3'),
    DeclareLaunchArgument('yaw', default_value='0.0'),
    # ground_truth = map -> odom from Gazebo's true pose; none = no map -> odom
    # (for testing AMCL or another localization later)
    DeclareLaunchArgument('localization', default_value='ground_truth',
                          choices=['ground_truth', 'none']),
]


def generate_launch_description():
    pkg_clearpath_gz = get_package_share_directory('clearpath_gz')
    launch_dir = os.path.join(pkg_clearpath_gz, 'launch')
    headless = LaunchConfiguration('headless')

    # GUI: clearpath_gz's launch (GUI config with the robot's teleop topic)
    gz_sim = IncludeLaunchDescription(
        condition=UnlessCondition(headless),
        launch_description_source=PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'gz_sim.launch.py')),
        launch_arguments=[
            ('world', WORLD_FILE),
            ('setup_path', LaunchConfiguration('setup_path')),
        ])

    # Headless: what clearpath_gz/gz_sim.launch.py does, but server only (-s)
    packages_paths = [os.path.join(p, 'share')
                      for p in os.environ.get('AMENT_PREFIX_PATH', '').split(':') if p]
    gz_resource_path = SetEnvironmentVariable(
        condition=IfCondition(headless), name='GZ_SIM_RESOURCE_PATH',
        value=':'.join([os.path.join(pkg_clearpath_gz, 'worlds'),
                        os.path.join(pkg_clearpath_gz, 'meshes'), *packages_paths]))
    gz_server = ExecuteProcess(
        condition=IfCondition(headless), name='gazebo',
        cmd=['gz', 'sim', '-s', '-r', '-v', '4', f'{WORLD_FILE}.sdf'], output='screen')
    clock_bridge = Node(
        condition=IfCondition(headless), package='ros_gz_bridge', executable='parameter_bridge',
        name='clock_bridge', output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])

    robot_spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'robot_spawn.launch.py')),
        launch_arguments=[
            ('world', WORLD_NAME),
            ('use_sim_time', LaunchConfiguration('use_sim_time')),
            ('setup_path', LaunchConfiguration('setup_path')),
            ('rviz', LaunchConfiguration('rviz')),
            ('x', LaunchConfiguration('x')),
            ('y', LaunchConfiguration('y')),
            ('z', LaunchConfiguration('z')),
            ('yaw', LaunchConfiguration('yaw')),
        ])

    # map -> odom from Gazebo's true robot pose (step 3). Plain script, not a
    # ROS package, so it runs with the system python (has rclpy + gz-transport).
    ground_truth_localization = ExecuteProcess(
        condition=LaunchConfigurationEquals('localization', 'ground_truth'),
        name='ground_truth_localization',
        cmd=['/usr/bin/python3', GT_SCRIPT, '--ros-args',
             '-p', ['use_sim_time:=', LaunchConfiguration('use_sim_time')],
             '-p', f'world:={WORLD_NAME}',
             '-r', '/tf:=/a300_00000/tf',
             '-r', '/tf_static:=/a300_00000/tf_static'],
        output='screen')

    ld = LaunchDescription(ARGUMENTS)
    ld.add_action(gz_sim)
    ld.add_action(gz_resource_path)
    ld.add_action(gz_server)
    ld.add_action(clock_bridge)
    ld.add_action(robot_spawn)
    ld.add_action(ground_truth_localization)
    return ld
