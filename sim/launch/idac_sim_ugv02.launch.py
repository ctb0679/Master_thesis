"""Waveshare UGV02 in the IDAC building world (Gazebo Harmonic, ROS 2 Jazzy).

Counterpart of idac_sim.launch.py (Clearpath A300) for the UGV02 described by
ugv02_sim.urdf. The UGV02 is not a Clearpath platform, so this file does
itself what clearpath_gz does for the A300:
  1. gz sim with sim/worlds/idac.sdf (the world already has the Sensors and
     Imu systems the URDF's sensors need)
  2. robot_state_publisher with the URDF (TF of the fixed joints)
  3. ros_gz_sim create: spawns the URDF as model "<namespace>"
  4. ros_gz_bridge: /clock, and the topics in sim/config/ugv02_bridge.yaml
     under /<namespace>/ (cmd_vel, odom, tf, joint_states, scan, camera/image,
     camera/camera_info, imu); the camera in its own bridge process
     (ugv02_camera_bridge.yaml) so a slow camera reader cannot stall odom / tf
  5. sim/scripts/ground_truth_localization.py (map -> odom), as for the A300
  6. sim/scripts/cmd_vel_timeout.py: /<ns>/cmd_vel -> /<ns>/cmd_vel_out (bridged
     to Gazebo), zero after 0.5 s without a command; Gazebo's DiffDrive would
     keep the last command forever

TF tree: map -> odom (ground truth) -> base_footprint (DiffDrive odometry)
-> base_link -> base_lidar_link, camera_link -> camera_optical_link, ...
TF is on /<namespace>/tf and /<namespace>/tf_static, like the A300's.

The URDF loads its meshes from package://ugv_description/meshes/..., but the
URDF folder is not a ROS package; this file replaces that prefix with the
absolute path of the folder that holds meshes/ (one level above the URDF's
folder), so Gazebo finds them without a package or GZ_SIM_RESOURCE_PATH.

Navigation: ros2 launch sim/launch/idac_nav.launch.py robot:=ugv02 (UGV02 names
in sim/scripts/sim_robots.py); interactive_search.py --sim detects the robot.

Usage (in a terminal opened with sim/sim_shell.sh; never run two simulations at once):
  ros2 launch sim/launch/idac_sim_ugv02.launch.py                 # GUI, spawn in Corridor
  ros2 launch sim/launch/idac_sim_ugv02.launch.py headless:=true
  ros2 launch sim/launch/idac_sim_ugv02.launch.py x:=36.68 y:=23.96   # spawn in Lobby
  ros2 launch sim/launch/idac_sim_ugv02.launch.py urdf:=/path/to/ugv02_sim.urdf
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition, LaunchConfigurationEquals, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

WORLD_NAME = 'idac'
SIM_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
WORLD_FILE = os.path.join(SIM_DIR, 'worlds', f'{WORLD_NAME}.sdf')
GT_SCRIPT = os.path.join(SIM_DIR, 'scripts', 'ground_truth_localization.py')
CMD_VEL_TIMEOUT = os.path.join(SIM_DIR, 'scripts', 'cmd_vel_timeout.py')
BRIDGE_CONFIG = os.path.join(SIM_DIR, 'config', 'ugv02_bridge.yaml')
CAMERA_BRIDGE_CONFIG = os.path.join(SIM_DIR, 'config', 'ugv02_camera_bridge.yaml')
DEFAULT_URDF = os.path.expanduser('~/Junaidali/UGV_Husky_URDF/urdf/ugv02_sim.urdf')
MESH_PACKAGE = 'package://ugv_description/'

# Default spawn = Corridor centre from data/IDAC_Model_preplanned.json (navbim map frame)
ARGUMENTS = [
    DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
    DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
    DeclareLaunchArgument('urdf', default_value=DEFAULT_URDF,
                          description='UGV02 URDF with Gazebo plugins and sensors'),
    DeclareLaunchArgument('namespace', default_value='ugv02',
                          description='ROS namespace of the robot = Gazebo model name'),
    DeclareLaunchArgument('x', default_value='35.585'),
    DeclareLaunchArgument('y', default_value='19.163'),
    DeclareLaunchArgument('z', default_value='0.05'),
    DeclareLaunchArgument('yaw', default_value='0.0'),
    # ground_truth = map -> odom from Gazebo's true pose; none = no map -> odom
    DeclareLaunchArgument('localization', default_value='ground_truth',
                          choices=['ground_truth', 'none']),
]


def load_urdf(path):
    """URDF text with package://ugv_description/ replaced by the absolute
    file:// path of the description folder (the one that contains meshes/)."""
    path = os.path.abspath(os.path.expanduser(path))
    with open(path) as f:
        urdf = f.read()
    root = os.path.dirname(os.path.dirname(path))
    if MESH_PACKAGE in urdf and not os.path.isdir(os.path.join(root, 'meshes')):
        raise RuntimeError(f'{path} uses {MESH_PACKAGE}..., but {root}/meshes does not exist')
    return urdf.replace(MESH_PACKAGE, f'file://{root}/')


def robot_nodes(context):
    ns = LaunchConfiguration('namespace').perform(context).strip('/')
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    urdf = load_urdf(LaunchConfiguration('urdf').perform(context))
    tf_remaps = [('/tf', f'/{ns}/tf'), ('/tf_static', f'/{ns}/tf_static')]

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        namespace=ns, output='screen',
        parameters=[{'robot_description': urdf, 'use_sim_time': use_sim_time}],
        remappings=tf_remaps)

    # Spawns from /<ns>/robot_description (published by robot_state_publisher)
    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', WORLD_NAME, '-name', ns, '-topic', f'/{ns}/robot_description',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='ugv02_gz_bridge',
        namespace=ns, output='screen',
        parameters=[{'config_file': BRIDGE_CONFIG, 'use_sim_time': use_sim_time}])
    camera_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='ugv02_camera_gz_bridge',
        namespace=ns, output='screen',
        parameters=[{'config_file': CAMERA_BRIDGE_CONFIG, 'use_sim_time': use_sim_time}])

    # map -> odom from Gazebo's true robot pose. Model = spawned name; the URDF's
    # root link base_footprint is the odometry's child frame.
    ground_truth_localization = ExecuteProcess(
        condition=LaunchConfigurationEquals('localization', 'ground_truth'),
        name='ground_truth_localization',
        cmd=['/usr/bin/python3', GT_SCRIPT, '--ros-args',
             '-p', f'use_sim_time:={str(use_sim_time).lower()}',
             '-p', f'world:={WORLD_NAME}',
             '-p', f'model:={ns}',
             '-p', 'base_frame:=base_footprint',
             '-r', f'/tf:=/{ns}/tf',
             '-r', f'/tf_static:=/{ns}/tf_static'],
        output='screen')

    cmd_vel_timeout = ExecuteProcess(
        name='cmd_vel_timeout',
        cmd=['/usr/bin/python3', CMD_VEL_TIMEOUT, '--ros-args', '-r', f'__ns:=/{ns}'],
        output='screen')

    return [robot_state_publisher, spawn, bridge, camera_bridge, ground_truth_localization,
            cmd_vel_timeout]


def generate_launch_description():
    gz_cmd = ['gz', 'sim', '-r', '-v', '4']
    gz_gui = ExecuteProcess(condition=UnlessCondition(LaunchConfiguration('headless')),
                            name='gazebo', cmd=gz_cmd + [WORLD_FILE], output='screen')
    gz_headless = ExecuteProcess(condition=IfCondition(LaunchConfiguration('headless')),
                                 name='gazebo', cmd=gz_cmd + ['-s', WORLD_FILE], output='screen')

    clock_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
        output='screen', arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])

    ld = LaunchDescription(ARGUMENTS)
    ld.add_action(gz_gui)
    ld.add_action(gz_headless)
    ld.add_action(clock_bridge)
    ld.add_action(OpaqueFunction(function=robot_nodes))
    return ld
