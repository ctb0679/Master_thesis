#!/usr/bin/env python3
"""Drive the robot to a pose or a room: navbim plans, Nav2 follows.

  1. robot pose: TF map -> base_link (read from the robot's /<ns>/tf directly)
  2. path: navbim action /navbim_compute_path_to_pose with that pose as start
     (use_start=True; navbim's gpp_bim does not look the robot pose up itself)
  3. drive: Nav2 action /follow_path (controller_server, sim/config/controller.yaml)

Needs the simulation (sim/launch/idac_sim.launch.py) and navigation
(sim/launch/idac_nav.launch.py) running. Usage:
  /usr/bin/python3 sim/scripts/navbim_goto.py --room Lobby
  /usr/bin/python3 sim/scripts/navbim_goto.py --xy 36.68 23.96 [--yaw 1.57]
  /usr/bin/python3 sim/scripts/navbim_goto.py --robot ugv02 --room Lobby

Room targets are the room centres ("position") from the navbim JSON. A centre
can be blocked (furniture, or a room inside another room's outline); then
navbim reports GOAL_OCCUPIED and a pose has to be given with --xy.

NavbimGoTo is written so the HTN navigation backend (step 5) can reuse it.
"""
import argparse
import json
import math
import os
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath
from navbim_msgs.action import NavbimComputePathToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

from sim_robots import ROBOTS, robot as robot_profile

DEFAULT_NAV_MODEL = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..', 'data', 'IDAC_Model_preplanned.json')


def room_centres(nav_model_json):
    """{room name: (x, y)} from a navbim topological map JSON."""
    with open(nav_model_json) as f:
        nodes = json.load(f)['nodes']
    return {n['name']: (n['position']['x'], n['position']['y'])
            for n in nodes if n.get('type') == 'room'}


def yaw_quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class NavbimGoTo:
    """Plan with navbim and follow with Nav2, on an existing rclpy node."""

    def __init__(self, node, frame='map', robot_frame='base_link',
                 tf_topic='/a300_00000/tf', tf_static_topic='/a300_00000/tf_static',
                 controller='FollowPath'):
        self.node = node
        self.controller = controller      # FollowPath (MPPI) or FollowPathRPP, sim/config/controller.yaml
        self.frame = frame
        self.robot_frame = robot_frame
        # TF straight from the robot's own topic (map -> odom from
        # ground_truth_localization, odom -> base_link from the A300), not from
        # /tf: the copy onto /tf (tf_relay.py) once hung and the robot pose was
        # then missing. tf2_ros.TransformListener cannot be given a topic name,
        # so the buffer is filled here.
        self.tf_buffer = Buffer()
        dyn = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        static = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(TFMessage, tf_topic, self._on_tf, dyn)
        node.create_subscription(TFMessage, tf_static_topic, self._on_tf_static, static)
        self.plan_client = ActionClient(node, NavbimComputePathToPose,
                                        'navbim_compute_path_to_pose')
        self.follow_client = ActionClient(node, FollowPath, 'follow_path')

    def _on_tf(self, msg):
        for t in msg.transforms:
            self.tf_buffer.set_transform(t, 'navbim_goto')

    def _on_tf_static(self, msg):
        for t in msg.transforms:
            self.tf_buffer.set_transform_static(t, 'navbim_goto')

    def log(self, msg):
        self.node.get_logger().info(msg)

    def robot_pose(self, timeout=10.0):
        """Current robot pose as PoseStamped in self.frame."""
        end = time.monotonic() + timeout
        while True:
            try:
                t = self.tf_buffer.lookup_transform(self.frame, self.robot_frame, Time())
                break
            except Exception as e:
                if time.monotonic() > end:
                    raise RuntimeError(f'no TF {self.frame} -> {self.robot_frame}: {e}')
                rclpy.spin_once(self.node, timeout_sec=0.1)
        p = PoseStamped()
        p.header.frame_id = self.frame
        p.header.stamp = t.header.stamp
        p.pose.position.x = t.transform.translation.x
        p.pose.position.y = t.transform.translation.y
        p.pose.position.z = t.transform.translation.z
        p.pose.orientation = t.transform.rotation
        return p

    def _run(self, client, goal, timeout):
        """Send an action goal, wait for the result. -> (status, result)"""
        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError(f'action server {client._action_name} not available')
        fut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=10.0)
        handle = fut.result()
        if handle is None or not handle.accepted:
            return GoalStatus.STATUS_ABORTED, None
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, res, timeout_sec=timeout)
        if not res.done():
            handle.cancel_goal_async()
            return GoalStatus.STATUS_CANCELED, None
        return res.result().status, res.result().result

    def plan(self, x, y, yaw=None):
        """navbim path from the robot pose to (x, y). -> (path or None, info dict)"""
        start = self.robot_pose()
        goal = PoseStamped()
        goal.header.frame_id = self.frame
        goal.pose.position.x, goal.pose.position.y = float(x), float(y)
        q = yaw_quaternion(yaw or 0.0)
        (goal.pose.orientation.x, goal.pose.orientation.y,
         goal.pose.orientation.z, goal.pose.orientation.w) = q

        req = NavbimComputePathToPose.Goal()
        req.start, req.goal, req.use_start = start, goal, True
        status, result = self._run(self.plan_client, req, timeout=60.0)
        info = {'start': (start.pose.position.x, start.pose.position.y)}
        if status != GoalStatus.STATUS_SUCCEEDED or result is None or not result.path.poses:
            info['error'] = (f'navbim planning failed (status {status}, '
                             f'error_code {getattr(result, "error_code", "?")}: '
                             f'{getattr(result, "error_msg", "")})')
            return None, info
        path = result.path
        # navbim answers in its "ifc" frame. ifc = map (identity, navbim's
        # static ifc -> map), and the controller reads only the robot's TF,
        # which has no "ifc" frame, so relabel the path as "map".
        if path.header.frame_id == 'ifc':
            path.header.frame_id = self.frame
            for p in path.poses:
                p.header.frame_id = self.frame
        pts = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        info['path_length_m'] = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
        info['rooms'] = list(result.node_ids)
        # Without a requested yaw, finish facing along the last path segment,
        # so the goal checker does not make the robot turn on the spot.
        if yaw is None and len(pts) >= 2:
            (x0, y0), (x1, y1) = pts[-2], pts[-1]
            q = yaw_quaternion(math.atan2(y1 - y0, x1 - x0))
            o = path.poses[-1].pose.orientation
            o.x, o.y, o.z, o.w = q
        return path, info

    def go_to(self, x, y, yaw=None, timeout=600.0):
        """Plan and drive. -> (success, info dict)"""
        t0 = time.monotonic()
        path, info = self.plan(x, y, yaw)
        if path is None:
            return False, info
        self.log(f'navbim path: {info["path_length_m"]:.2f} m, {len(path.poses)} poses')
        req = FollowPath.Goal()
        req.path = path
        req.controller_id = self.controller
        req.goal_checker_id = 'general_goal_checker'
        req.progress_checker_id = 'progress_checker'
        status, result = self._run(self.follow_client, req, timeout=timeout)
        end = self.robot_pose()
        info['end'] = (end.pose.position.x, end.pose.position.y)
        info['error_to_goal_m'] = math.dist(info['end'], (x, y))
        info['time_s'] = time.monotonic() - t0
        if status != GoalStatus.STATUS_SUCCEEDED:
            info['error'] = (f'follow_path failed (status {status}, '
                             f'error_code {getattr(result, "error_code", "?")})')
            return False, info
        return True, info


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--room', help='room name from the navbim JSON, e.g. Lobby')
    g.add_argument('--xy', nargs=2, type=float, metavar=('X', 'Y'))
    ap.add_argument('--yaw', type=float, help='goal heading in rad (default: along the path)')
    ap.add_argument('--controller', default='FollowPath', choices=('FollowPath', 'FollowPathRPP'),
                    help='Nav2 controller: FollowPath = MPPI (default), FollowPathRPP = Regulated Pure Pursuit')
    ap.add_argument('--robot', default='a300', choices=list(ROBOTS),
                    help='simulated robot, as in idac_nav.launch.py robot:=... (default: %(default)s)')
    ap.add_argument('--nav-model', default=DEFAULT_NAV_MODEL,
                    help='navbim JSON with the room centres (default: %(default)s)')
    args = ap.parse_args()

    if args.room:
        centres = room_centres(args.nav_model)
        if args.room not in centres:
            ap.error(f'unknown room {args.room!r}; rooms: {", ".join(sorted(centres))}')
        x, y = centres[args.room]
    else:
        x, y = args.xy

    rclpy.init()
    node = Node('navbim_goto', parameter_overrides=[
        Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    try:
        r = robot_profile(args.robot)
        ok, info = NavbimGoTo(node, tf_topic=r['tf'], tf_static_topic=r['tf_static'],
                              controller=args.controller).go_to(x, y, args.yaw)
        target = args.room or f'({x:.2f}, {y:.2f})'
        print(('REACHED ' if ok else 'FAILED ') + target)
        for k, v in info.items():
            if isinstance(v, float):
                v = round(v, 2)
            elif isinstance(v, tuple):
                v = tuple(round(c, 3) for c in v)
            print(f'  {k}: {v}')
    finally:
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
