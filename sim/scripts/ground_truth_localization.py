#!/usr/bin/env python3
"""Ground-truth localization for the Gazebo simulation: publishes map -> odom.

The robot's true pose comes straight from Gazebo (/world/<world>/dynamic_pose/info,
read with gz-transport, no bridge). The robot's own odometry (odom -> base_link,
from Clearpath's EKF) comes from TF. Then

    map -> odom = (map -> base_link, true) * (odom -> base_link)^-1

which is what AMCL would publish if it made no error. The Gazebo world frame is
the IFC frame, and navbim's ifc -> map is the identity, so "map" here = navbim's map.

Only x, y and yaw are used (the robot drives on a flat floor; Clearpath's odom is 2D).

Started by sim/launch/idac_sim.launch.py (localization:=ground_truth, the default).
By hand (in a clean terminal, see navbim_setup_log.md F):
  /usr/bin/python3 sim/scripts/ground_truth_localization.py --ros-args -p use_sim_time:=true \
      -r /tf:=/a300_00000/tf -r /tf_static:=/a300_00000/tf_static
"""
import math
import threading

import rclpy
from geometry_msgs.msg import TransformStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformListener


def yaw_of(q):
    """Yaw (rad) of a quaternion with fields x, y, z, w."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """2D poses (x, y, yaw): a * b."""
    ax, ay, ath = a
    bx, by, bth = b
    c, s = math.cos(ath), math.sin(ath)
    return (ax + c * bx - s * by, ay + s * bx + c * by, ath + bth)


def inverse(a):
    x, y, th = a
    c, s = math.cos(th), math.sin(th)
    return (-c * x - s * y, s * x - c * y, -th)


class GroundTruthLocalization(Node):
    def __init__(self):
        super().__init__('ground_truth_localization')
        self.world = self.declare_parameter('world', 'idac').value
        self.model = self.declare_parameter('model', 'a300_00000/robot').value
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        rate = self.declare_parameter('rate', 30.0).value

        # Clearpath publishes TF on /<namespace>/tf, so this node is started with
        # the remaps /tf:=/a300_00000/tf and /tf_static:=/a300_00000/tf_static.
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        tf_topic = self.resolve_topic_name('/tf')

        self._lock = threading.Lock()
        self._truth = None  # (x, y, yaw) of base_link in the world, latest
        self._gz = GzNode()
        topic = f'/world/{self.world}/dynamic_pose/info'
        if not self._gz.subscribe(Pose_V, topic, self._on_poses):
            raise RuntimeError(f'cannot subscribe to gz topic {topic}')

        self.create_timer(1.0 / rate, self._publish)
        self._warned = False
        self.get_logger().info(
            f'ground truth from gz {topic} (model "{self.model}"), '
            f'publishing {self.map_frame} -> {self.odom_frame} on {tf_topic}')

    def _on_poses(self, msg):
        model = base = None
        for p in msg.pose:
            if p.name == self.model:
                model = p
            elif p.name == self.base_frame:
                base = p
        if model is None:
            return
        world_model = (model.position.x, model.position.y, yaw_of(model.orientation))
        # Link poses in dynamic_pose/info are relative to their model.
        if base is not None:
            world_model = compose(
                world_model, (base.position.x, base.position.y, yaw_of(base.orientation)))
        with self._lock:
            self._truth = world_model

    def _publish(self):
        with self._lock:
            truth = self._truth
        if truth is None:
            return
        try:
            t = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
        except Exception as e:  # odom not published yet
            if not self._warned:
                self.get_logger().warn(f'waiting for {self.odom_frame} -> {self.base_frame}: {e}')
                self._warned = True
            return
        tr = t.transform
        odom_base = (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))
        mx, my, mth = compose(truth, inverse(odom_base))

        out = TransformStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.map_frame
        out.child_frame_id = self.odom_frame
        out.transform.translation.x = mx
        out.transform.translation.y = my
        out.transform.rotation.z = math.sin(mth / 2.0)
        out.transform.rotation.w = math.cos(mth / 2.0)
        self.broadcaster.sendTransform(out)


def main():
    rclpy.init()
    node = GroundTruthLocalization()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
