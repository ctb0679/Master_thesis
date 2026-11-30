#!/usr/bin/env python3
"""Copy the Clearpath robot's TF (/a300_00000/tf, /a300_00000/tf_static) onto
/tf and /tf_static, for RViz and navbim's own nodes (room tracker, costmaps).
The controller and navbim_goto.py read /a300_00000/tf directly: in one run this
relay stopped after the first message (process alive, gone from the ROS graph,
cause unknown), and nothing that drives the robot should depend on it.

One direction only (robot -> global), so there is no loop. /tf_static is
"latched" (transient local) and has several publishers, so all static
transforms seen so far are kept and re-sent together, otherwise a late
subscriber would get only the last one.

Started by sim/launch/idac_nav.launch.py.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


class TfRelay(Node):
    def __init__(self):
        super().__init__('tf_relay')
        ns = self.declare_parameter('robot_namespace', 'a300_00000').value

        dyn = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        static = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.pub_tf = self.create_publisher(TFMessage, '/tf', dyn)
        self.pub_static = self.create_publisher(TFMessage, '/tf_static', static)
        self.static = {}  # child_frame_id -> TransformStamped

        self._first = True
        self.create_subscription(TFMessage, f'/{ns}/tf', self._on_tf, dyn)
        self.create_subscription(TFMessage, f'/{ns}/tf_static', self._on_static, static)
        self.get_logger().info(f'relaying /{ns}/tf -> /tf and /{ns}/tf_static -> /tf_static')

    def _on_tf(self, msg):
        if self._first:
            self._first = False
            self.get_logger().info('first /tf message relayed')
        self.pub_tf.publish(msg)

    def _on_static(self, msg):
        changed = False
        for t in msg.transforms:
            old = self.static.get(t.child_frame_id)
            if old is None or old != t:
                self.static[t.child_frame_id] = t
                changed = True
        if changed:
            self.pub_static.publish(TFMessage(transforms=list(self.static.values())))


def main():
    rclpy.init()
    node = TfRelay()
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
