#!/usr/bin/env python3
"""Velocity command relay with a timeout, for robots whose Gazebo drive plugin
keeps the last command forever (the UGV02's gz DiffDrive: it kept driving into
the next wall after teleop or a crashed program stopped sending).

  cmd_vel (TwistStamped, from Nav2 / the HTN / teleop)  ->  cmd_vel_out (to the bridge)

Every command is passed on at once. When no command has come for `timeout_s`
(wall time, default 0.5 s, like Clearpath's twist_mux for the A300), a zero
command is sent, once per silence.

Started by sim/launch/idac_sim_ugv02.launch.py in the robot's namespace.
"""
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class CmdVelTimeout(Node):
    def __init__(self):
        super().__init__('cmd_vel_timeout')
        self.timeout_s = self.declare_parameter('timeout_s', 0.5).value
        self.pub = self.create_publisher(TwistStamped, 'cmd_vel_out', 10)
        self.create_subscription(TwistStamped, 'cmd_vel', self._on_cmd, 10)
        self._last = None            # wall time of the last command, None = stopped
        self.create_timer(0.05, self._check)
        self.get_logger().info(f'cmd_vel -> cmd_vel_out, zero after {self.timeout_s} s without a command')

    def _on_cmd(self, msg):
        self._last = time.monotonic()
        self.pub.publish(msg)

    def _check(self):
        if self._last is not None and time.monotonic() - self._last > self.timeout_s:
            self._last = None
            stop = TwistStamped()
            stop.header.stamp = self.get_clock().now().to_msg()
            stop.header.frame_id = 'base_link'
            self.pub.publish(stop)


def main():
    rclpy.init()
    node = CmdVelTimeout()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():        # a real error; after Ctrl+C the context is gone, that is fine
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
