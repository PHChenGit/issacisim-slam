#!/usr/bin/env python3
"""Bootstrap the AMR into slam_toolbox's map before frontier exploration starts.

The forward-only depth camera never observes the robot's own cell at startup, so
the occupancy map begins just *ahead* of the robot and Nav2 reports "robot out of
costmap bounds". If explore_lite starts in that state it finds no frontiers and
quits permanently. This node drives the robot gently forward (turning away from
walls) until its base is inside the map extent, then exits. The launch file
starts explore_lite on this process's exit, so exploration only begins once the
robot is genuinely on the map.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import (
    Buffer,
    TransformListener,
    LookupException,
    ConnectivityException,
    ExtrapolationException,
)

FORWARD_SPEED = 0.18      # m/s while clear ahead
TURN_SPEED = 0.5          # rad/s while a wall is close ahead
FRONT_BLOCK_DIST = 0.7    # m: obstacle distance that triggers a turn
EDGE_MARGIN = 0.3         # m inside the map extent before we call it "in bounds"
TIMEOUT_SEC = 120.0       # give up and let exploration try anyway


class ExploreBootstrap(Node):
    def __init__(self):
        super().__init__("explore_bootstrap")
        self.done = False
        self._map = None
        self._scan = None
        self.create_subscription(OccupancyGrid, "/map", self._on_map, 1)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 1)
        self._pub = self.create_publisher(Twist, "/cmd_vel_nav", 10)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._start = self.get_clock().now()
        self.create_timer(0.1, self._tick)
        self.get_logger().info("Bootstrap: driving robot into the map ...")

    def _on_map(self, msg):
        self._map = msg

    def _on_scan(self, msg):
        self._scan = msg

    def _robot_in_map(self):
        if self._map is None:
            return False
        try:
            tf = self._tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
        except (LookupException, ConnectivityException, ExtrapolationException):
            return False
        x = tf.transform.translation.x
        y = tf.transform.translation.y
        info = self._map.info
        ox, oy = info.origin.position.x, info.origin.position.y
        w = info.width * info.resolution
        h = info.height * info.resolution
        return (ox + EDGE_MARGIN) < x < (ox + w - EDGE_MARGIN) and \
               (oy + EDGE_MARGIN) < y < (oy + h - EDGE_MARGIN)

    def _front_blocked(self):
        if self._scan is None:
            return False
        n = len(self._scan.ranges)
        if n == 0:
            return False
        # central third of the scan = roughly straight ahead
        lo, hi = n // 3, 2 * n // 3
        window = [r for r in self._scan.ranges[lo:hi]
                  if self._scan.range_min < r < self._scan.range_max]
        return bool(window) and min(window) < FRONT_BLOCK_DIST

    def _tick(self):
        elapsed = (self.get_clock().now() - self._start).nanoseconds / 1e9

        if self._robot_in_map():
            self.get_logger().info("Robot is inside the map; bootstrap complete.")
            self._pub.publish(Twist())
            self.done = True
            return
        if elapsed > TIMEOUT_SEC:
            self.get_logger().warn("Bootstrap timed out; starting exploration anyway.")
            self._pub.publish(Twist())
            self.done = True
            return

        cmd = Twist()
        if self._front_blocked():
            cmd.angular.z = TURN_SPEED
        else:
            cmd.linear.x = FORWARD_SPEED
        self._pub.publish(cmd)


def main():
    rclpy.init()
    node = ExploreBootstrap()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
