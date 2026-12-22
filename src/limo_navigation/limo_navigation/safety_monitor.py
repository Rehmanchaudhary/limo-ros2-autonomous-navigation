"""Lidar safety monitor: publishes a stop flag for close obstacles.

Subscribes to /scan and publishes std_msgs/Bool on /safety/stop using a
forward sector with hysteresis, so downstream controllers can pause
motion before the Nav2 costmap has to react.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from limo_navigation.patrol_logic import (
    nearest_obstacle_ahead, safety_stop_required)


class SafetyMonitor(Node):
    def __init__(self):
        super().__init__('safety_monitor')
        self.declare_parameter('sector_deg', 60.0)
        self.declare_parameter('stop_distance', 0.35)
        self.declare_parameter('clear_distance', 0.50)
        self._stopped = False
        self._publisher = self.create_publisher(Bool, 'safety/stop', 10)
        self.create_subscription(LaserScan, 'scan', self._on_scan, 10)

    def _on_scan(self, scan):
        closest = nearest_obstacle_ahead(
            scan.ranges, scan.angle_min, scan.angle_increment,
            sector_deg=float(self.get_parameter('sector_deg').value),
            max_range=scan.range_max)
        stopped = safety_stop_required(
            closest,
            stop_distance=float(self.get_parameter('stop_distance').value),
            clear_distance=float(
                self.get_parameter('clear_distance').value),
            currently_stopped=self._stopped)
        if stopped != self._stopped:
            self._stopped = stopped
            self.get_logger().warn(
                f'Safety stop {"ON" if stopped else "OFF"} '
                f'(closest obstacle: {closest})')
        message = Bool()
        message.data = self._stopped
        self._publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
