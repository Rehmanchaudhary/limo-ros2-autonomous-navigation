"""Waypoint patrol node: sends goals to Nav2 in sequence.

Parameters:
  waypoints   'name,x,y,yaw_deg; ...' goals in the map frame
  loop        repeat the patrol when finished (default true)
  max_retries retries per goal before skipping it (default 1)
  dwell_sec   pause at each reached waypoint (default 2.0)
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node

from limo_navigation.patrol_logic import PatrolSequencer, parse_waypoints


class WaypointPatrol(Node):
    def __init__(self):
        super().__init__('waypoint_patrol')
        self.declare_parameter(
            'waypoints',
            'dock,0.0,0.0,0; north,2.0,1.5,90; '
            'east,3.5,-1.0,180; south,1.0,-2.0,-90')
        self.declare_parameter('loop', True)
        self.declare_parameter('max_retries', 1)
        self.declare_parameter('dwell_sec', 2.0)

        waypoints = parse_waypoints(
            self.get_parameter('waypoints').value)
        self._sequencer = PatrolSequencer(
            waypoints,
            max_retries=int(self.get_parameter('max_retries').value),
            loop=bool(self.get_parameter('loop').value))
        self._dwell = float(self.get_parameter('dwell_sec').value)
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._timer = self.create_timer(1.0, self._start)
        self.get_logger().info(
            f'Patrol ready with {len(waypoints)} waypoints; '
            'waiting for Nav2 action server.')

    def _start(self):
        self._timer.cancel()
        self._client.wait_for_server()
        self._send_current()

    def _send_current(self):
        waypoint = self._sequencer.current
        if waypoint is None:
            self.get_logger().info(
                f'Patrol finished. Visited: {self._sequencer.visited}, '
                f'skipped: {self._sequencer.skipped}')
            return
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = waypoint.x
        pose.pose.position.y = waypoint.y
        qx, qy, qz, qw = waypoint.quaternion()
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        goal.pose = pose
        self.get_logger().info(
            f'Navigating to {waypoint.name} '
            f'({waypoint.x:.2f}, {waypoint.y:.2f})')
        future = self._client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('Goal rejected by Nav2.')
            self._sequencer.report_failure()
            self._send_current()
            return
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future):
        status = future.result().status
        # action_msgs/GoalStatus: 4 = SUCCEEDED
        if status == 4:
            name = self._sequencer.current.name
            self.get_logger().info(f'Reached {name}; dwelling '
                                   f'{self._dwell:.1f}s.')
            self._sequencer.report_success()
            self._dwell_timer = self.create_timer(self._dwell, self._after_dwell)
        else:
            self.get_logger().warn(
                f'Goal failed with status {status}; retrying/skipping.')
            self._sequencer.report_failure()
            self._send_current()

    def _after_dwell(self):
        self._dwell_timer.cancel()
        self._send_current()


def main(args=None):
    rclpy.init(args=args)
    node = WaypointPatrol()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
