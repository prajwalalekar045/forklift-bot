"""Send the robot to one pose and wait for the result.

ros2 run forklift_nav goto X Y [YAW_RADIANS]
Example: ros2 run forklift_nav goto 0.765 2.0 0.0
"""
import math
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def make_pose(navigator, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--ros-args')]
    if len(args) < 2:
        print('usage: ros2 run forklift_nav goto X Y [YAW_RADIANS]')
        return 2
    x, y = float(args[0]), float(args[1])
    yaw = float(args[2]) if len(args) > 2 else 0.0

    rclpy.init()
    nav = BasicNavigator()
    nav.waitUntilNav2Active()
    nav.goToPose(make_pose(nav, x, y, yaw))
    while not nav.isTaskComplete():
        feedback = nav.getFeedback()
        if feedback:
            nav.get_logger().info(f'distance remaining: {feedback.distance_remaining:.2f} m',
                                  throttle_duration_sec=2.0)
    result = nav.getResult()
    print('result:', 'succeeded' if result == TaskResult.SUCCEEDED else str(result))
    rclpy.shutdown()
    return 0 if result == TaskResult.SUCCEEDED else 1


if __name__ == '__main__':
    sys.exit(main())
