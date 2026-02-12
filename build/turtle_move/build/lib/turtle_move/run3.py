import rclpy
from rclpy.node import Node
from turtlesim.msg import Pose
from geometry_msgs.msg import Twist
import math
import sys
import time
from typing import Tuple, Optional
from geometry_msgs.msg import Point
 
class WaypointFollower(Node):

    def __init__(self):
        super().__init__('waypoint_follower')

        self.publisher = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.subscriber = self.create_subscription(Pose, '/turtle1/pose', self.pose_callback, 10)

        self.pose = None
        self.timer = self.create_timer(0.1, self.control_loop)

        # Waypoints
        self.waypoints = [
            # (1.2, 8.9),  # Waypoint 1
            # (10.4, 2.7),  # Waypoint 2
            # (4.5, 6.1),  # Waypoint 3
            # (9.6, 0.3),  # Waypoint 4
            # (3.4, 10.7),  # Waypoint 5
            # (0.9, 1.6),  # Waypoint 6           
            (6.8, 4.0),  # Waypoint 7
            (7.2, 9.4)   # Waypoint 8
        ]
        
        self.distances = []
        for i in range(len(self.waypoints) - 1):
            x1, y1 = self.waypoints[i]
            x2, y2 = self.waypoints[i + 1]
            d = math.sqrt((x2 - x1)**2 + (y2 - y1)**2)
            self.distances.append(d)

        self.current_waypoint_index = 0
        self.pausing = False
        self.pause_start_time = None
        self.just_started = True
        self.finished = False

    def pose_callback(self, msg):
        self.pose = msg

    def control_loop(self):
        if self.pose is None or self.finished:
            return

        if self.just_started:
            if self.current_waypoint_index > 0:
                d = self.distances[self.current_waypoint_index - 1]
                self.get_logger().info(f"Distance to waypoint {self.current_waypoint_index + 1}: {d:.2f}")
            else:
                self.get_logger().info("Starting movement to first waypoint")
            self.just_started = False

        if self.pausing:
            if time.time() - self.pause_start_time >= 2.0:
                self.get_logger().info("Resuming to next waypoint...")
                self.pausing = False
                self.current_waypoint_index += 1
                self.just_started = True

                if self.current_waypoint_index >= len(self.waypoints):
                    self.get_logger().info("All waypoints reached!")
                    self.finished = True
            else:
                self.publisher.publish(Twist()) 
                return

        if self.current_waypoint_index >= len(self.waypoints):
            return

        target_x, target_y = self.waypoints[self.current_waypoint_index]
        distance = math.sqrt((target_x - self.pose.x) ** 2 + (target_y - self.pose.y) ** 2)

        angle_to_goal = math.atan2(target_y - self.pose.y, target_x - self.pose.x)
        angle_diff = self.normalize_angle(angle_to_goal - self.pose.theta)

        msg = Twist()

        if distance > 0.1:
            msg.linear.x = 2.0 * distance
            msg.angular.z = 2.0 * angle_diff
        else:
            self.get_logger().info(f"Reached waypoint {self.current_waypoint_index + 1}, pausing for 2 seconds")
            self.pausing = True
            self.pause_start_time = time.time()
            self.publisher.publish(Twist())
            return

        self.publisher.publish(msg)

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle

def main(args=None):
    rclpy.init(args=args)
    node = WaypointFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()