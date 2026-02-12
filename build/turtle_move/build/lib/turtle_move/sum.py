import rclpy
from rclpy.node import Node
from turtlesim.msg import Pose
from geometry_msgs.msg import Twist, Point
import math
import sys
import time

class MoveTurtle1(Node):
    def __init__(self):
        super().__init__('move_turtle1')
 
        self.vel_publisher = self.create_publisher(Twist, 'turtle1/cmd_vel', 10)
        self.pose_subscriber = self.create_subscription(Pose, 'turtle1/pose', self.got_turtle_pose, 10)
        self.point_state = "point_one"
        self.wait_time = None
        self.turtle_pose = None
        self.finished = False
       
    def got_turtle_pose(self, msg):
        if msg is None:
            return
        self.turtle_pose = msg
        twist = Twist()
       
        if self.point_state == "point_one":
            self.point_one(twist)
        elif self.point_state == "point_two":
            self.point_two(twist)
        elif self.point_state == "point_three":
            self.point_three(twist)
        else:
            return

        self.vel_publisher.publish(twist)

        #initial for shutdown node
        if self.point_state == "complete":
            self.get_logger().info("MoveTurtle1 completed.")
            self.finished = True  # signal finish
 
    def point_one(self , twist):
        x1 = 1.2
        goal_x1 = self.turtle_pose.x - x1
        y1 = 8.9
        goal_y1 = self.turtle_pose.y - y1
        angle_base_1 = math.pi/2
        distance_1 = math.sqrt(((5.5 - x1)**2) + ((5.5 - y1)**2))
 
        if abs(goal_x1) > 0.1:
            twist.linear.x = 1.0 if goal_x1 < 0 else -1.0
        elif abs(self.normalize_angle(self.turtle_pose.theta - angle_base_1)) > 0.01 :
            twist.angular.z = 1.0 if (self.turtle_pose.theta - angle_base_1) < 0 else -1.0
        elif abs(goal_y1) > 0.1:
            twist.linear.x = 1.0 if goal_y1 < 0 else -1.0
        else:
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            if self.wait_time is None:
                self.wait_time = self.get_clock().now()
            elif (self.get_clock().now() - self.wait_time).nanoseconds > 2e9:
                self.point_state = "point_two"
                self.wait_time = None
 
        self.get_logger().info(f'start point to first way point have distance = {distance_1}')
        self.get_logger().info(f'waypoint 1 = ({self.turtle_pose.x} , {self.turtle_pose.y})')
 
    def point_two(self , twist):
        x2 = 10.4
        goal_x2 = x2 - self.turtle_pose.x
        y2 = 2.7
        goal_y2 =  y2 - self.turtle_pose.y
        angle_base_2 = math.pi/2
        distance_2 = math.sqrt(((x2 - 5.5)**2) + ((5.5 - y2)**2))
 
        if abs(goal_x2) > 0.05:
            if abs(self.normalize_angle(0.0 - self.turtle_pose.theta)) > 0.03:
                twist.angular.z = 1.0 if (0.0 - self.turtle_pose.theta) > 0 else -1.0
            else:
                twist.linear.x = 1.0 if goal_x2 > 0 else -1.0
        elif abs(goal_y2) > 0.05:
            if abs(self.normalize_angle(angle_base_2 - self.turtle_pose.theta)) > 0.03:
                twist.angular.z = 1.0 if (angle_base_2 - self.turtle_pose.theta) > 0 else -1.0
            else:
                twist.linear.x = 1.0 if goal_y2 > 0 else -1.0
        else:
            if self.wait_time is None:
                self.wait_time = self.get_clock().now()
            elif (self.get_clock().now() - self.wait_time).nanoseconds > 2e9:
                self.point_state = "point_three"
                self.wait_time = None
 
        self.get_logger().info(f'start point_one to second way point have distance = {distance_2}')
        self.get_logger().info(f'waypoint 2 = ({self.turtle_pose.x} , {self.turtle_pose.y})')
 
    def point_three(self , twist):
        x3 = 4.5
        goal_x3 = self.turtle_pose.x - x3
        y3 = 6.1
        goal_y3 = self.turtle_pose.y - y3
        angle_base_3 = math.pi/2
        distance_3 = math.sqrt(((5.5 - x3)**2) + ((5.5 - y3)**2))
 
        if abs(goal_x3) > 0.05:
            if abs(self.normalize_angle(0.0 - self.turtle_pose.theta)) > 0.03:
                twist.angular.z = 1.0 if (0.0 - self.turtle_pose.theta) > 0 else -1.0
            else:
                twist.linear.x = -1.0 if goal_x3 > 0 else 1.0
        elif abs(goal_y3) > 0.05:
            if abs(self.normalize_angle(angle_base_3 - self.turtle_pose.theta)) > 0.03:
                twist.angular.z = 1.0 if (angle_base_3 - self.turtle_pose.theta) > 0 else -1.0
            else:
                twist.linear.x = -1.0 if goal_y3 > 0 else 1.0
        else :
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            if self.wait_time is None:
                self.wait_time = self.get_clock().now()
            elif (self.get_clock().now() - self.wait_time).nanoseconds > 2e9:
                self.point_state = "complete"
                self.wait_time = None
 
        self.get_logger().info(f'start point_two to thirst way point have distance = {distance_3}')
        self.get_logger().info(f'waypoint 3 = ({self.turtle_pose.x} , {self.turtle_pose.y})')
       
    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle


class MoveTurtle2(Node):
    def __init__(self):
        super().__init__('move_turtle2')
        self.vel_publisher = self.create_publisher(Twist, 'turtle1/cmd_vel', 10)
        self.pose_subscriber = self.create_subscription(Pose, 'turtle1/pose', self.got_turtle_pose, 10)
        self.turtle_pose = Pose()
 
        self.waypoint = [Point(x=9.6, y=0.3), Point(x=3.4, y=10.7), Point(x=0.9, y=1.6)]
        self.current_wp = 0
        self.finished = False
 
    def got_turtle_pose(self, msg):
        twist = Twist()

        if self.current_wp >= len(self.waypoint):
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.vel_publisher.publish(twist)
            self.get_logger().info("MoveTurtle2 completed.")
            self.finished = True #another finish sign
            return
 
        goal = self.waypoint[self.current_wp]
 
        self.turtle_pose.x = msg.x
        self.turtle_pose.y = msg.y
 
        x = goal.x - self.turtle_pose.x
        y = goal.y - self.turtle_pose.y
        distance = math.sqrt(x**2 + y**2)
 
        angle_to_goal = math.atan2(y, x)
        angle_diff = angle_to_goal - msg.theta
 
        twist.linear.x = 1.0 * distance
        twist.angular.z = 4.0 * angle_diff
 
        self.get_logger().info(f"Current pose x: {self.turtle_pose.x} y: {self.turtle_pose.y}")
        self.get_logger().info(f'Calculated distance = {distance}')
 
        if distance < 0.1:
            self.current_wp += 1
 
        self.vel_publisher.publish(twist)


class MoveTurtle3(Node):
    def __init__(self):
        super().__init__('move_turtle3')

        self.publisher = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.subscriber = self.create_subscription(Pose, '/turtle1/pose', self.pose_callback, 10)

        self.pose = None
        self.timer = self.create_timer(0.1, self.control_loop)

        self.waypoints = [
            (6.8, 4.0),
            (7.2, 9.4)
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
                    return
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


def run(node_class):
    rclpy.init()
    node = node_class()
    try:
        while rclpy.ok() and not node.finished: #check if ros2 system still active and still not finished doing it's own work
            rclpy.spin_once(node, timeout_sec=0.1) #check if there are any task other than active ones
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
    time.sleep(0.5)  # give ROS time to cleanup

def main():
    run(MoveTurtle1)
    run(MoveTurtle2)
    run(MoveTurtle3)

if __name__ == '__main__':
    main()