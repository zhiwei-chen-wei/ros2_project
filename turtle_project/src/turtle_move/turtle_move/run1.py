import rclpy
from rclpy.node import Node
from turtlesim.msg import Pose
from geometry_msgs.msg import Twist
import math
import sys
import time
from typing import Tuple, Optional
from geometry_msgs.msg import Point

class MoveTurtle(Node):
    def __init__(self):
        super().__init__('move_turtle')
 
        self.vel_publisher = self.create_publisher(Twist, 'turtle1/cmd_vel', 10)
        self.pose_subscriber = self.create_subscription(Pose, 'turtle1/pose', self.got_turtle_pose, 10)
        self.point_state = "point_one"
        self.wait_time = None
        self.turtle_pose = None
       
 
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
 
    def point_one(self , twist):
            x1 = 1.2
            goal_x1 = self.turtle_pose.x - x1
            y1 = 8.9
       
            goal_y1 = self.turtle_pose.y - y1
            angle_base_1 = math.pi/2
            distance_1 = math.sqrt(((5.5 - x1)**2) + ((5.5 - y1)**2))
 
 
            if abs(goal_x1) > 0.1:
                twist.linear.x = 2.0 if goal_x1 < 0 else -2.0
       
            elif abs(self.normalize_angle(self.turtle_pose.theta - angle_base_1)) > 0.01 :
                twist.angular.z = 2.0 if (self.turtle_pose.theta - angle_base_1) < 0 else -2.0
           
            elif abs(goal_y1) > 0.1:
                twist.linear.x = 2.0 if goal_y1 < 0 else -2.0
            else :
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
                    twist.angular.z = 2.0 if (0.0 - self.turtle_pose.theta) > 0 else -2.0
                else:
                    twist.linear.x = 2.0 if goal_x2 > 0 else -2.0
 
 
            elif abs(goal_y2) > 0.05:
                if abs(self.normalize_angle(angle_base_2 - self.turtle_pose.theta)) > 0.03:
                    twist.angular.z = 2.0 if (angle_base_2 - self.turtle_pose.theta) > 0 else -2.0
                else:
                    twist.linear.x = 2.0 if goal_y2 > 0 else -2.0
       
 
            else:
                if self.wait_time is None:
                    self.wait_time = self.get_clock().now()
                elif (self.get_clock().now() - self.wait_time).nanoseconds > 2e9:
                    self.point_state = "point_three"
                    self.wait_time = None
 
 
            self.get_logger().info(f'start point_one to second way point have distance = {distance_2}')
            self.get_logger().info(f'waypoint 2 = ({self.turtle_pose.x} , {self.turtle_pose.y})')
 
 
    def point_three(self , twist):
            x3 = 4.5 #10.4
            goal_x3 = self.turtle_pose.x - x3
            y3 = 6.1 #2.7
            goal_y3 = self.turtle_pose.y - y3
            angle_base_3 = math.pi/2
            distance_3 = math.sqrt(((5.5 - x3)**2) + ((5.5 - y3)**2))
 
 
            if abs(goal_x3) > 0.05:
                if abs(self.normalize_angle(0.0 - self.turtle_pose.theta)) > 0.03:
                    twist.angular.z = 2.0 if (0.0 - self.turtle_pose.theta) > 0 else -2.0
                else:
                    twist.linear.x = -2.0 if goal_x3 > 0 else 2.0
 
 
            elif abs(goal_y3) > 0.05:
                if abs(self.normalize_angle(angle_base_3 - self.turtle_pose.theta)) > 0.03:
                    twist.angular.z = 2.0 if (angle_base_3 - self.turtle_pose.theta) > 0 else -2.0
                else:
                    twist.linear.x = -2.0 if goal_y3 > 0 else 2.0
 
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
 
def main():
   
    rclpy.init(args=sys.argv)
    move_turtle = MoveTurtle()
 
    rclpy.spin(move_turtle)
 
    move_turtle.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()