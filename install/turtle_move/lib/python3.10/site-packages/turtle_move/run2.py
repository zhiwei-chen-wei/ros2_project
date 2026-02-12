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
        self.turtle_pose = Pose()
 
        #set waypoint in list
        self.waypoint = [Point(x = 9.6, y = 0.3),Point(x = 3.4, y = 10.7),Point(x = 0.9, y = 1.6)]
        self.current_wp = 0
 
    def got_turtle_pose(self, msg):
        twist = Twist()
        goal = Point()
        if self.current_wp >= len(self.waypoint):
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.vel_publisher.publish(twist)
            return
 
        goal = self.waypoint[self.current_wp]
 
        self.turtle_pose.x = msg.x
        self.turtle_pose.y = msg.y
 
        x = goal.x - self.turtle_pose.x
        y = goal.y - self.turtle_pose.y
        distance = math.sqrt(x**2 + y**2)
 
        #control logic
        #calculate angle between turtle and goal
        angle_to_goal = math.atan2(y, x)
        #difference between and current turtle angle return angle that turtle need to rotate
        angle_diff = angle_to_goal - msg.theta
 
        #make it move goal velocity depend on how far turtle and goal are
        twist.linear.x = 1.0 * distance
        #make it rotate    
        twist.angular.z = 4.0 * angle_diff  
 
 
        print("Current pose x: ", self.turtle_pose.x, " Current pose y: ",self.turtle_pose.y)
 
        print(f'Calculated distance =',distance)
 
        if distance < 0.1:
            self.current_wp += 1
 
        # Publish velocity
        self.vel_publisher.publish(twist)
 
def main():
   
    rclpy.init(args=sys.argv)
    move_turtle = MoveTurtle()
 
    rclpy.spin(move_turtle)
 
    move_turtle.destroy_node()
    rclpy.shutdown()
 
 
if __name__ == '__main__':
    main()
 