import math

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

from go_to_goal_controller.controller import GoToGoalController

# Node creation
class GoToGoalNode(Node):

    def __init__(self):
        super().__init__('go_to_goal_node')

        # Goal Position
        self.goal_x = -3.0
        self.goal_y = 4.0

        # Shared controller
        self.controller = GoToGoalController()

        # Robot pose
        self.x = None
        self.y = None
        self.theta = None

        # Publisher
        self.cmd_vel_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # Subscriber
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        # Control loop : 20 Hz
        self.timer = self.create_timer(
            0.05,
            self.control_loop
        )

        self.get_logger().info('Go-To-Goal node initialized')

    def odom_callback(self, msg):

        # Extract position
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        # Extract orientation quaternion
        q = msg.pose.pose.orientation

        # Convert quaternion to yaw
        self.theta = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y**2 + q.z**2) 
        )

    def control_loop(self):

        # Wait until odometry is available
        if self.x is None or self.y is None or self.theta is None:
            return

        # Calculate distance to goal
        distance = math.hypot(
            self.goal_x - self.x,
            self.goal_y - self.y
        )

        # Check whether goal is reached 
        if distance < 0.05:

            msg = Twist()
            self.cmd_vel_pub.publish(msg)

            self.get_logger().info('Goal reached')

            self.timer.cancel()
            return
        
        # Calculate velocity using shared controller
        v, omega = self.controller.compute_velocity(
            self.x,
            self.y,
            self.theta,
            self.goal_x,
            self.goal_y
        )

        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = omega

        # Publish velocity
        self.cmd_vel_pub.publish(cmd)

def main(args=None):

    rclpy.init(args=args)

    node = GoToGoalNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        # Stop the robot before shutting down
        stop_msg = Twist()
        node.cmd_vel_pub.publish(stop_msg)

        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()


