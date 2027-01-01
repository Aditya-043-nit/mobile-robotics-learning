import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

class RobotSimulatorNode(Node):

    def __init__(self):
        super().__init__('robot_simulator_node')

        # Robot state
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # velocity commands
        self.v = 0.0
        self.omega = 0.0

        # Simulation timestamp
        self.dt = 0.05

        # Subscriber
        self.cmd_vel_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # Publisher
        self.odom_pub = self.create_publisher(
            Odometry,
            '/odom',
            10
        )

        # Timer
        self.timer = self.create_timer(
            self.dt,
            self.update_robot
        )

        self.get_logger().info('Robot simulator initialized')

    def cmd_vel_callback(self, msg):

        # Extract commanded linear velocity
        self.v = msg.linear.x

        # Extract commanded angular velocity
        self.omega = msg.angular.z

    def update_robot(self):

        # Update robot position
        self.x += self.v * math.cos(self.theta) * self.dt
        self.y += self.v * math.sin(self.theta) * self.dt

        # Update robot orientation
        self.theta += self.omega * self.dt

        # Normalize orientation
        self.theta = math.atan2(
            math.sin(self.theta),
            math.cos(self.theta)
        )

        self.publish_odometry()

    def publish_odometry(self):

        msg = Odometry()

        # Gives timestamp to each odometry message
        msg.header.stamp = self.get_clock().now().to_msg()

        # Frame information
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'

        # Publish robot position
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.position.z = 0.0

        # yaw into quaternion
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.theta / 2.0)

        # Publish velocity
        msg.twist.twist.linear.x = self.v
        msg.twist.twist.angular.z = self.omega

        self.odom_pub.publish(msg) 

def main(args=None):

    rclpy.init(args=args)

    node = RobotSimulatorNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()