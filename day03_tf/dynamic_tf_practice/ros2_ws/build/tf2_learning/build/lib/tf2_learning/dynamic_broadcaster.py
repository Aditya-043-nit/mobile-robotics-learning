import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

class DynamicBroadcaster(Node):

    def __init__(self):
        super().__init__('dynamic_broadcaster')

        # Initialize transform broadcaster
        self.br = TransformBroadcaster(self)

        # Initialize timer (20 Hz)
        self.timer = self.create_timer(0.05,self.broadcast_transform)

        # Initialize variables
        self.time = 0.0
        self.radius = 1.0
        self.omega = 0.2
        self.dt = 0.05

    def broadcast_transform(self):
    
        # Calculate robot position in circular motion
        x = self.radius * math.cos(self.omega * self.time)
        y = self.radius * math.sin(self.omega * self.time)

        # Robot orientation while counter-clockwise motion (tangential angle)
        theta = self.omega * self.time + math.pi/2

        # Create transformation message

        t = TransformStamped()

        # Timestamp
        t.header.stamp = self.get_clock().now().to_msg()

        # Frame names
        t.header.frame_id = 'world'
        t.child_frame_id = 'base_link' 

        # Translation
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = 0.0

        # Convert yaw to quaternion
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = math.sin(theta / 2)
        t.transform.rotation.w = math.cos(theta / 2)

        # Publish transformation
        self.br.sendTransform(t)

        # Update simulation time
        self.time += self.dt

def main(args=None):

    rclpy.init(args=args)

    node = DynamicBroadcaster()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()




