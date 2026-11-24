#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class DriveStraight(Node):
    def __init__(self):
        super().__init__('drive_straight')

        self.throttle_pub = self.create_publisher(
            Float32, '/autodrive/nigel_1/throttle_command', 10
        )
        self.steering_pub = self.create_publisher(
            Float32, '/autodrive/nigel_1/steering_command', 10
        )

        self.timer = self.create_timer(0.1, self.send_commands)
        self.get_logger().info('Driving straight. Press Ctrl+C to stop.')

    def send_commands(self):
        throttle = Float32()
        throttle.data = 1.5
        
        self.throttle_pub.publish(throttle)

        steering = Float32()
        steering.data = 0.0
        self.steering_pub.publish(steering)


def main(args=None):
    rclpy.init(args=args)
    node = DriveStraight()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Request zero throttle when stopping.
        stop = Float32()
        stop.data = 0.0
        node.throttle_pub.publish(stop)

        steering = Float32()
        steering.data = 0.0
        node.steering_pub.publish(steering)

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
