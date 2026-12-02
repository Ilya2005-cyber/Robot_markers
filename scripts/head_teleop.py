import rclpy
from rclpy.node import Node


from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray


class HeadTeleop(Node):
    def __init__(self):
        super().__init__('head_teleop')
        self.subscription = self.create_subscription(
            Twist,
            '/head/cmd_vel',
            self.joy_callback,
            10
        )

        self.publisher = self.create_publisher(
            Float64MultiArray,
            '/head_controller/commands',
            10
        )

        self.head_angle = 0.0
        self.angular_velocity = 0.0
        self.create_timer(0.02, self.timer_callback)
        self.last_cmd_time = self.get_clock().now()

    def joy_callback(self,msg):
        self.angular_velocity = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def timer_callback(self):
        elapsed = (
            self.get_clock().now() - self.last_cmd_time
        ).nanoseconds / 1e9

        if elapsed > 0.5:
            self.angular_velocity = 0.0

        dt = 0.02
        self.head_angle += self.angular_velocity *dt
        self.head_angle = max(
            -1.570796,
            min(self.head_angle, 1.570796)
        )

        msg = Float64MultiArray()
        msg.data = [self.head_angle]

        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    node = HeadTeleop()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()