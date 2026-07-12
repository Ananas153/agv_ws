import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32
from geometry_msgs.msg import Twist


class LineFollower(Node):

    def __init__(self):
        super().__init__("line_follower")

        self.line_detected = False
        self.line_error = 0.0
        self.running = False

        self.declare_parameter("linear_speed", 0.10)
        self.declare_parameter("kp", 1.7)
        self.declare_parameter("max_angular", 2.5)

        self.sub_error = self.create_subscription(
            Float32, "/line_error", self.error_callback, 10
        )
        self.sub_detected = self.create_subscription(
            Bool, "/line_detected", self.detected_callback, 10
        )
        self.sub_running = self.create_subscription(
            Bool, "/mission_running", self.running_callback, 10
        )

        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)

        self.timer = self.create_timer(0.02, self.control_loop)

        self.get_logger().info("LineFollower node started")

    def error_callback(self, msg):
        self.line_error = msg.data

    def detected_callback(self, msg):
        self.line_detected = msg.data

    def running_callback(self, msg):
        self.running = msg.data
        if not self.running:
            self.stop_robot()
            self.get_logger().info("Mission stopped")

    def control_loop(self):
        if not self.running or not self.line_detected:
            self.stop_robot()
            return

        linear_speed = self.get_parameter("linear_speed").value
        kp = self.get_parameter("kp").value
        max_angular = self.get_parameter("max_angular").value

        angular = -kp * self.line_error
        angular = max(-max_angular, min(max_angular, angular))

        speed_factor = 1.0 - abs(self.line_error) * 0.9
        adaptive_speed = linear_speed * max(0.2, speed_factor)

        twist = Twist()
        twist.linear.x = adaptive_speed
        twist.angular.z = angular
        self.pub_cmd.publish(twist)

    def stop_robot(self):
        self.pub_cmd.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = LineFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
