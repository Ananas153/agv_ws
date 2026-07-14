import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, UInt8MultiArray
from geometry_msgs.msg import Twist


class LineFollowerIrArray(Node):
    def __init__(self):
        super().__init__("line_follower_ir_array")

        self.running = False
        self.line_detected = False
        self.obstacle_detected = False
        self.bits = [0, 0, 0, 0, 0]

        self.declare_parameter("linear_speed", 0.10)
        self.declare_parameter("search_speed", 0.04)
        #kp = proportional gain
        #kd = derivative gain
        self.declare_parameter("kp", 1.7) #“How hard should I steer because I am off the line right now?”
        self.declare_parameter("kd", 0.6) #“How hard should I react because the error is changing too fast?”
        self.declare_parameter("max_angular", 2.5)
        self.declare_parameter("stop_on_obstacle", True)

        self.prev_error = 0.0
        self.last_error = 0.0
        self.last_stamp = self.get_clock().now()

        self.pattern_error = {
            "10000": -1.00,
            "11000": -0.85,
            "01000": -0.60,
            "01100": -0.30,
            "00100": 0.00,
            "00110": 0.30,
            "00010": 0.60,
            "00011": 0.85,
            "00001": 1.00,
            "11100": -0.70,
            "00111": 0.70,
            "11111": 0.00,
        }

        self.create_subscription(UInt8MultiArray, "/ir_array", self.array_callback, 10)
        self.create_subscription(Bool, "/line_detected", self.detected_callback, 10)
        self.create_subscription(Bool, "/obstacle_detected", self.obstacle_callback, 10)
        self.create_subscription(Bool, "/mission_running", self.running_callback, 10)

        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.timer = self.create_timer(0.02, self.control_loop)

        self.get_logger().info("LineFollowerIrArray node started")

    def array_callback(self, msg):
        if len(msg.data) >= 5:
            self.bits = [1 if int(v) > 0 else 0 for v in msg.data[:5]]

    def detected_callback(self, msg):
        self.line_detected = bool(msg.data)

    def obstacle_callback(self, msg):
        self.obstacle_detected = bool(msg.data)

    def running_callback(self, msg):
        self.running = bool(msg.data)
        if not self.running:
            self.stop_robot()

    def compute_error(self):
        pattern = "".join(str(v) for v in self.bits)
        if pattern in self.pattern_error:
            return self.pattern_error[pattern]

        active = sum(self.bits)
        if active == 0:
            return self.last_error

        weights = [-1.0, -0.5, 0.0, 0.5, 1.0]
        return sum(w * b for w, b in zip(weights, self.bits)) / float(active)

    def control_loop(self):
        if not self.running:
            self.stop_robot()
            return

        if (
            bool(self.get_parameter("stop_on_obstacle").value)
            and self.obstacle_detected
        ):
            self.stop_robot()
            return

        now = self.get_clock().now()
        dt = (now - self.last_stamp).nanoseconds / 1e9
        dt = max(dt, 1e-3)
        self.last_stamp = now

        error = self.compute_error()

        kp = float(self.get_parameter("kp").value)
        kd = float(self.get_parameter("kd").value)
        linear_speed = float(self.get_parameter("linear_speed").value)
        search_speed = float(self.get_parameter("search_speed").value)
        max_angular = float(self.get_parameter("max_angular").value)

        derivative = (error - self.prev_error) / dt
        angular = -(kp * error + kd * derivative)
        angular = max(-max_angular, min(max_angular, angular))

        cmd = Twist()

        if self.line_detected:
            speed_factor = 1.0 - min(1.0, abs(error)) * 0.85
            adaptive_speed = linear_speed * max(0.25, speed_factor)
            cmd.linear.x = adaptive_speed
            cmd.angular.z = angular
        else:
            cmd.linear.x = search_speed
            cmd.angular.z = angular

        self.pub_cmd.publish(cmd)

        self.prev_error = error
        self.last_error = error

    def stop_robot(self):
        self.pub_cmd.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = LineFollowerIrArray()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
