import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, Float32, UInt8MultiArray
from cv_bridge import CvBridge
import cv2
import numpy as np
import math


class LineDetectorIrArray(Node):

    def __init__(self):
        super().__init__("line_detector_ir_array")

        self.bridge = CvBridge()

        self.declare_parameter("topic_prefix", "/ir_sensor_")
        self.declare_parameter("threshold", 80)
        self.declare_parameter("on_ratio", 0.35)
        self.declare_parameter("invert_logic", False)
        self.declare_parameter("obstacle_topic", "/bfd1000/front_obstacle_scan")
        self.declare_parameter("obstacle_detect_threshold", 0.05)

        self.sensor_images = [None, None, None, None, None]
        self.sensor_stamps = [None, None, None, None, None]
        self.weights = [-2.0, -1.0, 0.0, 1.0, 2.0]
        self.last_error = 0.0
        self.latest_obstacle_distance = float("inf")
        self.obstacle_detected = False

        topic_prefix = self.get_parameter("topic_prefix").value
        for idx in range(5):
            topic = f"{topic_prefix}{idx + 1}/image_raw"
            self.create_subscription(
                Image,
                topic,
                lambda msg, i=idx: self.image_callback(msg, i),
                10,
            )

        self.pub_array = self.create_publisher(UInt8MultiArray, "/ir_array", 10)
        self.pub_error = self.create_publisher(Float32, "/line_error", 10)
        self.pub_detected = self.create_publisher(Bool, "/line_detected", 10)
        self.pub_obstacle_detected = self.create_publisher(
            Bool, "/obstacle_detected", 10
        )
        self.pub_obstacle_distance = self.create_publisher(
            Float32, "/obstacle_distance", 10
        )

        obstacle_topic = self.get_parameter("obstacle_topic").value
        self.create_subscription(LaserScan, obstacle_topic, self.obstacle_callback, 10)

        self.timer = self.create_timer(0.025, self.publish_array)

        self.get_logger().info("LineDetectorIrArray started")

    def image_callback(self, msg, idx):
        self.sensor_images[idx] = msg
        self.sensor_stamps[idx] = msg.header.stamp

    def sensor_to_bit(self, image_msg):
        threshold = int(self.get_parameter("threshold").value)
        on_ratio = float(self.get_parameter("on_ratio").value)
        invert_logic = bool(self.get_parameter("invert_logic").value)

        frame = self.bridge.imgmsg_to_cv2(image_msg, desired_encoding="bgr8")
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        h, w = gray.shape
        roi_h = max(2, int(h * 0.6))
        roi_w = max(2, int(w * 0.6))
        y0 = (h - roi_h) // 2
        x0 = (w - roi_w) // 2
        roi = gray[y0 : y0 + roi_h, x0 : x0 + roi_w]

        black_mask = roi < threshold
        ratio_black = float(np.count_nonzero(black_mask)) / float(roi.size)
        is_on = ratio_black >= on_ratio

        if invert_logic:
            is_on = not is_on

        return 1 if is_on else 0

    def publish_array(self):
        if any(img is None for img in self.sensor_images):
            return

        bits = [self.sensor_to_bit(img) for img in self.sensor_images]
        active = sum(bits)

        detected_msg = Bool()
        detected_msg.data = active > 0

        error_msg = Float32()
        if active > 0:
            weighted = sum(w * b for w, b in zip(self.weights, bits)) / float(active)
            self.last_error = float(weighted) / 2.0
            error_msg.data = self.last_error
        else:
            error_msg.data = self.last_error

        array_msg = UInt8MultiArray()
        array_msg.data = bits

        self.pub_array.publish(array_msg)
        self.pub_error.publish(error_msg)
        self.pub_detected.publish(detected_msg)

        obstacle_detected_msg = Bool()
        obstacle_detected_msg.data = self.obstacle_detected

        obstacle_distance_msg = Float32()
        if math.isfinite(self.latest_obstacle_distance):
            obstacle_distance_msg.data = float(self.latest_obstacle_distance)
        else:
            obstacle_distance_msg.data = float("inf")

        self.pub_obstacle_detected.publish(obstacle_detected_msg)
        self.pub_obstacle_distance.publish(obstacle_distance_msg)

    def obstacle_callback(self, msg):
        finite_ranges = [r for r in msg.ranges if math.isfinite(r) and (r >= 0.0)]
        if not finite_ranges:
            self.latest_obstacle_distance = float("inf")
            self.obstacle_detected = False
            return

        min_range = min(finite_ranges)
        threshold = float(self.get_parameter("obstacle_detect_threshold").value)

        self.latest_obstacle_distance = min_range
        self.obstacle_detected = min_range <= threshold


def main(args=None):
    rclpy.init(args=args)
    node = LineDetectorIrArray()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
