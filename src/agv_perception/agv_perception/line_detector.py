import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32
from cv_bridge import CvBridge
import cv2
import numpy as np


class LineDetector(Node):

    def __init__(self):
        super().__init__("line_detector")

        self.bridge = CvBridge()

        self.subscription = self.create_subscription(
            Image, "/bottom_camera/image_raw", self.image_callback, 10
        )

        self.pub_error = self.create_publisher(Float32, "/line_error", 10)
        self.pub_detected = self.create_publisher(Bool, "/line_detected", 10)
        self.pub_debug = self.create_publisher(Image, "/line_detector/debug_image", 10)

        self.get_logger().info("LineDetector node started")

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

        height, width, _ = frame.shape
        crop = frame[int(height * 0.5) : height, 0:width]

        hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
        lower_black = np.array([0, 0, 0])
        upper_black = np.array([180, 255, 80])
        mask = cv2.inRange(hsv, lower_black, upper_black)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        detected_msg = Bool()
        error_msg = Float32()

        if contours:
            largest = max(contours, key=cv2.contourArea)
            if cv2.contourArea(largest) > 200:
                M = cv2.moments(largest)
                if M["m00"] > 0:
                    cx = int(M["m10"] / M["m00"])
                    error = float(cx - width / 2) / (width / 2)
                    error_msg.data = error
                    detected_msg.data = True

                    cv2.drawContours(crop, [largest], -1, (0, 255, 0), 2)
                    cv2.circle(crop, (cx, crop.shape[0] // 2), 5, (0, 0, 255), -1)
                else:
                    detected_msg.data = False
            else:
                detected_msg.data = False
        else:
            detected_msg.data = False

        self.pub_error.publish(error_msg)
        self.pub_detected.publish(detected_msg)
        self.pub_debug.publish(self.bridge.cv2_to_imgmsg(crop, encoding="bgr8"))


def main(args=None):
    rclpy.init(args=args)
    node = LineDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
