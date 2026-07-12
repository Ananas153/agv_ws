import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


class MissionManager(Node):

    def __init__(self):
        super().__init__("mission_manager")

        self.running = False

        self.pub_running = self.create_publisher(Bool, "/mission_running", 10)

        self.srv_start = self.create_service(
            Trigger, "/start_mission", self.start_callback
        )
        self.srv_stop = self.create_service(
            Trigger, "/stop_mission", self.stop_callback
        )

        self.sub_detected = self.create_subscription(
            Bool, "/line_detected", self.detected_callback, 10
        )

        self.lost_count = 0
        self.lost_limit = 60

        self.resume_countdown = 0
        self.resume_delay_frames = 20  # ~0.33 sec at 60Hz (camera 60 frames per sec)

        self.timer = self.create_timer(0.1, self.publish_state)

        self.get_logger().info(
            "MissionManager node started — call /start_mission to begin"
        )

    def start_callback(self, request, response):
        self.running = True
        self.lost_count = 0
        response.success = True
        response.message = "Mission started"
        self.get_logger().info("Mission STARTED")
        return response

    def stop_callback(self, request, response):
        self.running = False
        response.success = True
        response.message = "Mission stopped"
        self.get_logger().info("Mission STOPPED by service call")
        return response

    def detected_callback(self, msg):
        if msg.data:
            self.lost_count = 0
            if not self.running:
                self.resume_countdown += 1
                if self.resume_countdown >= self.resume_delay_frames:
                    self.running = True
                    self.resume_countdown = 0
                    self.get_logger().info("Line redetected - mission AUTO-RESUMED")
        else:
            self.resume_countdown =0
            if self.running:
                self.lost_count += 1
                if self.lost_count >= self.lost_limit:
                    self.running = False
                    self.get_logger().warn("Line lost for too long — mission STOPPED")

    def publish_state(self):
        msg = Bool()
        msg.data = self.running
        self.pub_running.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
