import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from enum import Enum


class MissionState(Enum):
    IDLE = "IDLE"
    RUNNING = "RUNNING"
    PAUSED_OBSTACLE = "PAUSED_OBSTACLE"


class MissionManagerIrArray(Node):
    def __init__(self):
        super().__init__("mission_manager_ir_array")

        self.state = MissionState.IDLE
        self.line_detected = False
        self.obstacle_detected = False
        self.obstacle_clear_count = 0

        self.declare_parameter("obstacle_resume_delay", 3)

        self.create_service(Trigger, "/start_mission", self.handle_start)
        self.create_service(Trigger, "/stop_mission", self.handle_stop)

        self.create_subscription(Bool, "/line_detected", self.on_line_detected, 10)
        self.create_subscription(
            Bool, "/obstacle_detected", self.on_obstacle_detected, 10
        )

        self.pub_running = self.create_publisher(Bool, "/mission_running", 10)
        self.pub_state = self.create_publisher(String, "/mission_state", 10)

        self.create_timer(0.1, self.update)

        self.get_logger().info(
            "MissionManagerIrArray ready — call /start_mission to begin"
        )

    def handle_start(self, request, response):
        self.state = MissionState.RUNNING
        self.obstacle_clear_count = 0
        self.get_logger().info("Mission STARTED")
        response.success = True
        response.message = "Mission started"
        return response

    def handle_stop(self, request, response):
        self.state = MissionState.IDLE
        self.obstacle_clear_count = 0
        self.get_logger().info("Mission STOPPED by user")
        response.success = True
        response.message = "Mission stopped"
        return response

    def on_line_detected(self, msg):
        self.line_detected = bool(msg.data)

    def on_obstacle_detected(self, msg):
        self.obstacle_detected = bool(msg.data)

    def update(self):
        if self.state == MissionState.IDLE:
            pass

        elif self.state == MissionState.RUNNING:
            if self.obstacle_detected:
                self.state = MissionState.PAUSED_OBSTACLE
                self.obstacle_clear_count = 0
                self.get_logger().warn("Obstacle detected — mission PAUSED")

        elif self.state == MissionState.PAUSED_OBSTACLE:
            resume_delay = int(self.get_parameter("obstacle_resume_delay").value)

            if self.obstacle_detected:
                self.obstacle_clear_count = 0
            else:
                self.obstacle_clear_count += 1
                if self.obstacle_clear_count >= resume_delay:
                    self.state = MissionState.RUNNING
                    self.obstacle_clear_count = 0
                    self.get_logger().info("Obstacle cleared — mission RESUMED")

        self.publish_state()

    def publish_state(self):
        running_msg = Bool()
        running_msg.data = self.state == MissionState.RUNNING
        self.pub_running.publish(running_msg)

        state_msg = String()
        state_msg.data = self.state.value
        self.pub_state.publish(state_msg)


def main(args=None):
    rclpy.init(args=args)
    node = MissionManagerIrArray()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
