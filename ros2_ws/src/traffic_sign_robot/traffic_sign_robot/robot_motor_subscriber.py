import urllib.request
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist


def sign_to_move(sign: str) -> str:
    if sign == "straight" or sign.startswith("speed"):
        return "forward"
    if sign == "backward":
        return "backward"
    if sign == "left":
        return "left"
    if sign == "right":
        return "right"
    return "stop"


class RobotMotorSubscriber(Node):
    def __init__(self):
        super().__init__("robot_motor_subscriber")
        self.declare_parameter("robot_ip", "172.20.10.3")
        self.robot_ip = self.get_parameter("robot_ip").get_parameter_value().string_value
        self.last_move = None

        self.sign_sub = self.create_subscription(
            String, "/traffic_sign", self.on_traffic_sign, 10
        )
        self.cmd_sub = self.create_subscription(
            Twist, "/cmd_vel", self.on_cmd_vel, 10
        )
        self.get_logger().info(
            f"Robot Motor Subscriber ready! /traffic_sign & /cmd_vel -> ESP32-C3 motors ({self.robot_ip}/motor)"
        )

    def _send_motor(self, move: str):
        url = f"http://{self.robot_ip}/motor?move={move}"
        try:
            resp = urllib.request.urlopen(url, timeout=1.5).read().decode("utf-8", "replace").strip()
            self.get_logger().info(f"ESP32-C3 ({self.robot_ip}) acknowledged: {resp}")
        except Exception as e:
            self.get_logger().warn(f"Failed to reach ESP32-C3 at {url}: {e}")

    def on_traffic_sign(self, msg: String):
        sign = msg.data.strip().lower()
        if not sign:
            return
        move = sign_to_move(sign)
        if move == self.last_move and move != "stop":
            return
        self.last_move = move
        self.get_logger().info(f"[/traffic_sign] Recognized '{sign}' -> Motor: {move.upper()}")
        self._send_motor(move)

    def on_cmd_vel(self, msg: Twist):
        self.get_logger().info(
            f"[/cmd_vel] linear.x={msg.linear.x:.2f}, angular.z={msg.angular.z:.2f}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = RobotMotorSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
