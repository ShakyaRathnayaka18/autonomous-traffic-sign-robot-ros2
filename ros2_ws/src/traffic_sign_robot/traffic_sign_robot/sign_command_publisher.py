import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist


class SignCommandPublisher(Node):
    def __init__(self):
        super().__init__("sign_command_publisher")
        self.sign_pub = self.create_publisher(String, "/traffic_sign", 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.get_logger().info(
            "Sign Command Publisher ready! Commands: straight, left, right, stop, speed50, no_entry, clear, q"
        )

    def publish_sign(self, sign: str):
        s_msg = String()
        s_msg.data = sign
        self.sign_pub.publish(s_msg)

        t_msg = Twist()
        if sign == "straight" or sign.startswith("speed"):
            t_msg.linear.x = 0.5
        elif sign == "left":
            t_msg.angular.z = 0.8
        elif sign == "right":
            t_msg.angular.z = -0.8
        self.cmd_pub.publish(t_msg)
        self.get_logger().info(
            f"Published /traffic_sign='{sign}' | /cmd_vel=(lin={t_msg.linear.x}, ang={t_msg.angular.z})"
        )


def main(args=None):
    rclpy.init(args=args)
    node = SignCommandPublisher()
    try:
        while rclpy.ok():
            cmd = input("Enter sign (straight/left/right/stop/speed50/no_entry/clear/q): ").strip().lower()
            if cmd in ("q", "quit", "exit"):
                break
            if cmd:
                node.publish_sign(cmd)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
