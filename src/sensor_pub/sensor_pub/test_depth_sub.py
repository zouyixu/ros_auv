import rclpy
from rclpy.node import Node

from auv_interfaces.msg import AUVDepth


class DepthTestSubscriber(Node):

    def __init__(self):
        super().__init__("depth_test_sub")

        self.sub = self.create_subscription(
            AUVDepth,
            "/auv/depth",
            self.callback,
            10
        )

    def callback(self, msg):

        self.get_logger().info(
            f"Received: "
            f"depth={msg.depth:.2f} m "
            f"(valid={msg.depth_valid}), "
            f"altitude={msg.altitude:.2f} m "
            f"(valid={msg.altitude_valid}), "
            f"frame={msg.header.frame_id}"
        )


def main():
    rclpy.init()

    node = DepthTestSubscriber()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()