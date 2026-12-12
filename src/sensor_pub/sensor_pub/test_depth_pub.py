import rclpy
from rclpy.node import Node

from auv_interfaces.msg import AUVDepth


class DepthTestPublisher(Node):

    def __init__(self):
        super().__init__("depth_test_pub")

        self.pub = self.create_publisher(
            AUVDepth,
            "/auv/depth",
            10
        )

        self.timer = self.create_timer(
            1.0,
            self.publish_depth
        )

        self.count = 0

    def publish_depth(self):

        msg = AUVDepth()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"

        msg.depth = 2.5 + 0.1 * self.count
        msg.altitude = 5.0

        msg.depth_valid = True
        msg.altitude_valid = True

        self.pub.publish(msg)

        self.get_logger().info(
            f"Published: depth={msg.depth:.2f} m, "
            f"altitude={msg.altitude:.2f} m"
        )

        self.count += 1


def main():
    rclpy.init()

    node = DepthTestPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()