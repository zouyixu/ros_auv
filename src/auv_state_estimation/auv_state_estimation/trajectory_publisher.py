import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped


class TrajectoryPublisher(Node):

    def __init__(self):
        super().__init__('trajectory_publisher')

        # 订阅 EKF 发布的位姿
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odometry/filtered',
            self.odom_callback,
            10
        )

        # 发布轨迹
        self.path_pub = self.create_publisher(
            Path,
            '/auv/trajectory',
            10
        )

        self.path = Path()
        self.path.header.frame_id = 'map'

        self.get_logger().info('Trajectory Publisher Started')

    def odom_callback(self, msg):
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose = msg.pose.pose

        self.path.header = msg.header
        self.path.poses.append(pose)

        self.path_pub.publish(self.path)


def main(args=None):
    rclpy.init(args=args)

    node = TrajectoryPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
