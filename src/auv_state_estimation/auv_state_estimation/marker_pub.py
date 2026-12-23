import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Pose, Point
from builtin_interfaces.msg import Duration

class AuvMarker(Node):
    def __init__(self):
        super().__init__('auv_marker')
        self.pub = self.create_publisher(Marker, 'auv_marker', 10)
        self.timer = self.create_timer(0.1, self.publish_marker)

    def publish_marker(self):
        m = Marker()
        m.header.frame_id = 'base_link'          # 或 'odom' / 'base_link'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'auv'
        m.id = 0
        m.type = Marker.CUBE               # 简单几何体
        m.action = Marker.ADD
        m.pose.position.x = 0.0
        m.pose.position.y = 0.0
        m.pose.position.z = 0.0
        m.pose.orientation.w = 1.0
        m.scale.x = 1.0                    # 长
        m.scale.y = 0.5                    # 宽
        m.scale.z = 0.5                    # 高
        m.color.r = 0.0
        m.color.g = 0.5
        m.color.b = 1.0
        m.color.a = 1.0
        m.lifetime = Duration(sec=0, nanosec=200_000_000)
        self.pub.publish(m)

def main():
    rclpy.init()
    rclpy.spin(AuvMarker())
    rclpy.shutdown()

if __name__ == '__main__':
    main()