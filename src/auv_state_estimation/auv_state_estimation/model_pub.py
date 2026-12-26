import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


class AuvModelPub(Node):
    def __init__(self):
        super().__init__('auv_model_pub')
        self.pub = self.create_publisher(MarkerArray, '/auv/model', 10)
        self.timer = self.create_timer(0.5, self.publish_model)

    def publish_model(self):
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'auv_model'
        marker.id = 0
        marker.type = Marker.MESH_RESOURCE
        marker.action = Marker.ADD

        marker.mesh_resource = (
            'package://auv_state_estimation/mesh/eca_a9.dae'
        )
        marker.mesh_use_embedded_materials = True

        marker.pose.orientation.w = 1.0
        marker.scale.x = 1.0
        marker.scale.y = 1.0
        marker.scale.z = 1.0
        marker.color.a = 1.0
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0

        self.pub.publish(MarkerArray(markers=[marker]))


def main():
    rclpy.init()
    rclpy.spin(AuvModelPub())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
