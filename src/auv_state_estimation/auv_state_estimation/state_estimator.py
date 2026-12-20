import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

import math
import numpy as np

from sensor_msgs.msg import Imu
from geometry_msgs.msg import TwistStamped, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

def rotate_vector(q, v):
    # 将机体坐标系向量转换到世界坐标系
    qv = np.array([q[0], q[1], q[2]])
    w = q[3]

    return (
        v
        + 2 * w * np.cross(qv, v)
        + 2 * np.cross(qv, np.cross(qv, v))
    )


class AUVStateEstimator(Node):

    def __init__(self):
        super().__init__('auv_state_estimator')

        # AUV 当前状态
        self.position = np.zeros(3)
        self.velocity = np.zeros(3)
        self.velocity_angular = np.zeros(3)

        # 四元数顺序：x, y, z, w
        self.orientation = np.array([0., 0., 0., 1.])

        self.last_imu_time = None
        self.last_dvl_time = None

        # 订阅传感器
        self.imu_sub = self.create_subscription(
            Imu,
            '/imu/data_raw',
            self.imu_callback,
            qos_profile_sensor_data
        )

        self.dvl_sub = self.create_subscription(
            TwistStamped,
            '/dvl/twist',
            self.dvl_callback,
            qos_profile_sensor_data
        )

        self.publish_timer = self.create_timer(
            0.1,
            self.timer_callback
        )
        # 发布位姿
        self.odom_pub = self.create_publisher(
            Odometry,
            '/auv/odometry',
            10
        )

        # 发布动态坐标变换
        self.tf_broadcaster = TransformBroadcaster(self)
        # 发布静态坐标变换
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        self.l_sonar=1.25
        self.q_sonar=[0.0, 0.0, 0.0, 1.0]
        self.get_logger().info('AUV State Estimator Started')

    @staticmethod
    def stamp_to_sec(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    #Update Orientation
    def imu_callback(self, msg):

        t = self.stamp_to_sec(msg.header.stamp)

        if self.last_imu_time is None:
            self.last_imu_time = t
            return

        dt = t - self.last_imu_time
        self.last_imu_time = t

        if dt <= 0 or dt > 0.5:
            return

        # 读取角速度
        self.velocity_angular = np.array([
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z
        ])

        # 读取四元数
        q = np.array([
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w
        ])

        # 四元数归一化
        norm = np.linalg.norm(q)

        if norm < 1e-12:
            return

        self.orientation = q / norm

    #Update Position
    def dvl_callback(self, msg):

        t = self.stamp_to_sec(msg.header.stamp)

        if self.last_dvl_time is None:
            self.last_dvl_time = t
            return

        dt = t - self.last_dvl_time
        self.last_dvl_time = t

        if dt <= 0 or dt > 0.5:
            return

        # DVL 机体坐标系速度
        self.velocity = np.array([
            msg.twist.linear.x,
            msg.twist.linear.y,
            msg.twist.linear.z
        ])

        # 转换到世界坐标系
        velocity_world = rotate_vector(
            self.orientation,
            self.velocity
        )

        # 更新位置
        self.position += velocity_world * dt

    def publish_odometry(self, stamp):

        odom = Odometry()

        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        # 位置
        odom.pose.pose.position.x = float(self.position[0])
        odom.pose.pose.position.y = float(self.position[1])
        odom.pose.pose.position.z = float(self.position[2])

        # 姿态
        q = self.orientation

        odom.pose.pose.orientation.x = float(q[0])
        odom.pose.pose.orientation.y = float(q[1])
        odom.pose.pose.orientation.z = float(q[2])
        odom.pose.pose.orientation.w = float(q[3])

        # 机体坐标系速度
        odom.twist.twist.linear.x = float(self.velocity[0])
        odom.twist.twist.linear.y = float(self.velocity[1])
        odom.twist.twist.linear.z = float(self.velocity[2])

        # 角速度
        odom.twist.twist.angular.x = float(self.velocity_angular[0])
        odom.twist.twist.angular.y = float(self.velocity_angular[1])
        odom.twist.twist.angular.z = float(self.velocity_angular[2])

        self.odom_pub.publish(odom)

    def publish_tf(self, stamp):
        # 发布 TF
        tf = TransformStamped()

        tf.header.stamp = stamp
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_link'

        tf.transform.translation.x = float(self.position[0])
        tf.transform.translation.y = float(self.position[1])
        tf.transform.translation.z = float(self.position[2])

        q = self.orientation
        tf.transform.rotation.x = float(q[0])
        tf.transform.rotation.y = float(q[1])
        tf.transform.rotation.z = float(q[2])
        tf.transform.rotation.w = float(q[3])

        self.tf_broadcaster.sendTransform(tf)

    def publish_static_tf(self,stamp):
        # 发布静态 TF
        tf = TransformStamped()

        tf.header.stamp = stamp
        tf.header.frame_id = 'base_link'
        tf.child_frame_id = 'sonar_link'

        tf.transform.translation.x = self.l_sonar
        tf.transform.translation.y = 0.0
        tf.transform.translation.z = 0.0

        q = [0.0, 0.0, 0.0, 1.0]  # 默认四元数，表示没有旋转
        tf.transform.rotation.x = float(q[0])
        tf.transform.rotation.y = float(q[1])
        tf.transform.rotation.z = float(q[2])
        tf.transform.rotation.w = float(q[3])

        self.static_tf_broadcaster.sendTransform(tf)

    def timer_callback(self):
        # 定时发布里程计和 TF
        stamp = self.get_clock().now().to_msg()
        self.publish_odometry(stamp)
        self.publish_tf(stamp)
        self.publish_static_tf(stamp)

def main(args=None):

    rclpy.init(args=args)

    node = AUVStateEstimator()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()