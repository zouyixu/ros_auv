import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Imu
from scipy.spatial.transform import Rotation
import numpy as np
from tf_transformations import (
    euler_from_quaternion,
    quaternion_from_euler
)

@staticmethod
def euler_to_quaternion(roll, pitch, yaw):

    cr = math.cos(roll / 2.0)
    sr = math.sin(roll / 2.0)

    cp = math.cos(pitch / 2.0)
    sp = math.sin(pitch / 2.0)

    cy = math.cos(yaw / 2.0)
    sy = math.sin(yaw / 2.0)

    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy
    )

def rotate_vector(v):
    """
    原始 IMU 坐标系 -> ROS REP-103

    R = [[1, 0,  0],
         [0, 0, -1],
         [0, 1,  0]]
    """
    return [
        v[0],
        -v[2],
        v[1]
    ]


def wrap_angle(angle):
    """归一化到 [-pi, pi)"""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def euler_to_quaternion(roll, pitch, yaw):
    """ZYX 欧拉角转换为 ROS 四元数 x,y,z,w"""

    cr = math.cos(roll / 2.0)
    sr = math.sin(roll / 2.0)

    cp = math.cos(pitch / 2.0)
    sp = math.sin(pitch / 2.0)

    cy = math.cos(yaw / 2.0)
    sy = math.sin(yaw / 2.0)

    return [
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy
    ]


class SensorConverter(Node):

    def __init__(self):
        super().__init__('sensor_converter')

        self.declare_parameter('imu_input', '/imu/data_raw')
        self.declare_parameter('imu_output', '/imu/data')
        self.declare_parameter('base_frame', 'base_link')
 
        imu_in = self.get_parameter('imu_input').value
        imu_out = self.get_parameter('imu_output').value

        self.base_frame = self.get_parameter(
            'base_frame'
        ).value

        self.imu_sub = self.create_subscription(
            Imu,
            imu_in,
            self.imu_callback,
            qos_profile_sensor_data
        )

        self.imu_pub = self.create_publisher(
            Imu,
            imu_out,
            10
        )

        self.get_logger().info(
            f'IMU converter started: {imu_in} -> {imu_out}'
        )

    def imu_callback(self, msg):

        out = Imu()

        out.header = msg.header
        out.header.frame_id = self.base_frame

        # ======================================
        # 1. Angular velocity
        # ======================================

        w = rotate_vector([
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z
        ])

        out.angular_velocity.x = w[0]
        out.angular_velocity.y = w[1]
        out.angular_velocity.z = w[2]

        # ======================================
        # 2. Linear acceleration
        # ======================================

        a = rotate_vector([
            msg.linear_acceleration.x,
            msg.linear_acceleration.y,
            msg.linear_acceleration.z
        ])

        out.linear_acceleration.x = a[0]
        out.linear_acceleration.y = a[1]
        out.linear_acceleration.z = a[2]

        # ======================================
        # 3. Orientation
        # ======================================
        """
        NED -> ENU 姿态四元数转换
        """
        q_old = [
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w
        ]

        # 提取 ROLL、PITCH、YAW
        roll, pitch, yaw = euler_from_quaternion(q_old)

        # 仅修改 YAW
        yaw_new = (np.pi / 2.0 - yaw + np.pi) % (2.0 * np.pi) - np.pi
        #yaw_new = wrap_angle(np.pi / 2.0 - yaw)
        # 重新生成四元数
        q_new = euler_to_quaternion(
            roll,
            pitch,
            yaw_new
        )

        # 写入消息
        out.orientation.x = q_new[0]
        out.orientation.y = q_new[1]
        out.orientation.z = q_new[2]
        out.orientation.w = q_new[3]



        # ======================================
        # 4. Covariance
        # ======================================
        
        out.orientation_covariance = msg.orientation_covariance

        out.angular_velocity_covariance = (
            msg.angular_velocity_covariance
        )

        out.linear_acceleration_covariance = (
            msg.linear_acceleration_covariance
        )


        # 5. Publish
        self.imu_pub.publish(out)


def main(args=None):

    rclpy.init(args=args)

    node = SensorConverter()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()