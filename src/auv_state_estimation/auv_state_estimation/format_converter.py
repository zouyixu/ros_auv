import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Imu
from geometry_msgs.msg import TwistStamped, TwistWithCovarianceStamped
from tf_transformations import (
    euler_from_quaternion,
    quaternion_from_euler
)

from auv_state_estimation.sensor_format_converter import (
    convert_imu_axis,
    convert_imu_orientation,
    rectify_dvl
)
    

class SensorConverter(Node):

    def __init__(self):
        super().__init__('sensor_converter')

        self.declare_parameter('imu_input', '/imu/data_raw')
        self.declare_parameter('imu_output', '/imu/data')
        self.declare_parameter('dvl_input', '/dvl/twist')
        self.declare_parameter('dvl_output', '/dvl/twist_cov')
        self.declare_parameter('base_frame', 'base_link')
 
        imu_in = self.get_parameter('imu_input').value
        imu_out = self.get_parameter('imu_output').value
        dvl_in = self.get_parameter('dvl_input').value
        dvl_out = self.get_parameter('dvl_output').value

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

        self.dvl_sub = self.create_subscription(
            TwistStamped,
            dvl_in,
            self.dvl_callback,
            qos_profile_sensor_data
        )

        self.dvl_pub = self.create_publisher(
            TwistWithCovarianceStamped,
            dvl_out,
            10
        )

        self.get_logger().info(
            f'IMU converter started: {imu_in} -> {imu_out}'
        )
        self.get_logger().info(
            f'DVL converter started: {dvl_in} -> {dvl_out}'
        )

    def imu_callback(self, msg):

        out = Imu()

        out.header = msg.header
        out.header.frame_id = self.base_frame

        # ======================================
        # 1. Angular velocity
        # ======================================

        w, a = convert_imu_axis(
            [
                msg.angular_velocity.x,
                msg.angular_velocity.y,
                msg.angular_velocity.z
            ],
            [
                msg.linear_acceleration.x,
                msg.linear_acceleration.y,
                msg.linear_acceleration.z
            ]
        )

        out.angular_velocity.x = w[0]
        out.angular_velocity.y = w[1]
        out.angular_velocity.z = w[2]

        # ======================================
        # 2. Linear acceleration
        # ======================================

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

        # 提取 ROLL、PITCH、YAW 并修正 YAW
        roll, pitch, yaw_new = convert_imu_orientation(
            euler_from_quaternion(q_old)
        )

        # 重新生成四元数
        q_new = quaternion_from_euler(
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

    def dvl_callback(self, msg):

        out = TwistWithCovarianceStamped()

        out.header = msg.header
        out.header.frame_id = self.base_frame

        v = rectify_dvl([
            msg.twist.linear.x,
            msg.twist.linear.y,
            msg.twist.linear.z
        ])

        out.twist.twist.linear.x = v[0]
        out.twist.twist.linear.y = v[1]
        out.twist.twist.linear.z = v[2]

        out.twist.twist.angular = msg.twist.angular

        # 协方差保持全零，表示未知
        self.dvl_pub.publish(out)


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