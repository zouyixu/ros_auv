from moos_client import MoosClient
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Imu
from geometry_msgs.msg import TwistStamped

IMU_VARIABLES = [
    "IMU_GX", "IMU_GY", "IMU_GZ",
    "IMU_AX", "IMU_AY", "IMU_AZ",
    "IMU_ROLL", "IMU_PITCH", "IMU_HEADING",
]

DVL_VARIABLES = [
    "DVL_BI_tv",
    "DVL_BI_lv",
    "DVL_BI_nv",
    "DVL_BD_altitude",
]

# ============================================================
# ROS 2 节点
# ============================================================

class MoosSensorBridge(Node):

    def __init__(self):

        super().__init__("moos_sensor_bridge")

        # ---------------- ROS 参数 ----------------
        #host, port, client_name, publish_rate, imu_frame, dvl_frame

        self.declare_parameter("host", "192.168.5.24")
        self.declare_parameter("port", 9000)
        self.declare_parameter("client_name", "pMoosSensorBridge")
        self.declare_parameter("publish_rate", 10.0)
        self.declare_parameter("imu_frame", "imu_link")
        self.declare_parameter("dvl_frame", "dvl_link")

        host = self.get_parameter("host").value
        port = self.get_parameter("port").value
        client_name = self.get_parameter("client_name").value
        rate = self.get_parameter("publish_rate").value
        self.imu_frame = self.get_parameter("imu_frame").value
        self.dvl_frame = self.get_parameter("dvl_frame").value
        if rate <= 0:
            raise ValueError("publish_rate must be positive")

        # ---------------- ROS Publisher ----------------

        self.imu_pub = self.create_publisher(
            Imu,
            "/imu/data_raw",
            qos_profile_sensor_data
        )

        self.dvl_pub = self.create_publisher(
            TwistStamped,
            "/dvl/twist",
            qos_profile_sensor_data
        )

        # ---------------- MOOS Client ----------------

        self.moos = MoosClient(
            host,
            port,
            IMU_VARIABLES + DVL_VARIABLES,
            client_name
        )

        self.moos.start()

        self.get_logger().info(
            f"Connected to MOOSDB: {host}:{port}"
        )

        # ---------------- ROS Timer ----------------

        self.timer = self.create_timer(
            1.0 / rate,
            self.publish_sensors
        )

    # ----------------------------------------------------
    # Euler -> Quaternion
    # ----------------------------------------------------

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

    # ----------------------------------------------------
    # Publish IMU
    # ----------------------------------------------------

    def publish_imu(self, data, stamp):

        required = IMU_VARIABLES

        if not all(key in data for key in required):
            return

        msg = Imu()

        msg.header.stamp = stamp
        msg.header.frame_id = self.imu_frame

        # Angular velocity: rad/s
        msg.angular_velocity.x = data["IMU_GX"]
        msg.angular_velocity.y = data["IMU_GY"]
        msg.angular_velocity.z = data["IMU_GZ"]

        # Linear acceleration: m/s^2
        msg.linear_acceleration.x = data["IMU_AX"]
        msg.linear_acceleration.y = data["IMU_AY"]
        msg.linear_acceleration.z = data["IMU_AZ"]

        # Euler angles: degrees -> radians
        roll = math.radians(data["IMU_ROLL"])
        pitch = math.radians(data["IMU_PITCH"])
        yaw = math.radians(data["IMU_HEADING"])

        q = self.euler_to_quaternion(
            roll, pitch, yaw
        )

        msg.orientation.x = q[0]
        msg.orientation.y = q[1]
        msg.orientation.z = q[2]
        msg.orientation.w = q[3]

        # Covariance unknown
        # Zero covariance means unknown covariance.
        self.imu_pub.publish(msg)

    # ----------------------------------------------------
    # Publish DVL
    # ----------------------------------------------------

    def publish_dvl(self, data, stamp):

        required = [
            "DVL_BI_tv",
            "DVL_BI_lv",
            "DVL_BI_nv",
        ]

        if not all(key in data for key in required):
            return

        msg = TwistStamped()

        msg.header.stamp = stamp
        msg.header.frame_id = self.dvl_frame

        # Linear velocity: m/s
        msg.twist.linear.x = data["DVL_BI_tv"]
        msg.twist.linear.y = data["DVL_BI_lv"]
        msg.twist.linear.z = data["DVL_BI_nv"]

        # DVL does not directly provide angular velocity
        msg.twist.angular.x = 0.0
        msg.twist.angular.y = 0.0
        msg.twist.angular.z = 0.0

        self.dvl_pub.publish(msg)

    # ----------------------------------------------------
    # Timer callback
    # ----------------------------------------------------

    def publish_sensors(self):

        data = self.moos.snapshot()

        stamp = self.get_clock().now().to_msg()

        self.publish_imu(data, stamp)
        self.publish_dvl(data, stamp)

    # ----------------------------------------------------
    # Shutdown
    # ----------------------------------------------------

    def destroy_node(self):

        self.get_logger().info(
            "Closing MOOS connection..."
        )

        self.moos.close()

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = MoosSensorBridge()

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except Exception as exc:
        print(f"Node error: {exc}")

    finally:

        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
