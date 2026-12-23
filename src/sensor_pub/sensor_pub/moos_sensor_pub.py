from sensor_pub.moos_client import MoosClient
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Imu
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import NavSatFix
from auv_interfaces.msg import AUVDepth
from tf_transformations import quaternion_from_euler
from auv_state_estimation.sensor_format_converter import (
    convert_imu_axis,
    convert_imu_orientation
)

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

OTHER_VARIABLES = [
    "NAV_DEPTH",
    "NAV_LAT",
    "NAV_LONG",
]

SAMPLING_VARIABLES = IMU_VARIABLES + DVL_VARIABLES + OTHER_VARIABLES
class MoosSensorBridge(Node):

    def __init__(self):

        super().__init__("moos_sensor_bridge")

        # ---------------- ROS 参数 ----------------
        #host, port, client_name, publish_rate, imu_frame, dvl_frame

        host = self.declare_parameter("host", "192.168.5.24").value
        port = self.declare_parameter("port", 9000).value
        client_name = self.declare_parameter("client_name", "pMoosSensorBridge").value
        rate = self.declare_parameter("publish_rate", 10.0).value
        self.imu_frame = self.declare_parameter("imu_frame", "base_link").value
        self.dvl_frame = self.declare_parameter("dvl_frame", "base_link").value
        self.gps_frame = self.declare_parameter("gps_frame", "base_link").value
        self.imu_topic = self.declare_parameter("imu_topic", "/imu/data_raw").value
        if rate <= 0:
            raise ValueError("publish_rate must be positive")

        # ---------------- ROS Publisher ----------------

        self.imu_pub = self.create_publisher(
            Imu,
            self.imu_topic,
            qos_profile_sensor_data
        )
        self.dvl_pub = self.create_publisher(
            TwistStamped,
            "/dvl/twist",
            qos_profile_sensor_data
        )
        self.gps_pub = self.create_publisher(
            NavSatFix,
            "/auv/gps",
            qos_profile_sensor_data
        )
        self.depth_pub = self.create_publisher(
            AUVDepth,
            "/auv/depth",
            qos_profile_sensor_data
        )

        # ---------------- MOOS Client ----------------

        self.moos = MoosClient(
            host,
            port,
            SAMPLING_VARIABLES,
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


    def publish_imu(self, data, stamp):

        required = IMU_VARIABLES

        if not all(key in data for key in required):
            return

        msg = Imu()

        msg.header.stamp = stamp
        msg.header.frame_id = self.imu_frame

        # Angular velocity: rad/s
        w, a = convert_imu_axis(
            [
                data["IMU_GX"],
                data["IMU_GY"],
                data["IMU_GZ"]
            ],
            [
                data["IMU_AX"],
                data["IMU_AY"],
                data["IMU_AZ"]
            ]
        )

        msg.angular_velocity.x = w[0]
        msg.angular_velocity.y = w[1]
        msg.angular_velocity.z = w[2]

        # Linear acceleration: m/s^2
        msg.linear_acceleration.x = a[0]
        msg.linear_acceleration.y = a[1]
        msg.linear_acceleration.z = a[2]

        # Euler angles: degrees -> radians, 并修正朝向
        roll, pitch, yaw = convert_imu_orientation([
            math.radians(data["IMU_ROLL"]),
            math.radians(data["IMU_PITCH"]),
            math.radians(data["IMU_HEADING"])
        ])

        q = quaternion_from_euler(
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
        msg.twist.linear.x = data["DVL_BI_lv"]
        msg.twist.linear.y = data["DVL_BI_tv"]
        msg.twist.linear.z = data["DVL_BI_nv"]

        # DVL does not directly provide angular velocity
        msg.twist.angular.x = 0.0
        msg.twist.angular.y = 0.0
        msg.twist.angular.z = 0.0

        self.dvl_pub.publish(msg)

    # ----------------------------------------------------
    # Publish GPS
    # ----------------------------------------------------

    def publish_gps(self, data, stamp):
        
        required = ["NAV_LAT", "NAV_LONG"]
        if not all(key in data for key in required):
            return

        try:
            latitude = float(data["NAV_LAT"])
            longitude = float(data["NAV_LONG"])
        except (TypeError, ValueError):
            return

        # Validate geographic coordinates
        if not (
            math.isfinite(latitude)
            and math.isfinite(longitude)
            and -90.0 <= latitude <= 90.0
            and -180.0 <= longitude <= 180.0
        ):
            return

        msg = NavSatFix()

        msg.header.stamp = stamp
        msg.header.frame_id = self.gps_frame

        # Geographic coordinates
        msg.latitude = latitude
        msg.longitude = longitude

        # Unknown ellipsoidal altitude
        msg.altitude = float("nan")

        # Covariance unknown
        msg.position_covariance_type = (
            NavSatFix.COVARIANCE_TYPE_UNKNOWN
        )

        self.gps_pub.publish(msg)

    # ----------------------------------------------------
    # Publish Depth
    # ----------------------------------------------------
    def publish_depth(self, data, stamp):

        msg = AUVDepth()

        if "NAV_DEPTH" in data:
            try:
                msg.depth = float(data["NAV_DEPTH"])
                msg.depth_valid = True
            except (TypeError, ValueError):
                pass

        if "DVL_BD_altitude" in data:
            try:
                msg.altitude = float(data["DVL_BD_altitude"])
                msg.altitude_valid = True
            except (TypeError, ValueError):
                pass

        msg.header.stamp = stamp
        msg.header.frame_id = self.dvl_frame

        self.depth_pub.publish(msg)

    # ----------------------------------------------------
    # Timer callback
    # ----------------------------------------------------

    def publish_sensors(self):

        data = self.moos.snapshot()

        stamp = self.get_clock().now().to_msg()

        self.publish_imu(data, stamp)
        self.publish_dvl(data, stamp)
        self.publish_gps(data, stamp)
        self.publish_depth(data, stamp)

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