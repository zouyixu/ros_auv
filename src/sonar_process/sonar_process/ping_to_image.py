#!/usr/bin/env python3

import math

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from sonar_interfaces.msg import Ping
from sensor_msgs.msg import Image


class PingToImage(Node):

    def __init__(self):
        super().__init__('ping_to_image')

        # -------------------------------
        # Parameters
        # -------------------------------
        self.declare_parameter('ping_topic', 'sonar/ping')
        self.declare_parameter('image_topic', 'sonar/image2')
        self.declare_parameter('fov', 80.0)
        # 输出正方形图像边长(像素)。640 已不低于声呐数据分辨率
        # (仿真 401x512), 更大的尺寸只会增大传输负担
        self.declare_parameter('image_size', 640)

        self.ping_topic = self.get_parameter(
            'ping_topic').value
        self.image_topic = self.get_parameter(
            'image_topic').value
        self.fov = self.get_parameter('fov').value
        self.image_size = self.get_parameter(
            'image_size').value

        if self.image_size <= 0:
            self.get_logger().warning(
                'Invalid image_size, using 640'
            )
            self.image_size = 640

        # -------------------------------
        # ROS publishers and subscribers
        # -------------------------------
        # BEST_EFFORT 订阅兼容 RELIABLE 与 BEST_EFFORT 发布端(如 rosbag 回放)
        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        self.subscription = self.create_subscription(
            Ping,
            self.ping_topic,
            self.ping_callback,
            qos
        )

        self.image_publisher = self.create_publisher(
            Image,
            self.image_topic,
            qos
        )

        # -------------------------------
        # Polar -> Cartesian remap tables
        # -------------------------------
        # 首次收到 Ping 或几何参数变化时重建
        self._map_x = None
        self._map_y = None
        self._geo_key = None

        self.get_logger().info(
            f'Subscribing: {self.ping_topic}, '
            f'Publishing: {self.image_topic}'
        )

    def _build_maps(self, n_ranges, n_beams, dr, r_max, bearings):
        """Build cv2.remap lookup tables for one ping geometry."""
        if bearings is not None:
            beams_deg = np.asarray(bearings, dtype=np.float32) * 0.01
            max_theta = math.radians(
                float(np.max(np.abs(beams_deg)))
            )
        else:
            max_theta = math.radians(self.fov / 2.0)

        # 完整扇形无畸变入画, 声呐位于图像底部中央
        size = self.image_size
        scale = min(
            size / r_max,
            size / (2.0 * r_max * math.sin(max_theta))
        )

        v = np.arange(size, dtype=np.float32)
        u = np.arange(size, dtype=np.float32)

        x_forward = (size - 1 - v) / scale
        y_cross = (u - (size - 1) * 0.5) / scale

        X, Y = np.meshgrid(x_forward, y_cross, indexing='ij')

        theta_deg = np.rad2deg(np.arctan2(Y, X))

        # 行 0 对应距离 0, 间距均匀, 整数坐标即像素中心
        self._map_y = (np.hypot(Y, X) / dr).astype(np.float32)

        if bearings is not None:
            order = np.argsort(beams_deg)
            beam_index = np.interp(
                theta_deg,
                beams_deg[order],
                order.astype(np.float32)
            )
            # np.interp 会把越界角度钳位到边缘波束,
            # 扇形外像素必须置为越界坐标以得到黑色背景
            beam_index[
                (theta_deg < beams_deg[order[0]])
                | (theta_deg > beams_deg[order[-1]])
            ] = -1.0
        else:
            beam_index = (
                theta_deg + 0.5 * self.fov
            ) * (n_beams - 1) / self.fov
            beam_index[
                np.abs(theta_deg) > 0.5 * self.fov
            ] = -1.0

        self._map_x = beam_index.astype(np.float32)

    def ping_callback(self, msg):

        # -------------------------------
        # 1. Read Ping metadata
        # -------------------------------
        n_ranges = msg.n_ranges
        n_beams = msg.n_beams

        if n_ranges <= 0 or n_beams <= 0:
            self.get_logger().warning(
                'Invalid sonar dimensions'
            )
            return

        # -------------------------------
        # 2. Geometry check and map build
        # -------------------------------
        if msg.range_resolution > 0:
            dr = float(msg.range_resolution)
            r_max = (n_ranges - 1) * dr
        else:
            dr = float(msg.range) / (n_ranges - 1)
            r_max = float(msg.range)

        if r_max <= 0 or dr <= 0:
            self.get_logger().warning(
                'Invalid sonar range settings'
            )
            return

        # Use actual beam bearings if available.
        # bearings unit: 0.01 degree.
        if len(msg.bearings) == n_beams:
            bearings = tuple(msg.bearings)
        else:
            bearings = None

        geo_key = (
            n_ranges,
            n_beams,
            dr,
            r_max,
            bearings,
            self.fov,
            self.image_size
        )

        if geo_key != self._geo_key:
            self._build_maps(
                n_ranges, n_beams, dr, r_max, bearings
            )
            self._geo_key = geo_key

        # -------------------------------
        # 3. Parse raw sonar data
        # -------------------------------
        if len(msg.ping_data) != n_ranges * n_beams:
            self.get_logger().warning(
                'data size wrong'
            )
            return

        frame = np.frombuffer(
            msg.ping_data, dtype=np.uint8
        ).reshape(n_ranges, n_beams)

        # -------------------------------
        # 4. Render sonar image
        # -------------------------------
        image = cv2.remap(
            frame,
            self._map_x,
            self._map_y,
            cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=0
        )

        # -------------------------------
        # 5. Publish sensor_msgs/Image
        # -------------------------------
        image_msg = Image()
        image_msg.header = msg.header
        image_msg.height = self.image_size
        image_msg.width = self.image_size
        image_msg.encoding = 'mono8'
        image_msg.is_bigendian = 0
        image_msg.step = self.image_size
        image_msg.data = image.tobytes()

        self.image_publisher.publish(image_msg)


def main(args=None):

    rclpy.init(args=args)

    node = PingToImage()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
