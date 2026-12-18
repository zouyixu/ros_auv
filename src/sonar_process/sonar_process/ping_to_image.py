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
        # 输出图像高度固定(像素), 宽度根据声呐开角动态确定:
        # 开角 130 度 -> 宽 871, 开角 80 度 -> 宽 618
        self.declare_parameter('image_height', 480)

        self.ping_topic = self.get_parameter(
            'ping_topic').value
        self.image_topic = self.get_parameter(
            'image_topic').value
        self.fov = self.get_parameter('fov').value
        self.image_height = self.get_parameter(
            'image_height').value

        if self.image_height <= 0:
            self.get_logger().warning(
                'Invalid image_height, using 480'
            )
            self.image_height = 480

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
        self._image_width = None
        self._geo_key = None

        self.get_logger().info(
            f'Subscribing: {self.ping_topic}, '
            f'Publishing: {self.image_topic}'
        )

    def _build_maps(self, n_ranges, n_beams, dr, r_max, bearings):
        """Build cv2.remap lookup tables for one ping geometry."""
        height = self.image_height

        if bearings is not None:
            beams_deg = np.asarray(bearings, dtype=np.float64) * 0.01
            theta_min = float(np.min(beams_deg))
            theta_max = float(np.max(beams_deg))
        else:
            half_fov = 0.5 * self.fov
            theta_min, theta_max = -half_fov, half_fov

        # 高度固定对应完整量程, 宽度由开角决定:
        # 扇形在最大量程处的横向跨度为
        # r_max * (sin(theta_max) - sin(theta_min))
        scale = height / r_max
        y_min = r_max * math.sin(math.radians(theta_min))
        y_max = r_max * math.sin(math.radians(theta_max))
        width = max(
            2, math.ceil((y_max - y_min) * scale)
        )
        # 声呐所在列(浮点像素坐标), 扇形左右对称时位于图像中央
        u0 = -y_min * scale

        v = np.arange(height, dtype=np.float32)
        u = np.arange(width, dtype=np.float32)

        x_forward = (height - 1 - v) / scale
        y_cross = (u - u0) / scale

        X, Y = np.meshgrid(x_forward, y_cross, indexing='ij')

        theta_deg = np.rad2deg(np.arctan2(Y, X))

        # 底部为声呐位置, 顶部对应最大量程, 整数坐标即像素中心
        self._map_y = (np.hypot(Y, X) / dr).astype(np.float32)
        self._image_width = width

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
        if len(msg.bearings) == n_beams and n_beams >= 2:
            beams_deg = [b * 0.01 for b in msg.bearings]
            # 开角超出 [-90, 90] 度的扇区无法用平面扇形表示,
            # 视为异常数据, 回退到 fov 参数
            if min(beams_deg) < -90.0 or max(beams_deg) > 90.0:
                self.get_logger().warning(
                    'bearings out of [-90, 90] deg, '
                    'falling back to fov'
                )
                bearings = None
            else:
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
            self.image_height
        )

        if geo_key != self._geo_key:
            self._build_maps(
                n_ranges, n_beams, dr, r_max, bearings
            )
            self._geo_key = geo_key
            self.get_logger().info(
                f'geometry changed, image size: '
                f'{self._image_width} x {self.image_height}'
            )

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
        image_msg.height = self.image_height
        image_msg.width = self._image_width
        image_msg.encoding = 'mono8'
        image_msg.is_bigendian = 0
        image_msg.step = self._image_width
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
