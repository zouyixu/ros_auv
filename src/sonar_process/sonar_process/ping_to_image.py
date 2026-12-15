#!/usr/bin/env python3

import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from sonar_interfaces.msg import Ping
from sensor_msgs.msg import Image

from matplotlib.figure import Figure
from matplotlib.backends.backend_agg import FigureCanvasAgg


class PingToImage(Node):

    def __init__(self):
        super().__init__('ping_to_image')

        # -------------------------------
        # Parameters
        # -------------------------------
        self.declare_parameter('ping_topic', 'sonar/ping')
        self.declare_parameter('image_topic', 'sonar/image2')
        self.declare_parameter('fov', 80.0)

        self.ping_topic = self.get_parameter(
            'ping_topic').value
        self.image_topic = self.get_parameter(
            'image_topic').value
        self.fov = self.get_parameter('fov').value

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
        # Matplotlib initialization
        # -------------------------------
        self.fig = Figure(
            figsize=(6.4, 6.4),
            dpi=200,
            facecolor='black'
        )

        self.canvas = FigureCanvasAgg(self.fig)

        self.ax = self.fig.add_axes([0, 0, 1, 1])
        self.ax.set_facecolor('black')
        self.ax.set_aspect('equal')
        self.ax.axis('off')

        # Initialize plot; actual dimensions are
        # updated when the first Ping arrives.
        self.mesh = None
        self.plot_shape = None

        self.get_logger().info(
            f'Subscribing: {self.ping_topic}, '
            f'Publishing: {self.image_topic}'
        )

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
        # 2. Parse raw sonar data
        # -------------------------------
        raw = np.asarray(msg.ping_data, dtype=np.uint8)

        frame = np.empty(
            (n_ranges, n_beams),
            dtype=np.uint8
        )
        if raw.size != n_ranges * n_beams:
            self.get_logger().warning(
                'data size wrong'
            )
            return

        for i in range(n_ranges):

            row_start = i * n_beams

            frame[i] = raw[
                row_start:row_start + n_beams
            ]

        # -------------------------------
        # 3. Construct polar coordinates
        # -------------------------------

        sonar_range = float(msg.range)

        if msg.range_resolution > 0:
            range_resolution = float(
                msg.range_resolution
            )
            r = np.arange(n_ranges) * range_resolution
        else:
            r = np.linspace(
                0, sonar_range, n_ranges
            )

        # Use actual beam bearings if available.
        # bearings unit: 0.01 degree.
        if len(msg.bearings) == n_beams:
            theta = np.deg2rad(
                np.asarray(msg.bearings) / 100.0
            )
        else:
            theta = np.linspace(
                -self.fov / 2,
                self.fov / 2,
                n_beams
            )
            theta = np.deg2rad(theta)

        R, Theta = np.meshgrid(r, theta, indexing='ij')

        X = R * np.cos(Theta)
        Y = R * np.sin(Theta)

        # -------------------------------
        # 4. Draw sonar image
        # -------------------------------

        shape = (n_ranges, n_beams)

        if self.mesh is None or self.plot_shape != shape:

            self.ax.clear()
            self.ax.set_facecolor('black')
            self.ax.set_aspect('equal')
            self.ax.axis('off')

            self.mesh = self.ax.pcolormesh(
                Y,
                X,
                frame,
                shading='auto',
                cmap='gray',
                vmin=0,
                vmax=255
            )

            self.plot_shape = shape

        else:
            self.mesh.set_array(frame.ravel())

        self.canvas.draw()

        # RGBA -> RGB
        image = np.asarray(
            self.canvas.buffer_rgba()
        )[:, :, :3].copy()

        # -------------------------------
        # 5. Publish sensor_msgs/Image
        # -------------------------------
        image_msg = Image()
        image_msg.header = msg.header
        image_msg.height = image.shape[0]
        image_msg.width = image.shape[1]
        image_msg.encoding = 'rgb8'
        image_msg.is_bigendian = 0
        image_msg.step = image.shape[1] * 3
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
