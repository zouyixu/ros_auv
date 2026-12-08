
#!/usr/bin/env python3

import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import QoSProfile

from oculus_interfaces.msg import Ping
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
        self.declare_parameter('image_topic', 'sonar/image')
        self.declare_parameter('fov', 80.0)

        self.ping_topic = self.get_parameter(
            'ping_topic').value
        self.image_topic = self.get_parameter(
            'image_topic').value
        self.fov = self.get_parameter('fov').value

        # -------------------------------
        # ROS publishers and subscribers
        # -------------------------------
        qos = QoSProfile(depth=10)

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

        if msg.sample_size != 1:
            self.get_logger().error(
                f'Unsupported sample_size: {msg.sample_size}'
            )
            return

        # -------------------------------
        # 2. Parse raw sonar data
        # -------------------------------
        raw = np.asarray(msg.ping_data, dtype=np.uint8)

        step = msg.step if msg.step > 0 else n_beams

        if step < n_beams:
            self.get_logger().error('Invalid Ping step')
            return

        if len(raw) < n_ranges * step:
            self.get_logger().error(
                'Ping data length is insufficient'
            )
            return

        frame = np.empty(
            (n_ranges, n_beams),
            dtype=np.uint8
        )

        for i in range(n_ranges):

            row_start = i * step

            # Current simulator uses has_gains=False.
            if msg.has_gains:
                if step < n_beams + 4:
                    self.get_logger().error(
                        'Invalid gain row layout'
                    )
                    return

                gain = int.from_bytes(
                    raw[row_start:row_start + 4].tobytes(),
                    byteorder='little'
                )

                pixels = raw[
                    row_start + 4:
                    row_start + 4 + n_beams
                ]

                # Gain compensation
                if gain > 0:
                    pixels = np.clip(
                        pixels.astype(np.float32) /
                        np.sqrt(gain),
                        0, 255
                    ).astype(np.uint8)

                frame[i] = pixels

            else:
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
