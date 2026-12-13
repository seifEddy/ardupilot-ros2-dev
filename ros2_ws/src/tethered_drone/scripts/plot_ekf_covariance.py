#!/usr/bin/env python3
"""Display EKF covariance as a heatmap and publish the labeled plot as a ROS image."""

import math
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float64MultiArray


class CovariancePlot(Node):
    def __init__(self):
        super().__init__('plot_ekf_covariance')
        topic = self.declare_parameter('covariance_topic', '/gz/tether/ekf/covariance').value
        validity_topic = self.declare_parameter('validity_topic', '/gz/tether/ekf/valid').value
        image_topic = self.declare_parameter('image_topic', '/gz/tether/ekf/covariance_image').value
        self.refresh_rate = self.declare_parameter('refresh_rate', 10.0).value
        self.color_limit = self.declare_parameter('color_limit', 0.0).value
        self.show_window = self.declare_parameter('show_window', False).value
        if not math.isfinite(self.refresh_rate) or not 0.1 <= self.refresh_rate <= 30.0:
            raise ValueError('refresh_rate must be finite and in [0.1, 30] Hz')
        if not math.isfinite(self.color_limit) or self.color_limit < 0.0:
            raise ValueError('color_limit must be finite and nonnegative; zero means automatic')

        # ROS image output works without a desktop; create a GUI only when requested.
        self.pyplot = None
        if self.show_window:
            import matplotlib.pyplot as plt
            self.pyplot = plt
            self.figure, self.axes = plt.subplots(figsize=(9.0, 9.0), dpi=100)
        else:
            from matplotlib.figure import Figure
            from matplotlib.backends.backend_agg import FigureCanvasAgg
            self.figure = Figure(figsize=(9.0, 9.0), dpi=100)
            FigureCanvasAgg(self.figure)
            self.axes = self.figure.add_subplot(111)

        self.image = self.axes.imshow(np.zeros((9, 9)), cmap='coolwarm',
                                      vmin=-1.0, vmax=1.0, interpolation='nearest')
        labels = [r'$r_x$', r'$r_y$', r'$r_z$', r'$v_x$', r'$v_y$', r'$v_z$',
                  r'$a_x$', r'$a_y$', r'$a_z$']
        self.axes.set_xticks(range(9), labels)
        self.axes.set_yticks(range(9), labels)
        self.axes.set_xlabel('State column')
        self.axes.set_ylabel('State row')
        for boundary in (2.5, 5.5):
            self.axes.axhline(boundary, color='black', linewidth=1)
            self.axes.axvline(boundary, color='black', linewidth=1)
        self.text = [[self.axes.text(j, i, '', ha='center', va='center', fontsize=8)
                      for j in range(9)] for i in range(9)]
        self.figure.colorbar(self.image, ax=self.axes, shrink=0.8,
                             label='Covariance (mixed units)')
        self.figure.text(0.5, 0.025,
            'Prr: m² | Prv: m²/s | Pra, Pvv: m²/s²\n'
            'Pva: m²/s³ | Paa: m²/s⁴ (transpose blocks have the same units)',
            ha='center', fontsize=9)
        self.figure.subplots_adjust(left=0.09, right=0.88, bottom=0.11, top=0.90)
        self.ekf_valid = False  # Remain invalid until the EKF reports otherwise.
        self.validity_text = self.figure.text(0.5, 0.94, 'VALID: False',
            ha='center', fontsize=13, fontweight='bold', color='firebrick')
        self.matrix = None
        self.received_at = None
        self.last_warning = -math.inf
        self.publisher = self.create_publisher(Image, image_topic, 1)
        self.subscription = self.create_subscription(
            Float64MultiArray, topic, self.receive_covariance, qos_profile_sensor_data)
        self.validity_subscription = self.create_subscription(
            Bool, validity_topic, self.receive_validity, qos_profile_sensor_data)
        self.timer = self.create_timer(1.0 / self.refresh_rate, self.update_plot)
        self.get_logger().info(f'Plotting {topic}; RGB heatmap: {image_topic}')
        if self.pyplot is not None:
            self.pyplot.show(block=False)

    def receive_covariance(self, message):
        # The EKF publishes P row-major, in [rx, ry, rz, vx, vy, vz, ax, ay, az] order.
        offset = message.layout.data_offset
        values = np.asarray(message.data[offset:], dtype=float)
        dimensions = [dim.size for dim in message.layout.dim]
        if values.size != 81 or not np.isfinite(values).all() or dimensions not in ([], [9, 9]):
            now = time.monotonic()
            if now - self.last_warning >= 5.0:
                self.get_logger().warning('Ignoring covariance: expected a finite row-major 9x9 matrix.')
                self.last_warning = now
            return
        self.matrix = values.reshape((9, 9)).copy()
        self.received_at = time.monotonic()

    def receive_validity(self, message):
        self.ekf_valid = message.data

    def update_plot(self):
        # Validity updates even when an invalid EKF stops publishing covariance.
        self.validity_text.set_text(f'VALID: {self.ekf_valid}')
        self.validity_text.set_color('darkgreen' if self.ekf_valid else 'firebrick')
        if self.matrix is None:
            self.axes.set_title('EKF covariance P - waiting for data')
        else:
            # Zero stays central so negative cross-covariance remains visible.
            limit = self.color_limit or max(float(np.max(np.abs(self.matrix))), 1e-12)
            self.image.set_data(self.matrix)
            self.image.set_clim(-limit, limit)
            for i in range(9):
                for j in range(9):
                    value = self.matrix[i, j]
                    self.text[i][j].set_text(f'{value:.3g}')
                    self.text[i][j].set_color('white' if abs(value) > 0.65 * limit else 'black')
            age = time.monotonic() - self.received_at
            self.axes.set_title(f'EKF covariance P - last sample {age:.1f} s ago')

        # Render the full labeled figure, not nine tiny pixels per axis.
        # RGB conversion needs neither cv_bridge nor a camera model.
        self.figure.canvas.draw()
        rgb = np.ascontiguousarray(np.asarray(self.figure.canvas.buffer_rgba())[:, :, :3])
        message = Image()
        message.header.stamp = self.get_clock().now().to_msg()  # Render time, not sensor time.
        message.header.frame_id = 'ekf_covariance'
        message.height, message.width = rgb.shape[:2]
        message.encoding = 'rgb8'
        message.step = message.width * 3
        message.data = rgb.tobytes()
        if rclpy.ok():
            self.publisher.publish(message)

    def window_open(self):
        return self.pyplot is None or self.pyplot.fignum_exists(self.figure.number)

    def close(self):
        if self.pyplot is not None:
            self.pyplot.close(self.figure)
        self.destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = CovariancePlot()
        while rclpy.ok() and node.window_open():
            # ROS callbacks and GUI event processing stay on the same thread.
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.pyplot is not None:
                node.pyplot.pause(0.01)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
