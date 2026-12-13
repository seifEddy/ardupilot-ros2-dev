#!/usr/bin/env python3
"""Simulation-only, timestamp-aligned EKF comparisons; never used for feedback."""

from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Vector3, Vector3Stamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64, Float64MultiArray


def vector(message):
    return np.array([message.x, message.y, message.z], dtype=float)


def interpolate(samples, stamp, max_gap):
    """Interpolate only inside a short bracket; never extrapolate stale estimates."""
    times = np.array([sample[0] for sample in samples])
    index = np.searchsorted(times, stamp)
    if index < len(times) and abs(times[index] - stamp) < 1e-8:
        return samples[index][1].copy()
    if index == 0 or index == len(times):
        return None
    t0, v0 = samples[index - 1]
    t1, v1 = samples[index]
    if t1 - t0 > max_gap:
        return None
    return v0 + (v1 - v0) * ((stamp - t0) / (t1 - t0))


class TruthDerivative:
    def __init__(self, window=5, max_gap=0.1):
        self.samples = deque(maxlen=window)
        self.max_gap = max_gap

    def add(self, stamp, position, velocity):
        if not np.isfinite(stamp) or stamp <= 0 or not np.isfinite([position, velocity]).all():
            self.samples.clear()
            return None
        if self.samples:
            delta = stamp - self.samples[-1][0]
            if delta == 0:
                return None
            if delta < 0 or delta > self.max_gap:
                self.samples.clear()
        self.samples.append((stamp, position, velocity))
        if len(self.samples) < self.samples.maxlen:
            return None
        centre = self.samples[len(self.samples) // 2]
        # Fit v(t)=c0+c1*(t-t_center)+c2*(t-t_center)^2 using acquisition times.
        offsets = np.array([sample[0] - centre[0] for sample in self.samples])
        design = np.column_stack((np.ones(len(offsets)), offsets, offsets**2))
        coefficients, _, rank, _ = np.linalg.lstsq(
            design, np.array([sample[2] for sample in self.samples]), rcond=None)
        if rank != 3:
            return None
        return centre[0], np.concatenate((centre[1], centre[2], coefficients[1]))


class EkfDiagnostics(Node):
    def __init__(self):
        super().__init__('ekf_diagnostics')
        prefix = self.declare_parameter('tether_namespace', '/gz/tether').value.rstrip('/')
        window = self.declare_parameter('derivative_window_samples', 5).value
        self.max_gap = float(self.declare_parameter('max_alignment_gap', 0.1).value)
        if window < 3 or window > 51 or window % 2 == 0:
            raise ValueError('derivative_window_samples must be odd and in [3, 51]')
        if not np.isfinite(self.max_gap) or not 0 < self.max_gap <= 1:
            raise ValueError('max_alignment_gap must be in (0, 1] seconds')
        self.derivative = TruthDerivative(window, self.max_gap)
        self.cache = {name: deque(maxlen=300) for name in
                      ('position', 'velocity', 'acceleration', 'variance', 'valid')}
        self.last_clock = None
        self.last_truth_receipt = None
        self.comparison_publishers = {}
        self.subscriptions_ = []
        for name in ('position', 'velocity', 'acceleration'):
            self.subscriptions_.append(self.create_subscription(
                Vector3, prefix + '/ekf/relative_' + name,
                lambda message, key=name: self.receive(key, vector(message)), qos_profile_sensor_data))
            for field in ('truth', 'estimate', 'error', 'lower', 'upper',
                          'minus_two_sigma', 'plus_two_sigma', 'normalized_error'):
                self.comparison_publishers[name, field] = self.create_publisher(
                    Vector3Stamped, prefix + '/analysis/' + name + '/' + field, 10)
        self.subscriptions_.extend([
            self.create_subscription(Float64MultiArray, prefix + '/ekf/covariance',
                                     self.receive_covariance, qos_profile_sensor_data),
            self.create_subscription(Bool, prefix + '/ekf/valid',
                                     lambda m: self.receive('valid', np.array([m.data])),
                                     qos_profile_sensor_data),
            self.create_subscription(Odometry, prefix + '/ground_truth/relative_state',
                                     self.receive_truth, qos_profile_sensor_data),
        ])
        self.truth_acceleration = self.create_publisher(
            Vector3Stamped, prefix + '/ground_truth/relative_acceleration', 10)
        self.valid = self.create_publisher(Bool, prefix + '/analysis/valid', 10)
        self.sample_age = self.create_publisher(Float64, prefix + '/analysis/sample_age', 10)
        self.health_timer = self.create_timer(0.1, self.check_health)
        self.get_logger().info('EKF comparison diagnostics enabled; centred truth derivative is delayed, not feedback.')

    def clock_time(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.last_clock is not None and now < self.last_clock:
            for samples in self.cache.values():
                samples.clear()
            self.derivative.samples.clear()
            self.last_truth_receipt = None
            self.valid.publish(Bool(data=False))
        self.last_clock = now
        return now

    def receive(self, name, value):
        now = self.clock_time()
        if not np.isfinite(value).all():
            return
        samples = self.cache[name]
        if samples and samples[-1][0] == now:
            samples[-1] = (now, value)
        else:
            samples.append((now, value))

    def receive_covariance(self, message):
        values = np.asarray(message.data[message.layout.data_offset:], dtype=float)
        if values.size != 81 or not np.isfinite(values).all():
            return
        variance = np.diag(values.reshape(9, 9)).copy()
        if (variance < 0).any():
            return
        self.receive('variance', variance)

    def publish_vector(self, publisher, stamp, value, frame):
        message = Vector3Stamped()
        nanoseconds = int(round(stamp * 1e9))
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(nanoseconds, 1000000000)
        message.header.frame_id = frame
        message.vector.x, message.vector.y, message.vector.z = map(float, value)
        publisher.publish(message)

    def receive_truth(self, message):
        now = self.clock_time()
        self.last_truth_receipt = now
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if stamp > now or now - stamp > self.max_gap:
            self.valid.publish(Bool(data=False))
            return
        sample = self.derivative.add(stamp, vector(message.pose.pose.position),
                                     vector(message.twist.twist.linear))
        if sample is None:
            self.valid.publish(Bool(data=False))
            return
        stamp, truth = sample
        frame = message.header.frame_id or 'tether_fairlead_world'
        self.publish_vector(self.truth_acceleration, stamp, truth[6:9], frame)
        self.sample_age.publish(Float64(data=max(0.0, now - stamp)))
        # EKF Vector3/P topics are unstamped: receipt time approximates their output time.
        # Interpolate back to the derivative centre; do not compare a delayed truth to a current estimate.
        validity = [v for t, v in self.cache['valid'] if 0 <= stamp - t <= self.max_gap]
        states = [interpolate(self.cache[key], stamp, self.max_gap)
                  for key in ('position', 'velocity', 'acceleration', 'variance')]
        ready = bool(validity and validity[-1][0] and all(s is not None for s in states))
        self.valid.publish(Bool(data=ready))
        if not ready:
            return
        variance = states[3]
        for block, name in enumerate(('position', 'velocity', 'acceleration')):
            start = 3 * block
            actual, estimate = truth[start:start+3], states[block]
            sigma = np.sqrt(variance[start:start+3])
            error = estimate - actual
            fields = {'truth': actual, 'estimate': estimate, 'error': error,
                      'lower': estimate - 2*sigma, 'upper': estimate + 2*sigma,
                      'minus_two_sigma': -2*sigma, 'plus_two_sigma': 2*sigma}
            if (sigma > 0).all():
                fields['normalized_error'] = error / sigma
            for key, value in fields.items():
                self.publish_vector(self.comparison_publishers[name, key], stamp, value, frame)

    def check_health(self):
        now = self.clock_time()
        if self.last_truth_receipt is None or now - self.last_truth_receipt > self.max_gap:
            self.valid.publish(Bool(data=False))


def main(args=None):
    rclpy.init(args=args)
    node = EkfDiagnostics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
