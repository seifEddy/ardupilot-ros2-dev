"""Check independent truth differentiation and time-aligned comparison diagnostics."""

import importlib.util
from pathlib import Path

import numpy as np
import pytest

spec = importlib.util.spec_from_file_location('ekf_diagnostics',
    Path(__file__).resolve().parents[1] / 'scripts/ekf_diagnostics.py')
diag = importlib.util.module_from_spec(spec)
spec.loader.exec_module(diag)


def test_truth_acceleration_uses_acquisition_time_and_centre():
    derivative = diag.TruthDerivative()
    stamps = [10.0, 10.019, 10.041, 10.060, 10.082]
    result = None
    for t in stamps:
        tau = t - 10.0
        # Independent three-axis polynomial motion with nonzero jerk.
        position = np.array([tau*tau, tau**3, -tau*tau])
        velocity = np.array([2*tau, 3*tau*tau, -2*tau])
        result = derivative.add(t, position, velocity)
    t, state = result
    assert t == stamps[2]
    np.testing.assert_allclose(state[6:9], [2, 6*(t-10), -2], atol=1e-10)
    np.testing.assert_allclose(state[:3], [(t-10)**2, (t-10)**3, -(t-10)**2])


@pytest.mark.parametrize('bad_time', [9.0, 11.0, float('nan')])
def test_truth_history_clears_on_rewind_gap_or_invalid_time(bad_time):
    derivative = diag.TruthDerivative()
    for t in [10, 10.02, 10.04, 10.06, 10.08]:
        derivative.add(t, np.zeros(3), np.ones(3))
    assert derivative.add(bad_time, np.zeros(3), np.ones(3)) is None
    assert len(derivative.samples) <= 1


def test_interpolation_rejects_extrapolation_and_large_gaps():
    samples = [(10., np.array([1., 2., 3.])), (10.02, np.array([3., 4., 5.]))]
    np.testing.assert_allclose(diag.interpolate(samples, 10.01, .1), [2, 3, 4])
    assert diag.interpolate(samples, 10.03, .1) is None
    assert diag.interpolate(samples, 9.99, .1) is None
    assert diag.interpolate(samples, 10.01, .01) is None
    assert diag.interpolate([], 10, .1) is None


def test_aligned_errors_envelopes_and_invalid_output(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '118')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    import rclpy
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float64MultiArray

    class Recorder:
        def __init__(self):
            self.messages = []

        def publish(self, message):
            self.messages.append(message)

    rclpy.init()
    node = diag.EkfDiagnostics()
    node.comparison_publishers = {key: Recorder() for key in node.comparison_publishers}
    node.truth_acceleration = Recorder()
    node.valid = Recorder()
    node.sample_age = Recorder()
    try:
        node.clock_time = lambda: 10.1
        for t in (10., 10.1):
            for key, value in (('position', [1., 2., 3.]), ('velocity', [0., 0., 0.]),
                               ('acceleration', [3., 0., 0.]), ('variance', [1.]*9),
                               ('valid', [True])):
                node.cache[key].append((t, np.array(value)))
        for t in (10., 10.02, 10.04, 10.06, 10.08):
            message = Odometry()
            ns = round(t*1e9)
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(ns, 1000000000)
            message.header.frame_id = 'tether_fairlead_world'
            message.twist.twist.linear.x = 2*(t-10.)
            node.receive_truth(message)
        assert node.valid.messages[-1].data
        acceleration = node.truth_acceleration.messages[-1]
        assert acceleration.header.stamp.sec == 10
        assert acceleration.header.stamp.nanosec == 40000000
        assert acceleration.vector.x == pytest.approx(2)
        error = node.comparison_publishers['acceleration', 'error'].messages[-1]
        assert error.vector.x == pytest.approx(1)
        assert node.comparison_publishers['acceleration', 'upper'].messages[-1].vector.x == 5
        assert node.comparison_publishers['acceleration', 'plus_two_sigma'].messages[-1].vector.x == 2
        count = len(node.comparison_publishers['acceleration', 'error'].messages)
        node.cache['valid'].clear()
        message.header.stamp.nanosec = 100000000
        node.receive_truth(message)
        assert not node.valid.messages[-1].data
        assert len(node.comparison_publishers['acceleration', 'error'].messages) == count
        node.receive_covariance(Float64MultiArray(data=[0.]*36))
        assert len(node.cache['variance']) == 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_clock_rewind_clears_all_comparison_history():
    from collections import deque
    from types import SimpleNamespace

    published = []
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=2_000_000_000))
    node = SimpleNamespace(last_clock=10., get_clock=lambda: clock,
        cache={'position': deque([(10., np.zeros(3))])},
        derivative=diag.TruthDerivative(), last_truth_receipt=10.,
        valid=SimpleNamespace(publish=published.append))
    node.derivative.add(10., np.zeros(3), np.zeros(3))
    assert diag.EkfDiagnostics.clock_time(node) == 2.
    assert not node.cache['position'] and not node.derivative.samples
    assert node.last_truth_receipt is None
    assert not published[-1].data
