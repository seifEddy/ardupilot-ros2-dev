"""Verify RAW/EKF feedback and invalid-state handling without a flight controller."""

import math
import os
from pathlib import Path
import signal
import subprocess
import time

import pytest


@pytest.mark.parametrize("filter_type", ["RAW", "EKF"])
def test_selected_state_drives_control(tmp_path, monkeypatch, filter_type):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(40 + os.getpid() % 40))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_logs"))
    import rclpy
    from geometry_msgs.msg import Vector3
    from mavros_msgs.msg import PositionTarget, State
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import Bool, Float64, Float64MultiArray, String

    rclpy.init()
    probe = rclpy.create_node("feedback_probe")
    prefix = "/feedback_test/tether"
    mavros = "/feedback_test/mavros"
    clock = probe.create_publisher(Clock, "/clock", 10)
    state = probe.create_publisher(State, mavros + "/state", 10)
    quad = probe.create_publisher(Odometry, mavros + "/local_position/odom", 10)
    car = probe.create_publisher(Odometry, "/feedback_test/car", 10)
    inputs = {name: probe.create_publisher(Float64, prefix + "/" + name, 10)
              for name in ("range", "azimuth", "elevation", "length")}
    received = {name: [] for name in ("raw", "selected", "velocity", "ekf", "ekf_velocity", "ekf_acceleration",
                                     "valid", "ekf_valid", "command", "covariance", "reason")}
    subscriptions = []
    for key, topic in (("raw", "/relative_position"), ("selected", "/relative_position_corrected"),
                       ("velocity", "/relative_velocity_corrected"), ("ekf", "/ekf/relative_position"),
                       ("ekf_velocity", "/ekf/relative_velocity"),
                       ("ekf_acceleration", "/ekf/relative_acceleration")):
        subscriptions.append(probe.create_subscription(Vector3, prefix + topic,
            lambda m, k=key: received[k].append((m.x, m.y, m.z)), 10))
    for state_name in ("position", "velocity", "acceleration"):
        for suffix, topic in (("std", f"/ekf/{state_name}_std"),
                              ("lower", f"/ekf/envelope/{state_name}_lower"),
                              ("upper", f"/ekf/envelope/{state_name}_upper")):
            key = state_name + "_" + suffix
            received[key] = []
            subscriptions.append(probe.create_subscription(Vector3, prefix + topic,
                lambda m, k=key: received[k].append((m.x, m.y, m.z)), 10))
    for key, topic in (("valid", "/relative_state_valid"), ("ekf_valid", "/ekf/valid")):
        subscriptions.append(probe.create_subscription(Bool, prefix + topic,
            lambda m, k=key: received[k].append(m.data), 10))
    received["covariance_layout"] = []

    def receive_covariance(message):
        received["covariance"].append(message.data)
        received["covariance_layout"].append(
            [(dim.size, dim.stride, dim.label) for dim in message.layout.dim])

    subscriptions.extend([
        probe.create_subscription(PositionTarget, mavros + "/setpoint_raw/local",
            lambda m: received["command"].append((m.velocity.x, m.velocity.y, m.velocity.z)), 10),
        probe.create_subscription(Float64MultiArray, prefix + "/ekf/covariance",
            receive_covariance, 10),
        probe.create_subscription(String, prefix + "/ekf/invalid_reason",
            lambda m: received["reason"].append(m.data), 10),
    ])
    params = Path(__file__).resolve().parents[1] / "config/tethered_drone_params.yaml"
    arguments = [os.environ["RELATIVE_EKF_NODE"], "--ros-args", "--params-file", str(params),
                 "-r", "__node:=controller", "-p", "filter_type:=" + filter_type,
                 "-p", "mavros_namespace:=" + mavros, "-p", "tether_namespace:=" + prefix,
                 "-p", "station_odometry_topic:=/feedback_test/car",
                 "-p", "station_velocity_feedforward:=false", "-p", "car_prediction.enabled:=false",
                 "-p", "winch.enabled:=false", "-p", "yaw.enabled:=false",
                 "-p", "target_altitude_z:=15.0"]
    # Unit proportional gains make the commanded velocity reveal the PID feedback.
    for axis in ("x", "y", "z"):
        for name, value in (("kp", 1.0), ("ki", 0.0), ("kd", 0.0),
                            ("min_velocity", -50.0), ("max_velocity", 50.0)):
            arguments.extend(["-p", f"pid.{axis}.{name}:={value}"])
    log = open(tmp_path / "node.log", "w")
    process = subprocess.Popen(arguments, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    simulation_time = 10.0

    def run(seconds, sensors=True, position=(3.0, 4.0, 12.0)):
        nonlocal simulation_time
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            assert process.poll() is None, (tmp_path / "node.log").read_text()
            simulation_time += 0.02
            stamp = Clock()
            stamp.clock.sec = int(simulation_time)
            stamp.clock.nanosec = int((simulation_time - int(simulation_time)) * 1e9)
            clock.publish(stamp)
            # Keep FCU state fresh to observe zero commands when estimation fails.
            status = State()
            status.connected = True
            status.armed = True
            status.mode = "GUIDED"
            state.publish(status)
            if sensors:
                for publisher, frame in ((quad, "quad/body"), (car, "car/chassis")):
                    message = Odometry()
                    message.header.frame_id = "world"
                    message.header.stamp = stamp.clock
                    message.child_frame_id = frame
                    message.pose.pose.orientation.w = 1.0
                    publisher.publish(message)
                x, y, z = position
                distance = math.sqrt(x*x + y*y + z*z)
                for name, value in {"range": distance, "length": distance,
                                    "azimuth": math.atan2(y, x),
                                    "elevation": math.atan2(z, math.hypot(x, y))}.items():
                    message = Float64()
                    message.data = value
                    inputs[name].publish(message)
            until = time.monotonic() + 0.02
            while time.monotonic() < until:
                rclpy.spin_once(probe, timeout_sec=0.002)

    def close(a, b):
        return all(abs(x-y) < 1e-8 for x, y in zip(a, b))

    def check_feedback():
        selected = received["selected"][-1]
        # Estimation is 50 Hz; control uses a recent selected sample at 10 Hz.
        assert any(close(received["command"][-1], (-p[0], -p[1], 15.0-p[2]))
                   for p in received["selected"][-10:])
        if filter_type == "EKF":
            assert any(close(selected, p) for p in received["ekf"][-10:])
            assert any(close(received["velocity"][-1], v) for v in received["ekf_velocity"][-10:])
        else:
            assert close(selected, received["raw"][-1])
            assert not received["ekf"]

    try:
        run(3.0)
        assert received["valid"][-1]
        assert close(received["selected"][-1], (3.0, 4.0, 12.0))
        check_feedback()
        before_samples = len(received["selected"])
        run(0.5)
        assert len(received["selected"]) - before_samples >= 15
        if filter_type == "EKF":
            assert len(received["covariance"][-1]) == 81
            layout = received["covariance_layout"][-1]
            assert [(size, stride) for size, stride, _ in layout] == [(9, 81), (9, 9)]
            assert all("ax ay az" in label for _, _, label in layout)
            assert all(received["covariance"][-1][i*9+i] > 0 for i in range(6, 9))
            for block, state_name, estimate in ((0, "position", "ekf"), (1, "velocity", "ekf_velocity"),
                                                  (2, "acceleration", "ekf_acceleration")):
                deviation = received[state_name + "_std"][-1]
                # Match a complete published sample without relying on ordering between ROS topics.
                assert any(close(deviation, tuple(math.sqrt(c[(3*block+i)*10]) for i in range(3)))
                           for c in received["covariance"])
                for suffix, sign in (("lower", -1), ("upper", 1)):
                    bound = received[state_name + "_" + suffix][-1]
                    assert any(close(bound, tuple(m + sign*2*s for m, s in zip(mean, deviation)))
                               for mean in received[estimate])
            before = sum(received["covariance"][-1][i*9+i] for i in range(9))
            run(0.25, sensors=False)
            assert received["ekf_valid"][-1]
            assert sum(received["covariance"][-1][i*9+i] for i in range(9)) > before
            run(0.3)

        # A large new raw observation is rejected by EKF, but passed through by RAW.
        run(0.25, position=(12.0, 4.0, 12.0))
        assert close(received["raw"][-1], (12.0, 4.0, 12.0))
        if filter_type == "EKF":
            assert abs(received["selected"][-1][0] - 12.0) > 5.0
        check_feedback()
        run(0.4)

        # Stop new measurements: do not keep publishing an old selected state.
        run(1.2, sensors=False)
        assert not received["valid"][-1]
        assert close(received["command"][-1], (0.0, 0.0, 0.0))
        uncertainty_counts = {k: len(v) for k, v in received.items()
                              if k.endswith(("_std", "_lower", "_upper"))}
        count = len(received["selected"])
        run(0.2, sensors=False)
        assert len(received["selected"]) == count
        assert all(len(received[k]) == count for k, count in uncertainty_counts.items())
        if filter_type == "EKF":
            assert not received["ekf_valid"][-1]
            assert "last accepted tether measurement is stale" in received["reason"][-1]

        # Rewind invalidates future-dated samples, then overhead measurements recover.
        simulation_time = 1.0
        run(0.25, sensors=False)
        assert not received["valid"][-1]
        run(0.6, position=(0.0, 0.0, 15.0))
        assert received["valid"][-1]
        assert close(received["selected"][-1], (0.0, 0.0, 15.0))
        check_feedback()

        if filter_type == "EKF":
            # Invalid geometry cannot fall back to raw feedback after coasting ends.
            run(0.7, position=(0.0, 0.0, 0.0))
            assert not received["valid"][-1]
            assert close(received["command"][-1], (0.0, 0.0, 0.0))
            count = len(received["selected"])
            run(0.2, position=(0.0, 0.0, 0.0))
            assert len(received["selected"]) == count
            run(0.5, position=(0.0, 0.0, 15.0))
            assert received["valid"][-1]
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        log.close()
        subscriptions.clear()
        probe.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("filter_type", ["EMA", "INTELLIGENT_EMA", "LEGACY", "unknown"])
def test_rejects_removed_filter_types(tmp_path, monkeypatch, filter_type):
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_logs"))
    result = subprocess.run([os.environ["RELATIVE_EKF_NODE"], "--ros-args",
                             "-p", "filter_type:=" + filter_type], capture_output=True, timeout=5)
    assert result.returncode != 0
    assert b"filter_type must be RAW or EKF" in result.stdout + result.stderr


def test_covariance_image_displays_full_nine_state_matrix(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(40 + os.getpid() % 40))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_logs"))
    monkeypatch.setenv("MPLCONFIGDIR", str(tmp_path / "matplotlib"))
    import importlib.util
    import numpy as np
    import rclpy
    from std_msgs.msg import Bool, Float64MultiArray, MultiArrayDimension

    script = Path(__file__).resolve().parents[1] / "scripts/plot_ekf_covariance.py"
    spec = importlib.util.spec_from_file_location("covariance_image_under_test", script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    rclpy.init()
    node = module.CovariancePlot()
    try:
        covariance = np.diag([.01, .02, .03, .04, .05, .06, .16, .25, .36])
        covariance[0, 6] = covariance[6, 0] = .005
        message = Float64MultiArray()
        message.layout.dim = [MultiArrayDimension(size=9, stride=81),
                              MultiArrayDimension(size=9, stride=9)]
        message.data = covariance.flatten().tolist()
        node.receive_covariance(message)
        node.receive_validity(Bool(data=True))
        node.update_plot()
        np.testing.assert_array_equal(node.image.get_array(), covariance)
        assert len(node.axes.get_xticklabels()) == 9
        assert node.text[6][6].get_text() == "0.16"
        assert node.text[0][6].get_text() == "0.005"
        assert node.validity_text.get_text() == "VALID: True"
        # Reject the old truncated layout instead of mislabelling it as nine states.
        node.receive_covariance(Float64MultiArray(data=np.eye(6).flatten().tolist()))
        np.testing.assert_array_equal(node.matrix, covariance)
    finally:
        node.close()
        rclpy.shutdown()
