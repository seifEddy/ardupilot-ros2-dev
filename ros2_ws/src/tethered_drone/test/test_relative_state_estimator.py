"""Verify RAW/EKF feedback and invalid-state handling without a flight controller."""

import math
import os
from pathlib import Path
import signal
import subprocess
import time

import pytest


@pytest.mark.parametrize("filter_type,use_imu,imu_enabled", [
    ("RAW", False, True), ("EKF", False, True), ("EKF", True, True), ("EKF", True, False)])
def test_selected_state_drives_control(tmp_path, monkeypatch, filter_type, use_imu, imu_enabled):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(40 + os.getpid() % 40))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_logs"))
    import rclpy
    from geometry_msgs.msg import Vector3
    from mavros_msgs.msg import PositionTarget, State
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Bool, Float64, Float64MultiArray, String

    rclpy.init()
    probe = rclpy.create_node("feedback_probe")
    prefix = "/feedback_test/tether"
    mavros = "/feedback_test/mavros"
    clock = probe.create_publisher(Clock, "/clock", 10)
    state = probe.create_publisher(State, mavros + "/state", 10)
    quad = probe.create_publisher(Odometry, mavros + "/local_position/odom", 10)
    car = probe.create_publisher(Odometry, "/feedback_test/car", 10)
    imu = probe.create_publisher(Imu, mavros + "/imu/data_raw", 10)
    inputs = {name: probe.create_publisher(Float64, prefix + "/" + name, 10)
              for name in ("range", "azimuth", "elevation", "length")}
    received = {name: [] for name in ("raw", "selected", "velocity", "ekf", "ekf_velocity",
                                     "valid", "ekf_valid", "imu_valid", "command", "covariance", "reason")}
    subscriptions = []
    for key, topic in (("raw", "/relative_position"), ("selected", "/relative_position_corrected"),
                       ("velocity", "/relative_velocity_corrected"), ("ekf", "/ekf/relative_position"),
                       ("ekf_velocity", "/relative_velocity_estimated")):
        subscriptions.append(probe.create_subscription(Vector3, prefix + topic,
            lambda m, k=key: received[k].append((m.x, m.y, m.z)), 10))
    for key, topic in (("valid", "/relative_state_valid"), ("ekf_valid", "/ekf/valid"), ("imu_valid", "/ekf/imu_valid")):
        subscriptions.append(probe.create_subscription(Bool, prefix + topic,
            lambda m, k=key: received[k].append(m.data), 10))
    subscriptions.extend([
        probe.create_subscription(PositionTarget, mavros + "/setpoint_raw/local",
            lambda m: received["command"].append((m.velocity.x, m.velocity.y, m.velocity.z)), 10),
        probe.create_subscription(Float64MultiArray, prefix + "/ekf/covariance",
            lambda m: received["covariance"].append(m.data), 10),
        probe.create_subscription(String, prefix + "/ekf/invalid_reason",
            lambda m: received["reason"].append(m.data), 10),
    ])
    params = Path(__file__).resolve().parents[1] / "config/tethered_drone_params.yaml"
    arguments = [os.environ["RELATIVE_EKF_NODE"], "--ros-args", "--params-file", str(params),
                 "-r", "__node:=controller", "-p", "filter_type:=" + filter_type,
                 "-p", "mavros_namespace:=" + mavros, "-p", "tether_namespace:=" + prefix,
                 "-p", "station_odometry_topic:=/feedback_test/car",
                 "-p", "odometry_velocity_enabled:=true",
                 "-p", "station_velocity_feedforward:=false", "-p", "car_prediction.enabled:=false",
                 "-p", "winch.enabled:=false", "-p", "yaw.enabled:=false",
                 "-p", "target_altitude_z:=15.0",
                 "-p", "relative_ekf.imu.body_frame:=quad/body",
                 "-p", "relative_ekf.imu.enabled:=" + str(imu_enabled).lower()]
    # Unit proportional gains make the commanded velocity reveal the PID feedback.
    for axis in ("x", "y", "z"):
        for name, value in (("kp", 1.0), ("ki", 0.0), ("kd", 0.0),
                            ("min_velocity", -50.0), ("max_velocity", 50.0)):
            arguments.extend(["-p", f"pid.{axis}.{name}:={value}"])
    log = open(tmp_path / "node.log", "w")
    process = subprocess.Popen(arguments, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    simulation_time = 10.0

    def run(seconds, sensors=True, position=(3.0, 4.0, 12.0), acceleration=0.0, imu_frame="quad/body"):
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
            if use_imu:
                sample = Imu()
                sample.header.stamp = stamp.clock
                sample.header.frame_id = imu_frame
                sample.linear_acceleration.x = acceleration
                sample.linear_acceleration.z = 9.80665
                imu.publish(sample)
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
        expected = (-selected[0], -selected[1], 15.0-selected[2])
        assert close(received["command"][-1], expected)
        if filter_type == "EKF":
            assert close(selected, received["ekf"][-1])
            assert close(received["velocity"][-1], received["ekf_velocity"][-1])
        else:
            assert close(selected, received["raw"][-1])
            assert not received["ekf"]

    try:
        run(3.0)
        assert received["valid"][-1]
        assert close(received["selected"][-1], (3.0, 4.0, 12.0))
        check_feedback()
        if filter_type == "EKF":
            assert len(received["covariance"][-1]) == 36
            before = sum(received["covariance"][-1][i*6+i] for i in range(6))
            if use_imu and imu_enabled:
                assert received["imu_valid"][-1]
            velocity_before = received["ekf_velocity"][-1]
            run(0.25, sensors=False, acceleration=1.0 if use_imu else 0.0)
            assert received["ekf_valid"][-1]
            if use_imu and imu_enabled:
                assert received["ekf_velocity"][-1][0] > velocity_before[0] + 0.02
                assert not received["imu_valid"][-1]
                coast_velocity = received["ekf_velocity"][-1]
                run(0.1, sensors=False, acceleration=100.0, imu_frame="wrong_frame")
                assert close(received["ekf_velocity"][-1], coast_velocity)
                assert not received["imu_valid"][-1]
            elif use_imu:
                assert close(received["ekf_velocity"][-1], velocity_before)
                assert not received["imu_valid"][-1]

            assert sum(received["covariance"][-1][i*6+i] for i in range(6)) > before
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
        count = len(received["selected"])
        run(0.2, sensors=False)
        assert len(received["selected"]) == count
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
