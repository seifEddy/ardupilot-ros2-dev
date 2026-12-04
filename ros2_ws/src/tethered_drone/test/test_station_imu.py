"""Station IMU heading works without car odometry; stale data cannot command yaw."""
import math
import os
import signal
import subprocess
import time

import pytest


@pytest.mark.parametrize("filter_type", ["RAW", "EKF"])
def test_station_heading_without_odometry(tmp_path, monkeypatch, filter_type):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(100 + os.getpid() % 30))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_logs"))
    import rclpy
    from geometry_msgs.msg import Vector3
    from mavros_msgs.msg import PositionTarget, State
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Bool, Float64

    rclpy.init()
    node = rclpy.create_node("station_imu_probe")
    clock = node.create_publisher(Clock, "/clock", 10)
    state = node.create_publisher(State, "/mavros/state", 10)
    quad = node.create_publisher(Odometry, "/mavros/local_position/odom", 10)
    station = node.create_publisher(Imu, "/test/station_imu", 10)
    inputs = {name: node.create_publisher(Float64, "/gz/tether/" + name, 10)
              for name in ("range", "azimuth", "elevation", "length", "tension", "payout_rate")}
    motor = node.create_publisher(Bool, "/gz/tether/motor_saturated", 10)
    received = {key: [] for key in ("command", "valid", "velocity", "winch")}
    subscriptions = [
        node.create_subscription(Float64, "/gz/tether/cmd_rate",
            lambda m: received["winch"].append(m.data), 10),
        node.create_subscription(PositionTarget, "/mavros/setpoint_raw/local",
            lambda m: received["command"].append(m), 10),
        node.create_subscription(Bool, "/gz/tether/yaw/valid",
            lambda m: received["valid"].append(m.data), 10),
        node.create_subscription(Vector3, "/gz/tether/relative_velocity_corrected",
            lambda m: received["velocity"].append((m.x, m.y, m.z)), 10),
    ]
    command = [os.environ["RELATIVE_EKF_NODE"], "--ros-args", "-r", "__node:=controller"]
    parameters = {"use_sim_time": "true", "filter_type": filter_type,
                  "station_imu.topic": "/test/station_imu", "station_imu.max_age": "0.2",
                  "odometry_velocity_enabled": "false", "station_velocity_feedforward": "false",
                  "car_prediction.enabled": "false", "winch.enabled": "true",
                  "target_altitude_z": "12.0", "yaw.kp": "1.0", "yaw.ki": "0.0",
                  "yaw.kd": "0.0", "yaw.max_rate": "2.0",
                  "yaw.acceleration_feedforward": "0.0", "yaw.rate_feedforward": "true"}
    for key, value in parameters.items():
        command.extend(["-p", key + ":=" + value])
    output = open(tmp_path / "controller.log", "w")
    process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
    sim = 10.0

    def run(duration, sensor=True, fault="", heading=0.4, rate=0.0):
        nonlocal sim
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            assert process.poll() is None, (tmp_path / "controller.log").read_text()
            sim += 0.02
            tick = Clock()
            tick.clock.sec = int(sim)
            tick.clock.nanosec = int((sim - int(sim)) * 1e9)
            clock.publish(tick)
            status = State(connected=True, armed=True, mode="GUIDED")
            state.publish(status)
            aircraft = Odometry()
            aircraft.header.stamp = tick.clock
            aircraft.pose.pose.orientation.w = 1.0
            # Absolute UAV velocity must not become a relative-velocity observation.
            aircraft.twist.twist.linear.x = 50.0
            quad.publish(aircraft)
            for key, value in {"range": 12.0, "azimuth": 0.0,
                               "elevation": math.pi / 2, "length": 12.0, "tension": 0.1, "payout_rate": 0.0}.items():
                inputs[key].publish(Float64(data=value))
            motor.publish(Bool(data=False))
            if sensor:
                sample = Imu()
                sample.header.stamp = tick.clock
                sample.header.frame_id = "station_imu"
                sample.orientation.z = math.sin(heading / 2)
                sample.orientation.w = math.cos(heading / 2)
                sample.angular_velocity.z = rate
                if fault == "frame": sample.header.frame_id = "car/chassis"
                if fault == "old": sample.header.stamp.sec -= 2
                if fault == "future": sample.header.stamp.sec += 2
                if fault == "quaternion": sample.orientation.z = sample.orientation.w = 0.0
                if fault == "unavailable": sample.orientation_covariance[0] = -1.0
                if fault == "rate": sample.angular_velocity.z = float("nan")
                station.publish(sample)
            rclpy.spin_once(node, timeout_sec=0.005)
            time.sleep(0.015)
        for _ in range(10): rclpy.spin_once(node, timeout_sec=0.005)

    try:
        run(2.0)
        assert received["valid"][-1]
        assert abs(received["command"][-1].yaw_rate - 0.4) < 0.01
        assert abs(received["command"][-1].velocity.x) < 0.01
        assert received["winch"] and received["winch"][-1] < 0.0
        topics = node.get_subscriber_names_and_types_by_node("controller", "/")
        assert not any(name.startswith("/car/") for name, _ in topics)
        if filter_type == "EKF":
            assert max(abs(v) for v in received["velocity"][-1]) < 0.01
        else:
            assert not received["velocity"]
        run(0.5, heading=0.0, rate=0.3)
        assert received["valid"][-1]
        assert abs(received["command"][-1].yaw_rate - 0.3) < 0.01
        for fault in ("frame", "old", "future", "quaternion", "unavailable", "rate"):
            run(0.4, fault=fault)
            assert not received["valid"][-1], fault
            assert received["command"][-1].yaw_rate == 0.0, fault
        run(0.4, heading=-0.4)
        assert received["valid"][-1]
        assert abs(received["command"][-1].yaw_rate + 0.4) < 0.01
        run(0.6, sensor=False)
        assert not received["valid"][-1]
        assert received["command"][-1].yaw_rate == 0.0
    finally:
        os.killpg(process.pid, signal.SIGINT)
        try: process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        output.close()
        subscriptions.clear()
        node.destroy_node()
        rclpy.shutdown()
