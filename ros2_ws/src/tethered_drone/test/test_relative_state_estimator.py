"""Exercise receipt-time EKF integration without Gazebo or a flight controller."""

import math
import os
from pathlib import Path
import signal
import subprocess
import time


def test_relative_estimator_lifecycle(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(40 + os.getpid() % 40))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_logs"))
    import rclpy
    from geometry_msgs.msg import Vector3
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import Bool, Float64, Float64MultiArray, Int32, String

    rclpy.init()
    probe = rclpy.create_node("relative_ekf_probe")
    prefix = "/ekf_smoke/tether"
    clock = probe.create_publisher(Clock, "/clock", 10)
    quad = probe.create_publisher(Odometry, "/ekf_smoke/mavros/local_position/odom", 10)
    car = probe.create_publisher(Odometry, "/ekf_smoke/car", 10)
    publishers = {
        name: probe.create_publisher(Float64, prefix + "/" + name, 10)
        for name in ("range", "azimuth", "elevation", "length")
    }
    force = probe.create_publisher(Vector3, prefix + "/anchor_force", 10)
    received = {name: [] for name in ("valid", "covariance", "position", "control_position", "status", "reason")}
    subscriptions = [
        probe.create_subscription(String, prefix + "/ekf/invalid_reason",
                                  lambda m: received["reason"].append(m.data), 10),
        probe.create_subscription(Bool, prefix + "/ekf/valid",
                                  lambda m: received["valid"].append(m.data), 10),
        probe.create_subscription(Float64MultiArray, prefix + "/ekf/covariance",
                                  lambda m: received["covariance"].append(m.data), 10),
        probe.create_subscription(Vector3, prefix + "/ekf/relative_position",
                                  lambda m: received["position"].append((m.x, m.y, m.z)), 10),
        probe.create_subscription(Vector3, prefix + "/relative_position_corrected",
                                  lambda m: received["control_position"].append((m.x, m.y, m.z)), 10),
        probe.create_subscription(Int32, prefix + "/ekf/tether_status",
                                  lambda m: received["status"].append(m.data), 10),
    ]
    params = Path(__file__).resolve().parents[1] / "config/tethered_drone_params.yaml"
    arguments = [
        os.environ["RELATIVE_EKF_NODE"], "--ros-args", "--params-file", str(params),
        "-r", "__node:=controller",
        "-p", "relative_estimator.type:=EKF",
        "-p", "mavros_namespace:=/ekf_smoke/mavros",
        "-p", "tether_namespace:=/ekf_smoke/tether",
        "-p", "station_odometry_topic:=/ekf_smoke/car",
    ]
    log = open(tmp_path / "node.log", "w")
    process = subprocess.Popen(arguments, stdout=log, stderr=subprocess.STDOUT,
                               start_new_session=True)
    simulation_time = 10.0

    def run(seconds, sensors=True, position=(3.0, 4.0, 12.0)):
        nonlocal simulation_time
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            assert process.poll() is None, "Node exited; inspect node.log"
            simulation_time += 0.02
            stamp = Clock()
            stamp.clock.sec = int(simulation_time)
            stamp.clock.nanosec = int((simulation_time - int(simulation_time)) * 1e9)
            clock.publish(stamp)
            if sensors:
                for publisher, frame in ((quad, "quad/body"), (car, "car/chassis")):
                    message = Odometry()
                    message.header.frame_id = "world"
                    message.child_frame_id = frame
                    message.header.stamp = stamp.clock
                    message.pose.pose.orientation.w = 1.0
                    publisher.publish(message)
                x, y, z = position
                distance = math.sqrt(x*x + y*y + z*z)
                measurements = {
                    "range": distance,
                    "azimuth": math.atan2(y, x),
                    "elevation": math.atan2(z, math.hypot(x, y)),
                    "length": distance,
                }
                for name, value in measurements.items():
                    message = Float64()
                    message.data = value
                    publishers[name].publish(message)
                force.publish(Vector3())
            until = time.monotonic() + 0.02
            while time.monotonic() < until:
                rclpy.spin_once(probe, timeout_sec=0.002)

    def covariance_trace(values):
        return sum(values[i*6 + i] for i in range(6))

    try:
        run(3.0)
        assert received["valid"] and received["valid"][-1]
        assert received["position"]
        assert all(abs(a - b) < 1e-8
                   for a, b in zip(received["position"][-1], (3, 4, 12)))
        assert len(received["covariance"][-1]) == 36
        assert received["reason"][-1] == ""

        # No new sensors: cached samples must not keep shrinking covariance.
        before = covariance_trace(received["covariance"][-1])
        run(0.25, sensors=False)
        assert received["valid"][-1]
        assert covariance_trace(received["covariance"][-1]) > before

        run(0.6, sensors=False)
        assert not received["valid"][-1]

        assert "last accepted tether measurement is stale" in received["reason"][-1]

        # Rewind discards the old integration history and future-dated samples.
        simulation_time = 1.0
        run(0.25, sensors=False)
        assert not received["valid"][-1]
        previous_ekf_count = len(received["position"])
        previous_control_count = len(received["control_position"])
        run(0.5, position=(0.0, 0.0, 15.0))
        assert received["valid"][-1]
        assert received["reason"][-1] == ""
        assert received["status"][-1] == 2  # Accepted directly overhead.
        assert len(received["position"]) > previous_ekf_count
        assert all(abs(a - b) < 1e-8 for a, b in zip(received["position"][-1], (0, 0, 15)))
        # A coincident endpoint remains invalid; this is a physical direction ambiguity.
        run(0.65, position=(0.0, 0.0, 0.0))
        assert not received["valid"][-1]
        assert received["status"][-1] == 3
        # Intelligent EMA continues publishing control feedback even when the EKF is invalid.
        assert len(received["control_position"]) > previous_control_count
        assert all(math.isfinite(value) for value in received["control_position"][-1])

        run(0.5, position=(0.0, 0.0, 15.0))
        assert received["valid"][-1]
        assert received["reason"][-1] == ""
        # A changed observation produces separate EMA and EKF histories.
        run(0.3, position=(0.2, 0.1, 15.0))
        assert received["valid"][-1]
        assert abs(received["position"][-1][0] - received["control_position"][-1][0]) > 1e-5
        text = (tmp_path / "node.log").read_text()
        for reason in ("stale input", "clock moved backwards", "input receipt is in the future",
                       "measured range below minimum", "condition cleared"):
            assert reason in text
        # Repeated invalid measurements are throttled rather than logged every tick.
        assert text.count("[tether correction]: rejected (status 3)") <= 3
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        log.close()
        # Keep subscription ownership explicit through node teardown.
        subscriptions.clear()
        probe.destroy_node()
        rclpy.shutdown()
