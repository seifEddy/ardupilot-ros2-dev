# Tethered UAV simulation with ArduPilot and ROS 2

<video src="docs/videos/hold-the-sky.mp4" controls muted playsinline width="1100"></video>

<p align="center"><a href="docs/videos/hold-the-sky.mp4"><strong>▶ Watch “Hold the Sky”</strong></a> · A little trance for the takeoff.<br><strong>Don't forget to unmute the video.</strong></p>

<!-- GitHub inline playback: upload docs/videos/hold-the-sky.mp4 in the GitHub
README editor, then replace the video element above with the generated
https://github.com/user-attachments/assets/... URL on its own line. Keep the
watch link as a fallback for viewers that do not embed the attachment. -->

---

A development workspace for a Quad X UAV tethered to a fixed winch or a moving Prius station. ArduPilot SITL flies the aircraft in Gazebo Harmonic; ROS 2 Humble and MAVROS connect the simulation to the estimator and controllers.

The relative-state EKF combines tether range/bearing and relative velocity, including a projected bearing update for overhead flight. XYZ PID loops send velocity targets in GUIDED mode, a yaw controller aligns the aircraft with the station, and an independent winch loop regulates tension. RAW tether feedback is also available for comparison.

**For now, the moving-station demo uses `/car/ground_truth` for the car state and heading reference.** Noisy car dead reckoning is available for experiments, but station heading is not yet estimated by the tether EKF.

## Quick start

Clone with submodules and follow the [ROS build instructions](ros2_ws/README.md#build):

```bash
git clone --recurse-submodules https://github.com/seifEddy/ardupilot-ros2-dev.git
cd ardupilot-ros2-dev
```

In separate sourced terminals:

```bash
ros2 launch tethered_drone copter_sim.launch.py world:=quad_x_tether_car mode:=gui
ros2 launch tethered_drone controller.launch.py station_odometry_topic:=/car/ground_truth
ros2 run tethered_drone car_teleop.py --ros-args -p speed:=0.6 -p turn_rate:=0.12
```

Starting the controller requests GUIDED mode, arming and takeoff. It follows the fairlead at the configured relative altitude. Change that target while running:

```bash
ros2 param set /controller target_altitude_z 6.0
```

Other worlds are `quad_x_tether` (fixed station), `quad_x` (free flight) and `iris` (original Iris runway). See the [ROS workflow](ros2_ws/README.md) and [standalone simulator guide](ardupilot_ws/README.md).

<a id="mobile-car-tracking-and-altitude-step"></a>

## Moving station

The roof-mounted winch and compliant tether move with the car. The controller follows the station while the EKF estimates the fairlead-to-UAV attachment position and velocity.

The cinematic recording follows a 10 m fairlead-relative target through forward/reverse motion and gentle turns. Its camera moves around the actual Gazebo scene, from a wide view to aircraft and station close-ups. The curves below show a separate hover and car-motion recording; both demonstrations use ground-truth car state and heading.

![Quad X hovering above the moving winch station](docs/images/quad-x-mobile-hover.png)

![Moving tethered Quad X simulation, 1.5x playback](docs/videos/quad-x-tethered-sim-car.gif)

[Watch the cinematic scene video (MP4)](docs/videos/quad-x-mobile-ekf-demo.mp4). The GIF plays at 1.5× speed.

![EKF relative position and velocity against ground truth, with lower and upper uncertainty envelopes](docs/images/quad-x-mobile-ekf-tracking.png)

The figure shows a fresh run of the current EKF configuration with verified 50 Hz MAVROS odometry, including lower/upper ±2σ envelopes for all six states. It includes 60 seconds of hover, forward/reverse motion and gentle turns, followed by 30 seconds of settling hover.

[Run data and conditions](docs/data/quad-x-mobile-ekf-uncertainty-run.json) · [Telemetry CSV](docs/data/quad-x-mobile-ekf-uncertainty-run.csv)

## EKF covariance

The controller launch opens a live covariance heatmap and its image viewer by
default. Set `plot_covariance:=false` to disable both. Rows and columns follow
`[rx, ry, rz, vx, vy, vz]`, with EKF validity shown above the matrix.

![EKF covariance heatmap with validity status](docs/images/ekf-covariance-heatmap.png)

Example captured from recorded moving-station EKF data. The [snapshot values](docs/data/ekf-covariance-heatmap.json)
are included for reference; colors show raw covariance, with mixed units across
position, velocity and cross blocks.

<a id="tethered-quad-x"></a>

## Fixed station

The original stationary-winch scene and circle-flight demonstration are retained.

![Quad X tethered to the stationary fairlead](docs/images/quad-x-tethered-sim.png)

![Stationary-winch circle-flight demo](docs/videos/quad-x-tethered-sim-circle-demo.gif)

Model notes: [tether and winch](ardupilot_ws/gz_ws/src/ardupilot_gazebo/docs/quad_x_tether.md), [mobile station](ardupilot_ws/gz_ws/src/ardupilot_gazebo/docs/quad_x_tether_car.md).
