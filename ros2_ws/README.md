# ROS 2 tethered-drone workflow

The `tethered_drone` package connects Gazebo Harmonic and ArduPilot SITL through ROS 2 Humble and MAVROS. It provides simulation startup, topic bridging, relative-state estimation, aircraft position/yaw control, active winch control and keyboard car teleoperation.

## Build

Use ROS 2 Humble with the **Harmonic** `ros_gz` packages, MAVROS and its GeographicLib dataset. Humble's standard Fortress bridge packages conflict with the Harmonic packages.

```bash
sudo apt install ros-humble-ros-gzharmonic ros-humble-mavros ros-humble-mavros-extras
sudo /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --packages-select tethered_drone
source install/setup.bash
```

Source the workspace in each terminal used below.

<a id="run-the-combined-simulation"></a>
<a id="run-the-tether-supervisor"></a>
<a id="run-the-15-m-to-6-m-altitude-demo"></a>

## Run the simulation

```bash
ros2 launch tethered_drone copter_sim.launch.py world:=quad_x_tether_car mode:=gui
```

The launch owns Gazebo, SITL, MAVROS and the topic bridge. Select `quad_x_tether`, `quad_x` or `iris` for the other worlds; use `mode:=headless` to omit the GUI.

Start aircraft following and tension control in another terminal:

```bash
ros2 launch tethered_drone controller.launch.py station_odometry_topic:=/car/ground_truth
```

The controller requests GUIDED mode, arming and takeoff, then follows the moving fairlead. The **car heading reference currently comes from ground truth**, not a station-heading estimator. The explicit `/car/ground_truth` argument selects clean car pose and velocity too. The launch's optional `/car/state` input is integrated noisy odometry for separate experiments.

Drive from an interactive terminal:

```bash
ros2 run tethered_drone car_teleop.py --ros-args -p speed:=0.6 -p turn_rate:=0.12
```

W/S move forward/reverse; A/D turn forward; Z/C turn in reverse; Space stops; Q exits. Commands expire when keys are released.

For the fixed station:

```bash
ros2 launch tethered_drone copter_sim.launch.py world:=quad_x_tether mode:=gui
ros2 launch tethered_drone controller.launch.py station_odometry_topic:=none
```

<a id="active-winch-tension-control"></a>
<a id="position-controller-and-target-altitude"></a>
<a id="raw-or-ekf-relative-state-feedback"></a>
<a id="mobile-winch-car"></a>

## Estimation and control

The nine-state EKF estimates relative attachment position, velocity and acceleration using tether, relative-velocity and relative IMU-acceleration measurements. A projected bearing residual supports overhead flight. Select `filter_type: EKF` or `RAW` in [the controller YAML](src/tethered_drone/config/tethered_drone_params.yaml); restart to change the selection.

XYZ PID loops turn relative-position error into UAV velocity commands. Car-motion preview/feed-forward helps following, while yaw PID tracks the selected car heading. An independent winch loop regulates low tether tension. Aircraft and reel limits are independent. This is a simulation development controller, with a simplified tether and takeoff sequence.

The target is directly above the fairlead; change relative altitude live:

```bash
ros2 param set /controller target_altitude_z 6.0
```

PID, yaw, winch and estimator settings live in the YAML. Car reel-speed overrides are in `config/tethered_car_winch_params.yaml`; pass `winch_enabled:=false` for passive winch behavior. Rebuild/source after changing installed configuration files.

## Compare measurements, estimates and truth

Plot `/gz/tether/relative_position`, `/gz/tether/relative_position_corrected`, and `/gz/tether/ground_truth/relative_state` together. The EKF also publishes `/gz/tether/ekf/relative_velocity`, covariance, innovations and NIS. Always include `/gz/tether/relative_state_valid`. These relative vectors use world ENU axes with their origin at the fairlead; MAVROS local positions have a different origin.

Yaw diagnostics are under `/gz/tether/yaw/`; car ground truth is `/car/ground_truth`. The [main README](../README.md#moving-station) presents the recorded moving-station demonstration. More model notes are in the [Gazebo guides](../ardupilot_ws/README.md).

## MAVROS telemetry timing

MAVROS startup requests telemetry at 50 Hz by default (`stream_rate:=50`). At
10 Hz, the 100 ms UAV sample interval could make its latest receipt differ from
car odometry by more than the EKF's 50 ms pairing limit, skipping velocity
corrections. Increasing the rate resolved the observed timing issue; it does not
remove aircraft response lag. The current request uses all stream groups
(`stream_id:=0`). Follow-up work should request only the state messages consumed
by the filter at higher rates, reducing unnecessary traffic and processing.

## State uncertainty envelopes

The EKF publishes relative position on `/gz/tether/ekf/relative_position` and
relative velocity on `/gz/tether/ekf/relative_velocity` (`Vector3`, world ENU,
aircraft attachment relative to fairlead).

Under `/gz/tether/ekf/`, `position_std`, `velocity_std` and `acceleration_std`
publish `sigma_i = sqrt(P_ii)` in m, m/s and m/s². The
`envelope/{position,velocity,acceleration}_{lower,upper}` topics publish
`estimate +/- 2*sigma` for each axis. These are approximately 95%
**marginal** intervals for a calibrated Gaussian estimate, not guaranteed error
bounds or a joint confidence region. They use the same output prediction as the
state and covariance, and stop updating when the estimate is invalid; check
`/gz/tether/ekf/valid` when interpreting retained plots.

Compare against `/gz/tether/ground_truth/relative_position` and
`/gz/tether/ground_truth/relative_velocity`, which share the attachment points and
world frame. MAVROS local position/velocity describe the aircraft's estimated
state, not simulation truth or fairlead-relative state; overlaying them directly
would mix reference points and, for velocity, omit station motion.

## PlotJuggler filter overview

Load [ekf_overview.xml](src/tethered_drone/plotjuggler/ekf_overview.xml) for grouped
state tracking, errors/envelopes, NIS/innovations, covariance, IMU inputs and
control context. The controller launch starts simulation-only comparison
publishers by default (`filter_diagnostics:=false` disables them). They calculate
relative acceleration from Gazebo endpoint velocity and align comparisons at the
same sample time; they never affect feedback. See the [layout notes](src/tethered_drone/plotjuggler/README.md)
for startup and the derivative/receipt-time limitations.

## Covariance heatmap

`controller.launch.py` starts the covariance image node and `rqt_image_view`
automatically, with the viewer selecting the covariance image topic. Disable both
with `plot_covariance:=false` (default: true). To run the image node separately,
use `ros2 run tethered_drone plot_ekf_covariance.py`. It converts the existing
`/gz/tether/ekf/covariance` matrix into a labeled 900x900 RGB image on
`/gz/tether/ekf/covariance_image`. View it with `ros2 run rqt_image_view rqt_image_view`
and select that image topic. For a standalone Matplotlib window, add
`--ros-args -p show_window:=true` to the plotting node.

Rows/columns follow `[rx, ry, rz, vx, vy, vz, ax, ay, az]`; cells show raw covariance values,
with a `coolwarm` scale centred at zero. The numeric covariance topic remains
available for PlotJuggler time traces. Startup parameters are `covariance_topic`,
`image_topic`, `validity_topic` (default `/gz/tether/ekf/valid`), `refresh_rate` (default 10 Hz), and `color_limit` (zero: automatic;
positive: fixed symmetric range). The plot shows sample age and keeps the last
matrix when input stops; the image timestamp is render time. `VALID: True/False`
shows the last reported EKF validity, defaulting to false until a message arrives. The blocks have different physical units; this is not a correlation
matrix.

A [recorded example of the earlier six-state heatmap](../README.md#ekf-covariance) is shown in the main README; the current display includes all nine states.

## Other entry points

Bridge an existing world with `ros2 launch tethered_drone gazebo_bridge.launch.py world:=quad_x_tether_car`. For MAVROS without simulation, use `ros2 launch tethered_drone sim_apm_udp.launch.py use_sim_time:=false bridge_clock:=false fcu_url:=<connection-url>` and the appropriate serial/UDP connection. The differential-drive example remains available through `spawn_robot.launch.py`.

## Relative-acceleration EKF development

The existing winch IMU is available on `/gz/station/imu` (`sensor_msgs/Imu`) in
both tethered worlds, at 50 Hz. It has gyro/accelerometer noise and ideal Gazebo
ENU orientation. The nine-state EKF uses constant-acceleration prediction with
jerk process noise and relative IMU acceleration fusion. Estimation runs on a
separate 50 Hz ROS-time timer; control stays at 10 Hz. Odometry is paired by
acquisition time, while unstamped tether components use receipt times. One time
snapshot is shared by measurement preparation and output validity checks.
Car odometry remains in use. The covariance topic/image publishes the full 9×9
matrix in `[rx, ry, rz, vx, vy, vz, ax, ay, az]` order, including acceleration
variance and all cross-covariance blocks. Jerk spectral density is set to
`[5.0, 5.0, 5.0]` m²/s⁵ for faster response to acceleration changes; the
acceleration model standard deviation is `0.3` m/s². Gyro processing, gates
and recovery behavior remain unchanged.
