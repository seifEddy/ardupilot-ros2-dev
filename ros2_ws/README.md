# ROS 2 workspace

`tethered_drone` provides three entry points for the drone workflow. The combined launch supervises SITL, Gazebo, MAVROS, and the Gazebo bridge. The MAVROS-only launch is also the entry point for a physical flight controller. The bridge-only launch connects to an existing Gazebo instance. The differential-drive example remains available through `spawn_robot.launch.py` and requires its own controller dependencies.

## Build

Use [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) and [the Harmonic build of ros_gz for Humble](https://gazebosim.org/docs/harmonic/ros_installation/#gazebo-harmonic-with-ros-2-humble). Install the Harmonic package from the Gazebo packages repository. MAVROS also needs the GeographicLib geoid dataset.

```bash
sudo apt install ros-humble-ros-gzharmonic ros-humble-mavros ros-humble-mavros-extras
sudo /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --packages-select tethered_drone
source install/setup.bash
```

If building the differential-drive example, also install its controller dependencies from `src/tethered_drone/package.xml` using versions compatible with Harmonic. Humble's standard Fortress `ros_gz` packages conflict with the Harmonic packages.

## Run the combined simulation

```bash
ros2 launch tethered_drone copter_sim.launch.py mode:=gui
```

The default is `mode:=headless world:=quad_x`. Set `world:=quad_x_tether` for the fixed tether station, `world:=quad_x_tether_car` for the mobile Prius station, or `world:=iris` for the original Iris runway. If the ROS install is outside the checkout, pass `sitl_script:=/absolute/path/to/ardupilot_ws/start_copter_sim.sh`. Run a single stack per SITL endpoint.

The launcher starts the existing shell script as a managed process and includes both ROS launch files. The Gazebo bridge publishes the world clock once on ROS `/clock`. MAVROS and its telemetry requester use simulation time. The requester waits for a connected FCU and retries stream requests using the ROS clock. It reapplies them after a reconnect and waits for the clock when Gazebo is paused or reset.

Check connectivity and data in a second sourced ROS terminal.

```bash
ros2 topic echo /mavros/state --once
ros2 topic info /clock
ros2 topic echo /gz/imu --once
ros2 topic echo /gz/camera/rear_depth/camera_info --once
```

## Bridge an existing Gazebo instance

```bash
ros2 launch tethered_drone gazebo_bridge.launch.py world:=quad_x
```

Use the same `world` profile and `GZ_PARTITION` as the running Gazebo instance. The bridge forwards supported Gazebo publications to ROS. Simulation telemetry uses `/gz`, while the standard ROS clock uses `/clock`.

- Both worlds expose poses, dynamic poses, joint states, IMU, the front RGB image and camera calibration, gimbal command telemetry, and Gazebo resource paths.
- Quad X also exposes `/gz/navsat`, `/gz/air_pressure`, `/gz/magnetometer`, and the rear depth image, calibration, and point cloud under `/gz/camera/rear_depth/`.
- The tether world also publishes winch and cable measurements under `/gz/tether/` and accepts `/gz/tether/cmd_length` in metres. See the [tether model](../ardupilot_ws/gz_ws/src/ardupilot_gazebo/docs/quad_x_tether.md).
- The Iris world publishes its reference NavSat under `/gz/world/reference_navsat`.

ROS topic names and message types live in `gazebo_bridge.launch.py`. The installed Harmonic bridge has no conversion for Gazebo's scene, scene-deletion, world-statistics, marker, or serialized-state messages. Command-only Gazebo inputs and Gazebo services are outside this telemetry launch. Use MAVROS for flight-controller commands.

If running MAVROS separately with the telemetry bridge, disable MAVROS's own clock bridge.

```bash
ros2 launch tethered_drone sim_apm_udp.launch.py bridge_clock:=false
```

## Run the tether supervisor

In one sourced terminal, launch the tethered Quad X.

```bash
ros2 launch tethered_drone copter_sim.launch.py world:=quad_x_tether mode:=gui
```

In a second sourced terminal, start the supervisor.

```bash
ros2 launch tethered_drone controller.launch.py station_odometry_topic:=none
```

Use `ros2 node info /controller` from another sourced terminal to inspect the connections. Starting this node activates the station-relative position-control demo. Its 100 ms wall timer requests GUIDED mode and arming, then requests takeoff before publishing XYZ velocity commands. Run this demo with the tethered SITL stack and give it ownership of the flight setpoints. The Gazebo plugin starts in passive brake/take-up mode. The controller launch also enables a separate 50 Hz winch tension loop with radial-motion feed-forward. Aircraft and winch rate limits are independent.

- **Aircraft telemetry** comes from MAVROS `state`, `extended_state`, `estimator_status`, `local_position/odom`, `local_position/velocity_local`, and `global_position/rel_alt`. Odometry provides the local pose and body-frame twist. `velocity_local` provides world-frame velocity for climb and line-direction calculations.
- **Winch telemetry** comes from `/gz/tether/` and includes length, range, extension, payout rate, tension, azimuth, elevation, drum load torque, and anchor force. Length and payout rate are the drum observables the controller needs. Angles and force use Gazebo world axes. Use the latest received samples and their local receipt times from `tether_telemetry()` and `quad_telemetry()`. The scalar tether messages carry no source timestamp.
- **Flight commands** use `publish_local_position()` or `publish_local_velocity()`. Both send to `/mavros/setpoint_raw/local` and require a recent connected, armed `GUIDED` state. Supply metres or metres per second in the MAVROS local **ENU** frame. MAVROS converts to MAVLink NED. A controller must periodically resend velocity targets and should be the only source of flight setpoints while it is active. See [ArduCopter Guided commands](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html).
- **Winch commands** use `/gz/tether/cmd_rate` in m/s for the finite-torque motor and `/gz/tether/cmd_release` (`Bool`, true) to restore the passive brake. `publish_winch_length()` retains the legacy ideal length servo on `/gz/tether/cmd_length`. Disable active ROS winch control before publishing manual commands.
- **Flight services** use `request_mode()`, `request_arm()`, `request_takeoff()`, and `request_land()`. Takeoff uses altitude in metres above home and requires armed `GUIDED`. These methods return an optional asynchronous request handle. An empty result means the request was not sent. Check the service response and confirm flight state through telemetry before advancing. Poll futures from a timer without blocking the executor.

The default endpoint prefixes are `/mavros` and `/gz/tether`. Override them with the `mavros_namespace` and `tether_namespace` parameters using absolute names without a trailing slash. Gazebo world and MAVROS local frames have independent origins. A controller combining their positions must align the frames first.

### RAW and EMA tether measurement filters

The supervisor selects RAW, EMA, or INTELLIGENT_EMA at startup using `filter_type`. The `controller.launch.py` entry point names the node `/controller` and loads `config/tethered_drone_params.yaml`, which enables simulation time and configures the filter. Alpha can be updated while the node runs. To load the same YAML through direct execution, remap the node name to match its `controller` key.

```bash
ros2 run tethered_drone tethered_drone_node --ros-args \
  -r __node:=controller \
  --params-file "$(ros2 pkg prefix tethered_drone)/share/tethered_drone/config/tethered_drone_params.yaml" \
  -p use_sim_time:=true
```

Direct execution without a parameter file defaults to RAW and alpha 0.1. RAW passes finite measurements through. The shipped controller YAML selects INTELLIGENT_EMA with alpha 0.05 and a 1.9-second lead horizon. Edit the YAML or override startup parameters to select a filter.

```bash
ros2 run tethered_drone tethered_drone_node --ros-args \
  -r __node:=controller \
  --params-file "$(ros2 pkg prefix tethered_drone)/share/tethered_drone/config/tethered_drone_params.yaml" \
  -p use_sim_time:=true -p filter_type:=EMA -p ema.alpha:=0.2
```

`ema.alpha` has a code default of 0.1 and a configured value of 0.075 in the controller YAML. It must be finite and in `(0, 1]`. EMA initializes directly from the first valid measurement, then applies `corrected = alpha × measurement + (1 − alpha) × previous`. Smaller alpha provides more smoothing and more lag. Alpha 1 passes measurements through. Azimuth follows the shortest angular difference across ±π. Vector components are smoothed independently. Every telemetry stream has its own filter state, updated once per received measurement.

`Filter<State>` implements RAW, EMA, and intelligent EMA for scalar and Vector3 values. `Estimator<State>` exposes the prediction/correction interface. RAW and EMA use hold-last-state prediction. Intelligent EMA applies a velocity-based lead over its configured lag horizon. Non-finite measurements produce no corrected publication and preserve the previous estimate. `filter_type` is read-only after startup. `ema.alpha` and `target_altitude_z` can be changed at runtime. Each measurement callback reads the current alpha and updates its estimator before correction, retaining the existing EMA history. If alpha is invalid, the estimator keeps its previous coefficient.

```bash
ros2 param get /controller filter_type
ros2 param set /controller ema.alpha 0.2
ros2 param get /controller ema.alpha
```

Direct execution without the node-name remap uses `/winch_supervisor`; address that node name when inspecting or setting its parameters.

For each bridged measurement, the node publishes a topic with the `_corrected` suffix and the same message type under the configured tether namespace.

- Scalars are `/gz/tether/length_corrected`, `range_corrected`, `extension_corrected`, `payout_rate_corrected`, `tension_corrected`, `azimuth_corrected`, `elevation_corrected`, and `drum_load_torque_corrected`, each using `std_msgs/msg/Float64` under `/gz/tether/`.
- `/gz/tether/anchor_force_corrected` uses `geometry_msgs/msg/Vector3`.
- `/gz/tether/relative_position_corrected` uses `geometry_msgs/msg/Vector3`. RAW and EMA reconstruct it from corrected range, azimuth, and elevation. Intelligent EMA predicts and smooths the Cartesian position as described below. It is published on the controller timer alongside `/gz/tether/relative_position`, which is reconstructed from raw measurements.

Corrected measurement topics are available as soon as their inputs arrive, including while the aircraft is disarmed. Position diagnostics are available once fresh range, angle, and length samples arrive and the target-altitude check passes. The controller uses corrected length for its takeoff gate and corrected relative position for XYZ feedback. RAW mode supplies the original values to that path. Control rejects range, angle, and length samples older than one simulation second. Predictive vehicle dynamics are a further development step.

```bash
ros2 topic echo /gz/tether/tension_corrected
ros2 topic echo /gz/tether/relative_position_corrected
```

Plot matching raw and corrected fields together in PlotJuggler to compare noise reduction and lag.

### Intelligent EMA position prediction

Select the new mode in `config/tethered_drone_params.yaml` and restart the controller. The shipped default is INTELLIGENT_EMA. The intelligent EMA section supplies independent alpha and lag parameters.

```yaml
controller:
  ros__parameters:
    use_sim_time: true
    filter_type: "INTELLIGENT_EMA"
    intelligent_ema:
      alpha: 0.075
      lag: 0.1
    # Use an empty string for a fixed station.
    station_odometry_topic: "/car/state"
```

The algorithm reconstructs raw Cartesian relative position from tether range, azimuth, and elevation, propagates it over the configured lag horizon, then applies EMA to that predicted measurement.

```text
p_measured  = Cartesian(range, azimuth, elevation)
p_predicted = p_measured + v_relative × lag
p_corrected = alpha × p_predicted + (1 − alpha) × previous_corrected
```

The first valid sample initializes the estimate from `p_predicted`. `lag` is an estimated lag/prediction horizon in seconds. The propagation uses no sample delta-t. The lead is applied once per newly consumed range sample, so repeated controller ticks with the same measurement retain the estimate. A zero lag gives ordinary Cartesian EMA. The controller uses this result on `/gz/tether/relative_position_corrected` for XYZ feedback. Scalar tether topics and anchor force use ordinary EMA with `intelligent_ema.alpha` in this mode.

Velocity comes from `/mavros/local_position/odom`. Body-frame linear and angular velocities are rotated using the odometry pose orientation. The aircraft attachment offset `(-0.08, 0, -0.06)` m contributes its rotational velocity. For the mobile station, `station_odometry_topic` supplies car odometry and the fairlead offset `(0, 0, 1.82)` m contributes its rotational velocity. The predictor uses aircraft attachment velocity minus fairlead velocity. These offsets match the current Quad X and Prius models. World and MAVROS ENU axes must be aligned.

An empty station odometry topic represents a fixed anchor. A configured topic requires station velocity as well as aircraft velocity. Missing or invalid odometry falls back to EMA with zero lead and a throttled warning. Aircraft odometry has a three-second freshness check for this predictor; the shared station-velocity helper requires station odometry within 0.5 s. Active winch control additionally requires aircraft odometry within 0.5 s. Message ages are used to check velocity freshness. Filter selection and station-topic selection are startup settings.

Alpha must be finite and in `(0, 1]`. Lag must be finite and nonnegative. Valid live changes apply at the next position correction while retaining history. Invalid live values retain the previous valid filter coefficient or horizon.

```bash
ros2 param set /controller intelligent_ema.alpha 0.1
ros2 param set /controller intelligent_ema.lag 0.2
```

A fixed lag horizon can reduce smoothing delay during approximately constant-velocity motion. The compensation is approximate during acceleration and turns, and larger horizons produce a larger position lead. Tune it against measured tracking error in SITL.

### Parallel relative-state EKF (publish-only)

`relative_estimator.type` selects `EKF` to run a parallel, publish-only estimator, or `LEGACY` to disable EKF monitoring. It never selects controller feedback. The controller always uses `filter_type`, currently `INTELLIGENT_EMA`, including when the EKF is enabled, invalid or rejecting measurements. Scalar corrected tether topics and the winch filter retain their existing settings. All `relative_ekf.*` parameters and the selector are read-only after startup. Change them in `config/tethered_drone_params.yaml` or a custom YAML, then restart the controller.

To try the EKF with the configured station input, start a single controller instance:

```bash
ros2 run tethered_drone tethered_drone_node --ros-args \
  --params-file ~/ardupilot-ros2-dev/ros2_ws/src/tethered_drone/config/tethered_drone_params.yaml \
  -p relative_estimator.type:=EKF
```

Alternatively, set `relative_estimator.type: "EKF"` in a copied YAML and select it through the existing `controller.launch.py params_file:=/absolute/path/to/ekf.yaml` argument. The supplied YAML enables `EKF` monitoring alongside intelligent EMA. It currently uses `/car/ground_truth` for station odometry when run directly; `controller.launch.py` selects its own `station_odometry_topic` argument (default `/car/state`). The tether update now uses range plus two projected bearing residuals, supporting vertical/overhead geometry. Only a near-zero total endpoint range remains geometrically undefined. This does not change intelligent EMA feedback.

The header `include/tethered_drone/relative_state_ekf.hpp` owns one six-state vector `[rx, ry, rz, vx, vy, vz]` and full 6x6 covariance. Position points from the fairlead to the UAV tether attachment and velocity is its derivative, expressed along fixed world ENU axes. It propagates constant relative velocity with actual elapsed time and continuous white-acceleration process covariance. The configured spectral densities have units m²/s³. It converts raw azimuth/elevation to a unit direction and corrects range plus two direction-error components in a frozen tangent basis, solves the innovation system with LLT and applies Joseph covariance updates. A fresh measured relative attachment velocity is a separate linear observation. The core accepts a full velocity covariance; the node currently uses the configurable world-axis `velocity_std` diagonal as a conservative approximation, not automatic attitude/twist covariance propagation.

Initialization converts the first coherent raw tether triple to Cartesian position, maps the same radial/tangent observation covariance to position with an added position floor, and optionally consumes a nearby velocity once as an uncertain prior. It never initializes to the requested target altitude. `tether_std` still describes raw range/azimuth/elevation standard deviations in metres/radians/radians (currently 0.08 each); `velocity_std` uses m/s (0.3, 0.3, 0.2). The default 11.345 NIS gate is a starting three-residual 99% threshold, not a flight-tuned guarantee. Zero disables gating. Invalid inputs, geometry, outliers or numerical failures do not corrupt an accepted state.

The projected measurement uses `u = r / norm(r)` and a 2x3 orthonormal basis `B` perpendicular to the predicted direction. The innovation is `[range_measured - norm(r); B * (u_measured - u)]`, and its 3x6 Jacobian has position rows `[u.transpose(); B / norm(r)]` and zero velocity columns. Keep `B` fixed for one correction; it is recomputed at the next event. `max_bearing_innovation` (default 1.0471975511965976 rad, 60 degrees) rejects large direction disagreements before their projection can alias opposite directions.

The raw independent angular covariance is propagated through the angle-to-direction Jacobian and `B`. First-order propagation loses a tangent variance at a pole, so `pole_cos_threshold` (0.2) blends toward the conservative isotropic envelope `sigma_azimuth^2 + sigma_elevation^2` as the smaller of measured/predicted horizontal unit-direction magnitudes approaches zero. `bearing_noise_floor` (0.02 rad) adds explicit direction-model uncertainty in both tangent axes. This is a conservative approximation, not an exact converted Gaussian likelihood or a numerical epsilon. Calibration remains necessary. The raw Gaussian plugin can publish elevation just beyond +/-pi/2; finite samples are converted periodically instead of discarding half the overhead noise. Non-finite observations and range below `minimum_range` remain rejected. The obsolete `minimum_horizontal_range` parameter is removed.

The adapter in `src/relative_state_estimator.cpp` runs from the existing 100 ms control timer. It samples the latest inputs, requiring a new message in every tether channel before another tether correction and a new message from both moving-platform odometry streams before another velocity correction. Intermediate faster samples are deliberately decimated. Tether scalars lack acquisition stamps: association uses ROS simulation receipt times with `max_input_skew` (0.05 s), not claimed exact sensor synchronization. Velocity streams also use this receipt-time tolerance. Events are ordered by receipt time; late events are discarded without replay. A temporary copy predicts to control time, preserving stored filter history. Pause does not repeatedly fuse cached samples; clock rewind clears the state and consumed IDs for reinitialization. A stamped combined tether interface and delayed-update replay remain future work.

The EKF publishes position only on `/gz/tether/ekf/relative_position`. `/gz/tether/relative_position_corrected` continues to publish intelligent EMA (or the configured legacy filter) and supplies the PID feedback. The EKF has no path into the PID, yaw controller, car preview or winch controller. It can coast for `max_measurement_age` (0.5 s) after an accepted tether sample. Missing/rejected tether data beyond that age, invalid geometry or a failed prediction sets `/gz/tether/ekf/valid` false and withholds only the EKF state outputs. It does not gate intelligent EMA or the controller. Interpret retained EKF plot values together with the validity flag.

For PlotJuggler, compare `/gz/tether/relative_position` (raw), `/gz/tether/relative_position_corrected` (intelligent EMA used by control), and `/gz/tether/ekf/relative_position` (EKF monitoring only). Add `/gz/tether/ekf/valid` alongside the EKF curves.

Diagnostics are published on the controller timer while EKF mode is selected:

- `/gz/tether/ekf/relative_position`: `Vector3`, EKF-only ENU relative position [m].
- `/gz/tether/relative_velocity_estimated`: `Vector3`, EKF-only ENU relative velocity [m/s].
- `/gz/tether/ekf/covariance`: `Float64MultiArray`, 36 row-major entries, state order `[rx, ry, rz, vx, vy, vz]` on both axes.
- `/gz/tether/ekf/tether_innovation`: `Float64MultiArray`, `[range m, tangent-1, tangent-2]`; direction residuals are dimensionless and approximately radians for small errors.
- `/gz/tether/ekf/tether_basis`: `Float64MultiArray`, six row-major values of the last attempted 2x3 tangent basis (zeros before a correction); use its rows to interpret the direction innovations. These are local sideways components, not fixed X/Y or azimuth/elevation.
- `/gz/tether/ekf/velocity_innovation`: `Float64MultiArray`, ENU `[vx, vy, vz]` m/s.
- `/gz/tether/ekf/tether_nis`, `/gz/tether/ekf/velocity_nis`: `Float64`, last attempted finite NIS.
- `/gz/tether/ekf/tether_status`, `/gz/tether/ekf/velocity_status`: `Int32`; 0 uninitialized, 1 initialized, 2 accepted, 3 invalid input, 4 invalid geometry, 5 outlier, 6 numerical failure.
- `/gz/tether/ekf/invalid_reason`: `String`, current output-invalidity explanation; empty when `valid` is true.
- `/gz/tether/ekf/valid`: `Bool`, current position availability. State outputs are not absolute car or UAV navigation estimates.

EKF warnings identify each missing, stale or future-dated input, excessive receipt-time skew, discarded out-of-sequence events, initialization failure, invalid/non-finite measurements, near-zero range, excessive bearing disagreement, invalid odometry quaternion/twist, prediction failures, covariance/LLT failures and NIS rejection. Timing and geometry warnings include measured values and limits. Output-unavailability warnings explain whether initialization, accepted-tether age, timestamps, prediction or geometry is preventing publication. Sensor-update rejection can occur while the estimate is still valid during its permitted coasting interval. Reusing an unchanged cached sample is normal and does not generate a warning.

Warnings appear immediately when a category's failure code changes, then at most once every five wall-clock seconds for that code; recovery logs `condition cleared`. Throttling uses a steady clock so simulation pause/reset does not suppress diagnostics. `/clock` at zero and clock rewind are explicitly reported. To inspect the current output reason:

```bash
ros2 topic echo /gz/tether/ekf/invalid_reason
```

An isolated ROS integration regression checks sample coasting, staleness, clock rewind, overhead reinitialization, coincident-endpoint rejection and recovery without a flight controller. It also confirms that intelligent EMA continues publishing controller feedback when the EKF is invalid and that their outputs have separate histories after a changed measurement. Pure-core regressions check the frozen-basis Jacobian, basis identities and covariance invariance, process covariance, velocity coupling, noisy replay, pole crossing, elevation-noise crossings, large-bearing rejection and Monte Carlo covariance coverage at overhead. These checks do not validate a real sagging cable or establish globally correct nonlinear uncertainty.

A deterministic 1,000-sample overhead replay (0.05 s intervals, seed 11, 0.08 raw Gaussian noise and 0.01 process spectral density per axis, first 100 samples excluded from RMSE) reduced relative-position RMSE from 1.058 m with the preceding spherical core to 0.088 m with the projected update; raw converted-position RMSE was 1.247 m. At exact noise-free overhead the old core could not initialize, while the projected core stayed valid. This compares the complete measurement changes, including accepting noisy elevations across the pole and the conservative covariance model, rather than only a coordinate substitution.

An isolated headless Gazebo/SITL run with `(0,0,15)` m target, ground-truth station odometry, 0.08 tether noise and intelligent EMA feedback kept EKF output valid during a 20 s hover, 8 s forward command at 0.5 m/s, and 10 s stop. Recorded EKF relative-position RMSE was 0.092, 0.051 and 0.181 m respectively; the stop-phase maximum error was 0.771 m. Metrics use latest received attachment-point truth and include asynchronous sampling effects. This validates overhead availability in this simulation, not improved EKF-based flight control or universal statistical consistency.

### Position controller and target altitude

RAW and EMA reconstruct the aircraft attachment position relative to the station fairlead from corrected endpoint range, azimuth, and elevation. Intelligent EMA uses the Cartesian predictor above. Angles are in radians and the vector uses Gazebo world ENU axes.

```text
x_corrected = range_corrected × cos(elevation_corrected) × cos(azimuth_corrected)
y_corrected = range_corrected × cos(elevation_corrected) × sin(azimuth_corrected)
z_corrected = range_corrected × sin(elevation_corrected)

error_i = target_i − position_corrected_i
I_i = clamp(I_i + ki_i × error_i × dt, −integral_limit_i, integral_limit_i)
D_i = low_pass(−(position_corrected_i − previous_position_i) / dt)
v_i = clamp(kp_i × error_i + I_i + kd_i × D_i, min_velocity_i, max_velocity_i)
```

The target is `(0.0, 0.0, target_altitude_z)` metres relative to the fairlead; X and Y are hardcoded in `follow_station_at()`. Three independent position PID loops produce world ENU velocity commands. With `station_velocity_feedforward=true`, the controller adds the station attachment velocity and subtracts the aircraft attachment's rotational velocity to command the aircraft body centre. Feed-forward participates in the aircraft's own velocity saturation and anti-windup. ArduPilot's inner velocity and attitude controllers track these commands in GUIDED mode. The X target has been restored to zero; the projected EKF measurement model supports overhead estimation while intelligent EMA continues to control the aircraft.

Velocity setpoints use an outer heading-to-yaw-rate controller from
`include/tethered_drone/yaw_controller.hpp`. The reference is the measured car
heading and feedback is the MAVROS aircraft odometry heading. Both quaternions
must be finite, nonzero, and received within 0.5 s; they are normalized before
extracting yaw. Car and MAVROS world ENU heading references must be aligned.

```text
heading_error = wrap_to_pi(car_yaw - quad_yaw)
P = yaw.kp * heading_error
I_candidate = clamp(I + yaw.ki * heading_error * dt, +/- yaw.integral_limit)
D = yaw.kd * low_pass(car_yaw_rate - wrap_to_pi(quad_yaw - previous_quad_yaw) / dt)
FF = car_yaw_rate + yaw.acceleration_feedforward * low_pass(d(car_yaw_rate)/dt)
yaw_rate_cmd = clamp(FF + P + I + D, +/- yaw.max_rate)
```

This is a full PID outer loop with conditional-integration anti-windup; ArduPilot closes the inner
rate/attitude control. P and I use the shortest heading error across +/-pi. D
uses measured car rate minus the wrapped aircraft heading rate, so following a
turn does not itself create derivative drag. The angle boundary does not create
a 2*pi spike, and a reference-angle step does not kick D. Its filter
uses `alpha_D = dt / (yaw.derivative_tau + dt)`. The optional feed-forward uses
measured car body angular Z as a planar approximation of heading rate. A nonfinite
car rate contributes zero feed-forward while valid heading feedback can still
align the quad. Filtered measured car angular acceleration is also fed forward
to compensate yaw-response lag when turns start or stop. Its gain is in seconds;
set `yaw.acceleration_feedforward=0.0` to disable this extra term. The same
derivative time constant filters both rate error and reference acceleration.

The I contribution is clamped by `yaw.integral_limit`. Integration freezes if
its candidate output would deepen rate saturation, including the feed-forward;
it may unwind when the error reverses. Setting Ki to zero clears the integral.
All contributions share `yaw.max_rate`. Elapsed ROS simulation time drives I and
D; a paused clock does not advance them. Disabling yaw, unavailable heading data,
non-GUIDED/disarmed state, a missing setpoint subscriber, a reset of aircraft PID,
a backward clock jump or a gap over 0.5 s clears yaw history. On restart, the first
update uses zero dt, preventing an integral or derivative jump.

The ROS ENU rate is positive counterclockwise. MAVROS converts it to MAVLink NED.
The outgoing `PositionTarget` enables XYZ velocity and yaw rate together, with
yaw angle ignored (type mask 1479). See the
[ArduPilot Guided command reference](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html).
Reversing changes translation without adding 180 degrees to the yaw reference.
For a fixed station, disabled yaw control, or missing/stale/invalid heading data,
the yaw controller requests zero yaw rate. Its calculation does not change XYZ;
the existing translation freshness checks may independently request zero velocity.
Attachment-velocity coordinate transforms do not command rotation.

All `yaw.*` settings are live-tunable. The headless-SITL configuration uses
Kp **0.8 s^-1**, Ki **0.015 s^-2**, Kd **1.0**, rate limit **0.9 rad/s**, integral
limit **0.08 rad/s**, derivative filter **0.2 s**, and acceleration feed-forward
**0.8 s**. Rate feed-forward is enabled. Gains, limits and filter times must be
finite and nonnegative; the rate limit must be positive.

```bash
ros2 param set /controller yaw.kp 0.8
ros2 param set /controller yaw.ki 0.015
ros2 param set /controller yaw.kd 1.0
ros2 param set /controller yaw.acceleration_feedforward 0.8
ros2 param set /controller yaw.max_rate 0.9
ros2 param set /controller yaw.enabled false  # zero rate and reset yaw history
```

The earlier surrogate-only gains were superseded by headless Gazebo/ArduPilot
SITL turning tests on 30 November 2026. The old standalone
`test/tune_yaw_controller.cpp` remains an exploratory surrogate, not the source
of the current gains. Real-run conditions and measured limits are recorded below.

Plot `/gz/tether/yaw/reference`, `measurement`, `error` [rad], and `rate_command`,
`proportional`, `integral`, `derivative`, `feedforward` [rad/s],
`reference_acceleration` [rad/s²], plus Bool flags
`valid` and `limited`. `limited` reports rate clipping or blocked integration.
These are emitted whenever a local velocity command is prepared. Unavailable or
disabled feedback reports `valid=false`, zero terms and zero rate. Use the
reference diagnostic instead of `/mavros/setpoint_raw/local/yaw`, whose angle
field is ignored. The outgoing rate is also visible on
`/mavros/setpoint_raw/local/yaw_rate`. A stopped controller leaves historical
samples in plotting buffers; check topic activity and flight state too.

Tune each axis under `pid.x`, `pid.y`, and `pid.z` in `src/tethered_drone/config/tethered_drone_params.yaml`. Each has `kp` [s⁻¹], `ki` [s⁻²], `kd` [dimensionless], `min_velocity` and `max_velocity` [m/s], `integral_limit` [m/s], and `derivative_tau` [s]. The current YAML gains `(kp, ki, kd)` are X `(0.6, 0.004, 0.15)`, Y `(0.6, 0.002, 0.15)`, and Z `(0.7, 0.02, 0.15)`. The integral gains were retuned with noisy car velocity and dead reckoning; the historical headless results below predate this retuning. X/Y velocity limits are ±5 m/s; Z is −5 to +5 m/s. The X/Y integral contributions are limited to ±0.4 m/s and Z to ±0.1 m/s. Derivative time constants are 0.25 s for X/Y and 0.2 s for Z. These are starting values for this simulation, and require retuning if the aircraft, tether, filtering, or update rate changes.

The derivative uses measured position to avoid a derivative kick on a target step. It is smoothed with `alpha_D = dt / (derivative_tau + dt)`. Integration freezes when it would push an output further into saturation, and can unwind when the error reverses. Setting `ki` or `kd` to zero disables that contribution. Limits apply independently per axis, so the combined horizontal speed can reach √2 times the axis limit.

PID timing uses elapsed ROS time, which follows Gazebo with `use_sim_time=true`. A paused clock does not integrate. A backward clock jump or a gap over 0.5 s resets the PID history. The integral and derivative history also reset during takeoff, while disconnected/disarmed/outside GUIDED, or when required measurements are unavailable or stale. Missing telemetry causes a zero-velocity request when GUIDED and armed. This PID delta-t is separate from the intelligent EMA's configured lag horizon.

All PID parameters can be changed while running. Invalid gains and limits are rejected. Gains, integral limits, and derivative time constants must be finite and nonnegative; the lower velocity limit must be negative and the upper limit positive.

```bash
ros2 param get /controller pid.z.kp
ros2 param set /controller pid.z.kp 0.7
ros2 param set /controller pid.z.ki 0.04
ros2 param set /controller pid.z.kd 0.15
ros2 param set /controller pid.x.max_velocity 1.5
```

Runtime changes last until the node restarts. Edit the YAML and rebuild the package to keep them.

Increase `kp` for a faster position correction, `kd` for more damping, and `ki` to remove a sustained offset. Larger derivative gains also amplify measurement noise. The integral limit bounds the integral contribution in velocity units. A limit much lower than the car's sustained speed can leave a following offset even when `ki` is increased. The first active PID update starts with zero integral and derivative history.

`target_altitude_z` is a double ROS parameter with a default of `15.0` m. The timer reads it on every callback, so it can be changed while the node runs.

```bash
ros2 param get /controller target_altitude_z
ros2 param set /controller target_altitude_z 6.0
```

Use a finite value greater than 0.5 m. The callback skips control when this condition is unmet. The parameter service can still accept a value that the callback subsequently skips.

The node publishes the reconstructed fairlead-to-aircraft attachment vector on `/gz/tether/relative_position` as `geometry_msgs/msg/Vector3`. This message has no header or timestamp. Its components use world ENU axes and its origin follows the fairlead. For comparison with MAVROS aircraft body position, align the world and local frames and account for the fairlead and aircraft attachment offsets.

```bash
ros2 topic echo /gz/tether/relative_position
ros2 topic echo /mavros/local_position/odom
ros2 topic echo /gz/tether/tension
```

### Headless coupled tracking validation (30 November 2026)

Seven complete Gazebo/ArduPilot SITL maneuver sequences compared the original
configuration, prediction-off, damping and filter candidates, and the final
configuration. Tests used 1 m/s forward/reverse driving, eight-second turns in
both directions (requested yaw rate +/-0.18 rad/s), reverse-path turns and
stationary settling intervals, with a 15 m fairlead-relative altitude target.
They ran in a separate Gazebo partition/ROS domain/port set. Temporary model
copies omitted camera processing, added independent aircraft ground-truth
odometry, and enlarged only the ground surface for long test paths. Vehicle,
rotor, tether and measurement-noise settings were retained.

Across maneuver samples (excluding initial hover), horizontal RMS attachment
error changed from **0.327 to 0.184 m**, peak horizontal error from **0.851 to
0.588 m**, heading RMS error from **2.60 to 1.85 degrees**, and peak heading error
from **9.16 to 5.04 degrees**. In the final five seconds, horizontal RMS error was
**0.088 m**, heading RMS error **0.62 degrees**, and altitude RMS error **0.058 m**.
Altitude RMS over the entire sequence was 0.094 m versus 0.070 m for the baseline;
the lower Z integral limit trades slower bias removal for less startup integral
overshoot. These are independent Gazebo attachment-point ground-truth errors,
not filtered tether-measurement errors.

The resulting YAML uses gentler XY gains, stronger position smoothing with a
matching velocity lead, future-velocity preview instead of position-lead bias,
and measured yaw-rate-error damping plus angular-acceleration feed-forward.
Settling is improved, but **zero overshoot or zero oscillation is not claimed**:
residual noise-driven motion and transient error remain. A queued 2 m/s
stress/direct-reversal test was cancelled when the tuning session was wrapped up;
that speed regime remains unvalidated. The historical checks below describe the
earlier configuration, not the current tuning.

### Initial PID tuning checks

The initial gains were exercised in three isolated headless Gazebo Harmonic / ArduPilot SITL runs of `quad_x_tether_car`, using the configured tether noise and INTELLIGENT_EMA alpha 0.075 with lag 1.2 s. Temporary test copies disabled camera rendering while retaining aircraft, car, and tether physics. The final run added a diagnostic Gazebo odometry publisher and calculated ground-truth attachment separation using the aircraft offset `(-0.08, 0, -0.06)` and car fairlead offset `(0, 0, 1.82)`, rotated into world axes.

The first horizontal candidate used `(kp, ki, kd) = (0.6, 0.03, 0.15)` with an integral limit of 0.3 m/s. It retained about 1.18 m RMS filtered horizontal error in the 15–20 s interval after the car started travelling at 1 m/s. Increasing the integral limit to 1.0 m/s and trying stronger gains led to the shipped X/Y values `(0.8, 0.12, 0.3)`. In the final run that same interval had about 0.20 m RMS filtered error and 0.27 m RMS ground-truth error. Z retained `(0.7, 0.04, 0.15)`.

With the final gains, the 15-to-6 m altitude step settled within ±0.3 m of the ground-truth target in about 11 simulation seconds. Ground-truth horizontal RMS error was about 0.06 m over the last five seconds of a 30 s straight drive at 1 m/s. Transient horizontal error reached about 1.81 m after starting the car and 1.06 m after stopping it. Over the last five seconds of the subsequent 25 s stationary interval, horizontal RMS error was about 0.08 m. PID velocity commands stayed within their configured limits. These observations cover this model and filter configuration. Sharp turns, higher car speeds, and different aircraft still require tuning.

The build and separate controller checks also covered live parameter updates, invalid-parameter rejection, integral anti-windup, derivative kick avoidance, paused clocks, clock resets, and zero-velocity requests when telemetry becomes stale or invalid.

### Current takeoff sequencing

The demo requests a hardcoded takeoff altitude of 10 m above home whenever paid-out cable length is below `target_altitude_z / 3.0`. Above that threshold it runs the position PID controller. The takeoff altitude and the controller's target use different reference points. Increasing the target sufficiently can enter the takeoff branch again during flight. Mode, arming, and takeoff requests are retried by the timer according to telemetry, and the demo does not track their asynchronous responses. The length-based takeoff gate and service sequencing are part of the current prototype.

## MAVROS package and namespace troubleshooting

Keep `mavros`, `mavros-extras`, `mavros-msgs`, and `libmavconn` on compatible package versions after installing or restoring ROS packages. A mixed installation can make `mavros_node` exit with a missing message-type-support symbol. Update the related packages together and rebuild `tethered_drone` against the installed messages.

```bash
sudo apt install ros-humble-mavros ros-humble-mavros-extras \
  ros-humble-mavros-msgs ros-humble-libmavconn ros-humble-mavlink
```

The launch explicitly places MAVROS under `<namespace>/mavros`. With the default empty prefix, state is `/mavros/state` and command services include `/mavros/set_mode` and `/mavros/cmd/arming`. With MAVROS 2.17, giving the process an empty launch namespace can place plugin interfaces at `/state`, `/set_mode`, and `/cmd/arming`. The supervisor and stream requester expect the `/mavros` interfaces.

```bash
ros2 topic info /mavros/state
ros2 topic echo /mavros/state --once
ros2 service list | grep -E 'mavros/(set_mode|cmd/arming)'
```

A state-topic publisher confirms that the ROS interface is present. Its `connected` field confirms the MAVLink heartbeat connection. The supervisor also requires tether length and anchor-force messages before attempting mode or arming requests. Arming can still be rejected while the estimator and sensors initialize. Read `/mavros/statustext/recv` for the FCU reason. During the isolated startup check, `Arm: Accels inconsistent` cleared after settling and a subsequent request succeeded.

### Car state prediction and aircraft preview

`include/tethered_drone/car_state_predictor.hpp` owns the car subscriptions: the
configured `station_odometry_topic` (normally `/car/state`, `Odometry`) and
`car_prediction.command_topic` (normally `/car/cmd_vel`, `Twist`). The supervisor
also uses that same measured odometry for station velocity, tether prediction,
and yaw following. A fixed station (`station_odometry_topic:=none`) has no car
subscriptions and no preview contribution.

This is a short-horizon kinematic predictor, not a Kalman filter. Every control
update starts from the latest measured chassis pose, body-forward speed, and
body yaw rate. Initial virtual steering is inferred from measured motion:

```text
initial_steering = clamp(atan(wheelbase * measured.angular.z / measured.linear.x), +/- max_steering)
target_steering = clamp(atan(wheelbase * cmd.angular.z / cmd.linear.x), +/- max_steering)
x_dot_rear = speed * cos(yaw)
y_dot_rear = speed * sin(yaw)
yaw_dot = speed * tan(steering) / wheelbase
```

This uses the no-slip
[bicycle model](https://control.ros.org/humble/doc/ros2_controllers/doc/mobile_robot_kinematics.html#car-like-bicycle-model).
Below 0.1 m/s measured forward-speed magnitude, initial steering is set to zero
because yaw-rate noise divided by near-zero speed is unreliable. Steering-joint
positions are not subscribed to; steering is an estimate from measured motion.
A zero forward command requests zero target steering, while predicted steering
moves toward that target at `car_prediction.max_steering_rate` instead of
straightening instantly. The model cannot spin in place. Signed speed handles
reversing without adding pi to the heading.

Forward speed ramps from its measured value toward the bounded command using
the acceleration/braking limit. Rear-axle motion is integrated in steps of at
most 10 ms with midpoint steering and analytic speed-ramp distance. The result
is converted back to the chassis origin using `rear_axle_offset`, then accounts
for the rotated `(0, 0, 1.82)` m fairlead offset. A stop command during a turn
therefore predicts continued turning while braking and straightening. A zero
preview horizon preserves the measured pose and twist unchanged. Chassis Z,
roll and pitch stay fixed; the preview contribution is XY only.

The configured horizon is **0.5 s**. Startup geometry and speed limits match the
current car: wheelbase 2.86 m, rear axle 1.45 m behind the chassis origin,
maximum speed 2 m/s, acceleration/braking 1 m/s² and virtual steering limit
0.5 rad. The new `max_steering_rate` defaults to **1.0 rad/s**, is configurable in
YAML, and requires restarting the controller. This is an approximate virtual
steering response, not a measured or identified Gazebo servo rate. A teleop
request of 3 m/s does not predict an instantly achieved 3 m/s. Individual-wheel
steering, tyre slip, suspension, terrain and covariance propagation are not modeled.
Historical tracking validation above predates this steering-response change.

The aircraft's existing relative-position PID and measured station-velocity
feed-forward remain. The default velocity preview adds only the predicted change in horizontal
station velocity:

```text
preview_velocity_xy = predicted_fairlead_velocity_xy - measured_fairlead_velocity_xy
velocity_cmd = PID(current_relative_target, current_relative_position,
                   measured_station_feedforward + preview_velocity)
```

This anticipates acceleration, braking and turns without a constant-speed lead
bias or counting station velocity twice. Set
`car_prediction.velocity_feedforward=false` only to compare the older
`Kp * predicted_displacement` formulation. The preview participates in the existing aircraft
velocity saturation and anti-windup. It does not alter measured velocities used
by the winch or intelligent EMA, the altitude target, or the measured car heading used by yaw-rate control.
The preview and `station_velocity_feedforward` switches are independent.

Car state and command receipt ages must both be within 0.5 s of ROS simulation
time. Missing, nonfinite, invalid or stale prediction inputs remove only the
preview; existing measured-state control and its freshness checks still apply.
A backward clock jump makes old samples ineligible until new messages arrive.
The model assumes the latest command is held over the prediction horizon; it does
not extrapolate indefinitely between lost measurements. It predicts from the
latest sample, without additional compensation for transport latency.

```bash
ros2 param set /controller car_prediction.horizon 0.5
ros2 param set /controller car_prediction.horizon 0.0  # zero preview displacement
ros2 param set /controller car_prediction.enabled false
ros2 param set /controller car_prediction.enabled true
```

Enable, velocity-preview selection and horizon are live settings; horizon must be finite and within [0, 2] s.
Topic and physical-model settings are startup-only YAML parameters. Rebuild/source
the package after editing YAML to install the updated configuration.

At each aircraft timer tick (including before arming/takeoff), diagnostics are
published on:

- `/car/predicted_state` (`Odometry`): predicted chassis pose/twist in the input
  odometry frames. Its timestamp is the measurement timestamp plus the horizon.
  Covariance arrays are left unset (zero); they are not uncertainty estimates.
- `/car/prediction_offset` (`Vector3`): predicted fairlead displacement in world
  axes, metres. This remains a position forecast, not the applied velocity term.
- `/car/prediction_velocity` (`Vector3`): actual additional XY velocity term [m/s].
  It is zero at constant straight speed and for a zero prediction horizon.
- `/car/prediction_valid` (`Bool`): whether a current preview was available.
  Invalid/disabled updates publish false and a zero offset; no new predicted
  odometry is published. Previously displayed predicted odometry can remain in a
  plotting buffer, so inspect validity as well. Validity reports prediction
  availability, not whether the aircraft is currently applying the preview.

The two fairlead positions are differenced in the input odometry world frame
before adding this displacement to station-relative control. No MAVROS local position is
subtracted from a Gazebo world position. The displacement axes and MAVROS local
ENU axes must still be aligned, as required by the existing velocity feed-forward.

## Active winch tension control

Build the new Gazebo plugin before running the controller; the startup script only auto-builds a missing library, so an existing older library must be rebuilt explicitly. Use the [motor build instructions](../ardupilot_ws/gz_ws/src/ardupilot_gazebo/docs/active_winch.md#build-and-tests), then rebuild/source this ROS workspace.

For the mobile station, start the stack and then the controller in separate sourced terminals:

```bash
ros2 launch tethered_drone copter_sim.launch.py world:=quad_x_tether_car mode:=gui
ros2 launch tethered_drone controller.launch.py
```

For a fixed station, select `none` for the station odometry topic:

```bash
ros2 launch tethered_drone copter_sim.launch.py world:=quad_x_tether mode:=gui
ros2 launch tethered_drone controller.launch.py station_odometry_topic:=none
```

To run only the aircraft controller with the passive brake, pass `winch_enabled:=false`. A custom YAML is selected with `params_file:=/absolute/path/to/params.yaml`. Launch arguments override `winch.enabled` and `station_odometry_topic` in that file. For a moving station, `tethered_car_winch_params.yaml` is loaded after the main YAML and sets reel command limits to −5/+5 m/s. Edit that file to tune car reel speeds, or pass `car_winch_params_file:=none` to keep the speed settings from your main YAML. Fixed-station launches skip the car overrides and retain −2/+2 m/s. Direct execution without YAML defaults to winch disabled, fixed station, and RAW position filtering.

The node's aircraft loop remains at 10 Hz to preserve the intelligent EMA tuning. The winch loop runs separately at 50 Hz and uses a low-delay tension filter. Both tether worlds now publish at 50 Hz. In active mode the plugin uses motor torque to track cable speed, not the legacy ideal velocity command. Commands expire after 0.5 simulation seconds and return to the passive brake. Clock pauses do not consume that lease.

```text
radial_rate = unit(relative_position) dot relative_attachment_velocity
rate_cmd = radial_rate_filtered + winch.kp * (tension_filtered - tension_reference) + I
```

Positive rate means payout. The integral uses simulation time and is limited by `winch.integral_limit`. Integration freezes when it would deepen rate saturation or an observed motor tracking shortfall under torque saturation. Invalid/stale inputs, disarmed/non-GUIDED state, and clock discontinuities reset and release only the winch loop. The active loop uses raw tension through its own time-constant filter; `/gz/tether/tension_corrected` remains a separate measurement diagnostic.

All `winch.*` settings except the fixed timer period are available in YAML; controller gains, filters, reference and speed limits can be tuned at runtime. Defaults are reference 0.4 N, Kp 0.6 m/(N s), Ki 0.2 m/(N s²), integral limit 0.5 m/s, speeds ±2 m/s for the fixed station and ±5 m/s for the car, tension filter 0.04 s, and radial filter 0.08 s. Keep ROS and SDF command limits consistent when tuning. The aircraft's ±5 m/s limits remain independent. Reel torque and acceleration limits are unchanged, so raising command limits does not guarantee immediate tracking at the new speed. Restart Gazebo to reload the mobile world and rebuild/source the ROS package to install the new YAML; the C++ plugin does not need rebuilding for this SDF change.

```bash
ros2 param set /controller winch.tension_reference 0.5
ros2 param set /controller winch.kp 0.6
ros2 param set /controller winch.ki 0.2
ros2 param set /controller winch.enabled false
ros2 param set /controller winch.enabled true
ros2 param set /controller station_velocity_feedforward false
```

For manual motor tests, disable the ROS winch first. Repeated messages keep its command lease alive:

```bash
ros2 param set /controller winch.enabled false
ros2 topic pub --rate 50 /gz/tether/cmd_rate std_msgs/msg/Float64 '{data: 0.2}'
# Stop the publisher; passive mode resumes after the command timeout.
ros2 topic pub --once /gz/tether/cmd_release std_msgs/msg/Bool '{data: true}'
```

Plot `/gz/tether/cmd_rate`, `payout_rate`, `rate_target`, `tension`, `motor_torque`, `motor_integral`, `motor_saturated`, and `rate_active`. Outer-loop diagnostics are `/gz/tether/winch/tension_filtered`, `radial_rate`, `tension_error`, `integral`, `motor_torque`, and `limited`. The actuator flags report actual mode and torque saturation; `winch/limited` reports outer rate saturation or motor anti-windup. Motor diagnostics are published without synthetic measurement noise.

The current cable is massless and straight with unilateral spring-damper tension. A motor overload can back-drive the drum beyond commanded speed. A speed mismatch is deliberately allowed and can lose tension during rapid descent. Cable weight, catenary estimation, and a trajectory governor are not implemented. The plugin's `max_tension` remains a force-model clamp, not a cable-breakage model.

```bash
colcon test --packages-select tethered_drone --event-handlers console_direct+
colcon test-result --verbose
```

The mobile SITL validation exercised takeoff, the altitude step, car drive/stop, runtime enable/disable, command timeout, and manual release. The fixed-station ROS test verified launch selection and independent aircraft commands above reel speed. Mean measured tension in the final five seconds of each flight phase was approximately 0.40 N for the 0.4 N reference; transient slack remains possible. Details are recorded in the active winch guide.

The [active winch design guide](../ardupilot_ws/gz_ws/src/ardupilot_gazebo/docs/active_winch.md) describes actuator physics, telemetry, limits, and references.

## Mobile winch car

The `quad_x_tether_car` world adds a simplified Prius with a roof-mounted winch and the tethered Quad X. The car retains the source body and wheel visuals, with a single body collision, rigid rear-wheel mounts, and front steering. The station base is attached to the car chassis by `station_mount_joint`, a fixed joint. The drum remains free to rotate about `drum_joint`. The fairlead is at `(0, 0, 1.82)` m in the car frame, and the tether plugin evaluates the moving anchor's pose and velocity every physics step.

The car controller and its short-horizon predictor use `/car/state` (`nav_msgs/msg/Odometry`), produced by `car_dead_reckoning_node` from noisy velocity. `/car/ground_truth` remains the clean world-frame reference for plots and error analysis, while `/car/odom` remains Ackermann wheel odometry with its independent local origin.

The mobile bridge starts the dead-reckoning node automatically. The data flow is:

1. Gazebo's second `OdometryPublisher` publishes `/model/tether_car/state`, with zero-mean Gaussian velocity noise configured by `<gaussian_noise>0.2</gaussian_noise>` in `models/tether_car/model.sdf`.
2. The bridge exposes that raw measurement as `/car/state_raw`. Its pose is still clean, but each linear velocity component has standard deviation 0.2 m/s and each angular component has standard deviation 0.2 rad/s, at 30 Hz.
3. `car_dead_reckoning_node` takes the first pose only to initialize X, Y, heading, and height in `world`. Subsequent poses are ignored. It averages successive body-frame X/Y velocities and yaw rates, integrates their circular arc over the simulation timestamp interval, and publishes `/car/state`. The body's X/Y motion is rotated into world coordinates using the integrated heading, rather than true heading. Height stays at its initial value, and roll, pitch, vertical speed, and roll/pitch rates are zero because this is a planar car model.

Velocity and yaw-rate errors therefore accumulate into position and heading drift; the pose is not independently perturbed or corrected toward ground truth. Zero-mean noise gives random drift, which can reverse direction rather than increasing monotonically. No velocity bias is added. The short-horizon car predictor still previews commands starting from the latest integrated state; it does not remove that accumulated error.

Set `<gaussian_noise>` to `0.0` to disable the injected velocity noise, then restart Gazebo. Integration error may still remain. Noise does not change physics or car commands. Harmonic's built-in option exposes one shared standard deviation for all velocity components and leaves raw pose clean; see the [Gazebo implementation](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/odometry_publisher/OdometryPublisher.cc). The planar integrator uses X/Y linear velocity and Z angular velocity only.

The node uses message timestamps, so pausing Gazebo does not accumulate wall-clock motion. Duplicate timestamps are ignored; a backward timestamp reinitializes from the new raw pose after a simulation reset. Restarting the node also starts a new integration history. Non-finite planar velocities and changes to frame IDs during integration are rejected. Pose is expressed in `world`; twist remains in `car/chassis`. Covariance is not propagated: zero arrays do not represent confidence in the drifting state. Clean and noisy Gazebo publishers use separate covariance and TF topics, and no estimated TF is broadcast by this node.

To select clean input or inspect the measured and integrated states:

```bash
ros2 launch tethered_drone controller.launch.py station_odometry_topic:=/car/ground_truth
ros2 topic echo /car/state_raw --once
ros2 topic echo /car/state --once
```

For standalone use outside the mobile bridge launch:

```bash
ros2 run tethered_drone car_dead_reckoning_node --ros-args -p use_sim_time:=true
```

Its startup parameters are `input_topic` (default `/car/state_raw`) and `output_topic` (default `/car/state`). Run one instance per output topic. Historical tracking results above used clean car state and predate dead reckoning. Rebuild/source the ROS package and restart the bridge and controller to use this path. No custom Gazebo plugin compilation is required.

The bridge accepts `geometry_msgs/msg/Twist` on `/car/cmd_vel` and publishes `nav_msgs/msg/Odometry` on `/car/odom` and `/car/ground_truth`, plus `sensor_msgs/msg/JointState` on `/car/joint_states`. Odometry uses a local `car/odom` frame. Ground truth uses `world` and includes the car spawn offset. Existing drone and tether topics are available in the same profile. To bridge a separately started mobile world, use `gazebo_bridge.launch.py world:=quad_x_tether_car`.

### Keyboard teleoperation

Run the installed ROS node from a sourced interactive terminal.

```bash
ros2 run tethered_drone car_teleop.py
```

Use W/S for forward/reverse, A/D for forward turns, Z/C for reverse turns, Space to stop, and Q or Ctrl+C to exit. The node sends commands at approximately 20 Hz, restores terminal settings on exit, and sends zero commands after 0.6 s without a key. Terminal key repeat determines how a held key is received. Startup parameters are `speed` (3.0 m/s requested linear speed), `turn_rate` (1.0 rad/s requested angular speed), and `key_timeout` (0.6 s).

```bash
ros2 run tethered_drone car_teleop.py --ros-args \
  -p speed:=0.25 -p turn_rate:=0.05 -p key_timeout:=0.6
```

Ackermann steering requires translational motion to turn. The car plugin caps speed at ±2 m/s and acceleration at ±1 m/s², so the default 3.0 m/s teleop request is limited to 2 m/s by Gazebo. Steering limits also constrain achievable turns. A zero command causes deceleration according to the acceleration limit. The key timeout runs inside the keyboard node. The car plugin retains its last command if that node terminates without sending a stop.

If your ROS CLI lacks the `run` extension, install `ros-humble-ros2run` or execute the ROS node directly after sourcing the workspace.

```bash
python3 ~/ardupilot-ros2-dev/ros2_ws/src/tethered_drone/scripts/car_teleop.py
```

### Run the 15 m to 6 m altitude demo

Build the package and source ROS plus the overlay in each terminal. Install PlotJuggler's ROS plugins if needed to visualize the states.

```bash
source /opt/ros/humble/setup.bash
cd ~/ardupilot-ros2-dev/ros2_ws
colcon build --packages-select tethered_drone
source install/setup.bash
```

In the first terminal, start Gazebo, SITL, MAVROS, and the bridge.

```bash
ros2 launch tethered_drone copter_sim.launch.py world:=quad_x_tether_car mode:=gui
```

In the second terminal, start the aircraft controller. Starting it activates its GUIDED, arming, and takeoff requests. Omitting `target_altitude_z` uses the default 15.0 m target above the moving fairlead. X and Y targets are zero.

```bash
ros2 launch tethered_drone controller.launch.py
```

In the third terminal, start `car_teleop.py` as shown above.

After the aircraft approaches 15 m relative altitude, change the live target from another sourced terminal.

```bash
ros2 param set /controller target_altitude_z 6.0
ros2 param get /controller target_altitude_z
```
The target is a ROS parameter. The current node publishes measured position. Drive the car from the keyboard terminal to observe the relative X/Y tracking response.

The [mobile demo GIF](../README.md#mobile-car-tracking-and-altitude-step) shows this workflow. The [mobile tether guide](../ardupilot_ws/gz_ws/src/ardupilot_gazebo/docs/quad_x_tether_car.md) describes the copied model, roof joint, topics, and moving-anchor dynamics.

### Current controller assumptions (Needs some LOVE)

Position PID gains and per-axis velocity limits are configurable in YAML and at runtime. Station-velocity feed-forward reduces following offsets, while position PID corrects residual error. A command-driven bicycle preview adds an optional short-horizon XY lead; it is not a Kalman state estimator. Its target altitude is relative to the fairlead, and its takeoff service requests 10 m above home through the length-based gate described above. Tether sample availability, finite range/angle checks, and sample-age rejection are implemented. Service-response sequencing and a flight-state machine remain further development steps. The winch has independent tension control. There is no speed-feasibility guard between aircraft and winch: faster aircraft motion is allowed to produce reel saturation, slack, or increased tension. Anti-windup bounds integrals; it does not make an infeasible motion feasible. Cable mass, physical sag, and cable-shape-aware estimation remain future work.

## Connect MAVROS to a physical flight controller

Run only the MAVROS launch, use wall time, and point `fcu_url` at the controller. Substitute the actual serial device and configured baud rate.

```bash
ros2 launch tethered_drone sim_apm_udp.launch.py \
  fcu_url:=serial:///dev/ttyACM0:115200 use_sim_time:=false bridge_clock:=false
```

The same launch accepts a MAVLink UDP endpoint. The default simulation listener is `udp://127.0.0.1:14560@`. Use `namespace`, `tgt_system`, and `tgt_component` for independently configured vehicles.
