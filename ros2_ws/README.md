# ROS 2 workspace

`tethered_drone` provides three entry points for the drone workflow. The combined launch supervises SITL, Gazebo, MAVROS, and the Gazebo bridge. The MAVROS-only launch is also the entry point for a physical flight controller. The bridge-only launch connects to an existing Gazebo instance. The differential-drive example remains available through `spawn_robot.launch.py` and requires its own controller dependencies.

## Station IMU and tether-only following

The default controller no longer subscribes to car odometry or car commands. It corrects the measured/estimated fairlead-to-UAV position error with XYZ PID; car-motion preview and translational station-velocity feed-forward are disabled. The six-state relative EKF retains UAV IMU acceleration prediction and projected tether correction. `odometry_velocity_enabled: false` disables its MAVROS-minus-station velocity observation and velocity initialization: UAV world velocity alone is not relative velocity when the station moves. Relative velocity is then inferred through the coupled prediction/tether updates. The station IMU acceleration is published for future work but is not yet subtracted in prediction; station acceleration remains assumed zero. Moving-station maneuvers therefore remain model disturbances, and tracking can lag without preview/feed-forward.

Both `tether_station` and the roof-mounted station in `tether_car` contain a 50 Hz Gazebo IMU, mounted on the rigid station `base_link`, not on the rotating drum. `/station/imu` is bridged to **`/gz/station/imu`** (`sensor_msgs/msg/Imu`). Its sensor axes are forward-left-up and aligned with the station; the quaternion describes sensor orientation relative to ENU. Explicit ENU localization preserves a nonzero spawn heading instead of resetting heading to zero at startup. Current worlds use zero ENU heading offset. The message frame is `station_imu` and it carries simulation acquisition timestamps.

The aircraft yaw controller now takes both heading and reference turn rate from this IMU; aircraft heading still comes from MAVROS. Positive yaw is counterclockwise about world +Z. IMU angular Z approximates heading rate for the approximately level station. Set `station_imu.topic`, `station_imu.frame` and `station_imu.max_age` in YAML before startup. Both source and receipt times must be fresh; future/zero timestamps, wrong frame, unavailable orientation/rate and invalid quaternions disable yaw and reset its PID, with zero yaw rate and `/gz/tether/yaw/valid=false`. There is no fallback to car heading. Fixed stations can also provide a nonzero heading reference. XYZ control continues from tether position if station heading becomes unavailable.

Gazebo supplies **ideal orientation**, not a magnetometer-based AHRS estimate. The configured SDF noise affects gyro (0.002 rad/s per axis) and accelerometer (0.02 m/s² per axis) only. The bridge currently reports all-zero covariance arrays, which mean unknown covariance, not perfect confidence. No orientation noise is injected or heading covariance calibrated here. A physical accelerometer/gyro alone cannot supply drift-free absolute yaw; a future compass/AHRS or other heading reference will need its own noise/bias model. The relative EKF still has six states: station yaw is not yet a state or observation, so its H/R dimensions are unchanged and IMU angular noise is not reused as yaw covariance.

```bash
# Mobile station: ±5 m/s winch limits, independent of odometry selection.
ros2 launch tethered_drone copter_sim.launch.py world:=quad_x_tether_car mode:=headless
ros2 launch tethered_drone controller.launch.py

# Fixed station: retain the common ±2 m/s winch limits.
ros2 launch tethered_drone controller.launch.py car_winch_params_file:=none

ros2 topic echo /gz/station/imu --once --qos-reliability best_effort
ros2 topic echo /gz/tether/yaw/reference --once
ros2 topic echo /gz/tether/yaw/valid --once
ros2 node info /controller
```

Plot `/gz/station/imu/orientation/{x,y,z,w}`, `/gz/station/imu/angular_velocity/z`, and the existing `/gz/tether/yaw/{reference,measurement,error,rate_command,valid}` diagnostics. The sensor also exposes `linear_acceleration/{x,y,z}` as body-frame specific force, including approximately +g on Z at rest. Integrating this acceleration for station position will require attitude/gravity compensation, bias handling and additional constraints to limit drift.

The optional legacy car odometry/prediction code remains available for comparison. Re-enabling it requires explicitly selecting an odometry topic and the corresponding YAML switches; the current defaults leave it disconnected. In RAW mode without odometry there is no relative-velocity observation: winch tension PI remains active with zero radial-velocity feed-forward. EKF mode supplies its estimated relative velocity to the winch.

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
ros2 launch tethered_drone controller.launch.py station_odometry_topic:=none car_winch_params_file:=none
```

Use `ros2 node info /controller` from another sourced terminal to inspect the connections. Starting this node activates the station-relative position-control demo. Its 100 ms wall timer requests GUIDED mode and arming, then requests takeoff before publishing XYZ velocity commands. Run this demo with the tethered SITL stack and give it ownership of the flight setpoints. The Gazebo plugin starts in passive brake/take-up mode. The controller launch also enables a separate 50 Hz winch tension loop with radial-motion feed-forward. Aircraft and winch rate limits are independent.

- **Aircraft telemetry** comes from MAVROS `state`, `extended_state`, `estimator_status`, `local_position/odom`, `local_position/velocity_local`, and `global_position/rel_alt`. Odometry provides the local pose and body-frame twist. `velocity_local` provides world-frame velocity for climb and line-direction calculations.
- **Winch telemetry** comes from `/gz/tether/` and includes length, range, extension, payout rate, tension, azimuth, elevation, drum load torque, and anchor force. Length and payout rate are the drum observables the controller needs. Angles and force use Gazebo world axes. Use the latest received samples and their local receipt times from `tether_telemetry()` and `quad_telemetry()`. The scalar tether messages carry no source timestamp.
- **Flight commands** use `publish_local_position()` or `publish_local_velocity()`. Both send to `/mavros/setpoint_raw/local` and require a recent connected, armed `GUIDED` state. Supply metres or metres per second in the MAVROS local **ENU** frame. MAVROS converts to MAVLink NED. A controller must periodically resend velocity targets and should be the only source of flight setpoints while it is active. See [ArduCopter Guided commands](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html).
- **Winch commands** use `/gz/tether/cmd_rate` in m/s for the finite-torque motor and `/gz/tether/cmd_release` (`Bool`, true) to restore the passive brake. `publish_winch_length()` retains the legacy ideal length servo on `/gz/tether/cmd_length`. Disable active ROS winch control before publishing manual commands.
- **Flight services** use `request_mode()`, `request_arm()`, `request_takeoff()`, and `request_land()`. Takeoff uses altitude in metres above home and requires armed `GUIDED`. These methods return an optional asynchronous request handle. An empty result means the request was not sent. Check the service response and confirm flight state through telemetry before advancing. Poll futures from a timer without blocking the executor.

The default endpoint prefixes are `/mavros` and `/gz/tether`. Override them with the `mavros_namespace` and `tether_namespace` parameters using absolute names without a trailing slash. Gazebo world and MAVROS local frames have independent origins. A controller combining their positions must align the frames first.

### RAW or EKF relative-state feedback

`filter_type` is the single startup selector for the relative state used by the aircraft XYZ controller and the winch radial-rate calculation. Only `RAW` and `EKF` are accepted. `controller.launch.py` names the node `/controller` and loads `config/tethered_drone_params.yaml`, which selects **EKF**. Direct execution without YAML defaults to **RAW**. Restart the node to change the read-only selector.

```bash
# Use the shipped EKF configuration.
ros2 launch tethered_drone controller.launch.py

# Or run RAW feedback with the same controller configuration.
ros2 run tethered_drone tethered_drone_node --ros-args \
  -r __node:=controller \
  --params-file "$(ros2 pkg prefix tethered_drone)/share/tethered_drone/config/tethered_drone_params.yaml" \
  -p filter_type:=RAW

ros2 param get /controller filter_type
```

RAW directly reconstructs Cartesian relative position from finite range, azimuth and elevation, with inputs no older than one simulation second. Raw measurements are not smoothed. With the default `odometry_velocity_enabled=false`, RAW does not publish relative velocity and winch tension PI runs without radial-velocity feed-forward. The optional odometry velocity path requires `odometry_velocity_enabled=true`: it subtracts fairlead velocity from aircraft attachment velocity, rotating body twists into aligned world ENU axes with the aircraft offset `(-0.08,0,-0.06)` m and mobile fairlead offset `(0,0,1.82)` m. Without a station odometry topic that optional path assumes a fixed anchor; do not enable it for a moving station whose velocity is unknown.

EKF supplies both its estimated relative position and velocity. There is **no automatic RAW fallback** when EKF output is unavailable. Invalid/uninitialized/stale EKF output stops selected-state publication, resets the XYZ PID and requests zero aircraft velocity when GUIDED and armed. The winch releases its active command when selected position or required tension/payout telemetry is unavailable. If velocity alone is unavailable, its radial feed-forward is zero. This returns the plugin to passive behavior. Estimator validity does not guarantee that the aircraft is armed or that all other control inputs are ready.

Selected-state diagnostics under the configured tether namespace (default `/gz/tether`) are:

- `relative_position`: raw Cartesian reconstruction [m], available in both modes when its inputs are fresh.
- `relative_position_corrected`: the selected RAW or EKF position [m], exactly the position used by the XYZ PID.
- `relative_velocity_corrected`: the selected measured RAW or estimated EKF relative attachment velocity [m/s], used with selected position to calculate the winch radial rate.
- `relative_state_valid`: whether selected position feedback is available. Selected velocity may separately be unavailable in RAW mode if odometry is missing/stale.

All vectors use fixed world ENU axes, from the fairlead toward the aircraft tether attachment. Position diagnostics update on the 100 ms aircraft timer, independently of arming and target validation. Both modes still require fresh paid-out `length` for the takeoff gate; this gate now uses the raw encoder measurement. Station/car preview is disabled by default; yaw reference comes from the station IMU. Winch tension and payout rate remain raw measurements with the winch controller's own time-constant filtering.

EMA and intelligent EMA, their alpha/lag parameters, and the separate `relative_estimator.type` selector are removed. `filter.hpp` now contains only the RAW/EKF enum and parser; the unused templated `Filter`/`Estimator` implementation is removed. Per-scalar and `anchor_force_corrected` EMA topics are no longer published; plot the raw scalar topics or the dedicated winch diagnostics instead. The EKF uses range plus projected unit-bearing residuals.

### Ground truth versus noisy telemetry and EKF

The tether plugin publishes a clean copy of each sensor-like measurement under `/tether/ground_truth/`; `gazebo_bridge.launch.py` exposes these under `/gz/tether/ground_truth/` for both fixed and mobile tether worlds. Existing `/gz/tether/<name>` measurements retain their configured noise. SDF `<range_std>` [m], `<azimuth_std>` [rad], and `<elevation_std>` [rad] independently set the three tether sensor standard deviations (currently 0.15, 0.08, 0.08). Omitted values fall back to `<std_noise>`, which still configures the other measurements. The EKF YAML matches these three raw sensor standard deviations in `relative_ekf.tether_std`; they are not variances. Restart Gazebo after SDF changes and restart the supervisor after EKF parameter changes. Compare matching `length`, `range`, `extension`, `payout_rate`, `tension`, `azimuth`, `elevation`, `drum_load_torque`, and `anchor_force` topics directly. Motor diagnostics already have no synthetic noise and are unchanged.

For PlotJuggler, overlay x/y/z components of:

- `/gz/tether/ground_truth/relative_position`: true fairlead-to-UAV attachment vector [m].
- `/gz/tether/relative_position`: Cartesian reconstruction from noisy tether measurements [m].
- `/gz/tether/ekf/relative_position`: EKF position [m], available with `filter_type=EKF`.

Overlay these velocity components as well:

- `/gz/tether/ground_truth/relative_velocity`: true UAV attachment velocity minus fairlead velocity [m/s].
- `/gz/tether/relative_velocity_estimated`: EKF relative velocity [m/s].
- `/gz/tether/relative_velocity_corrected`: the selected RAW measured or EKF estimated relative velocity [m/s].

Truth is computed directly from Gazebo link states, including rotation of both attachment offsets. It is not reconstructed from noisy angles or MAVROS navigation origins. All relative vectors use fixed world ENU axes, from the fairlead toward the UAV tether attachment. Relative velocity is the derivative of that vector in these fixed axes; it is not the reel payout rate or the UAV body-centre velocity.

`/gz/tether/ground_truth/relative_state` additionally provides `nav_msgs/msg/Odometry` with a simulation acquisition stamp. Its pose position and linear twist contain the same relative truth. Its virtual parent frame `tether_fairlead_world` is centred on the fairlead; virtual child `tether_uav_attachment_world` is centred on the UAV attachment. Both have world-aligned axes, so orientation is identity and angular twist is zero/unused. These are diagnostic frames; the plugin broadcasts no corresponding TF. The message is not absolute UAV odometry.

Vector3 and Float64 topics have no header; latest-sample overlays include asynchronous sampling effects. Use stamped truth and recorded simulation time for quantitative alignment, and include `/gz/tether/ekf/valid` when interpreting retained EKF plot values. Ground truth is diagnostic only: no truth subscription is added to the supervisor or estimator. It is published at the existing tether `publish_rate` and is available without the controller running.

Rebuild `TetherPlugin` and the ROS package, source the ROS install, then restart Gazebo and the bridge. The plugin library must be rebuilt even when the startup script can already find an older library:

```bash
cd ~/ardupilot-ros2-dev/ardupilot_ws/gz_ws/src/ardupilot_gazebo
CCACHE_DISABLE=1 cmake --build build --target TetherPlugin -j4
cd ~/ardupilot-ros2-dev/ros2_ws
colcon build --packages-select tethered_drone
source install/setup.bash
```

### Projected-bearing relative-state EKF

`filter_type: EKF` both enables the EKF and selects its output as controller feedback. `filter_type: RAW` skips EKF execution and its dedicated publishers. The selector and all `relative_ekf.*` settings are read-only after startup. Set them in `config/tethered_drone_params.yaml` or a custom YAML, then restart. The supplied YAML leaves station odometry empty and `controller.launch.py` defaults to `station_odometry_topic:=none`; both fixed and moving stations use tether feedback and station IMU heading. Keep world and MAVROS ENU axes aligned.

The header `include/tethered_drone/relative_state_ekf.hpp` owns one six-state vector `[rx, ry, rz, vx, vy, vz]` and full 6x6 covariance. Position points from the fairlead to the UAV tether attachment and velocity is its derivative, expressed along fixed world ENU axes. It propagates measured relative acceleration when a usable IMU input is available, and otherwise retains constant-relative-velocity prediction, using actual elapsed time and continuous white-acceleration process covariance. The configured spectral densities have units m²/s³. It converts raw azimuth/elevation to a unit direction and corrects range plus two direction-error components in a frozen tangent basis, solves the innovation system with LLT and applies Joseph covariance updates. A fresh measured relative attachment velocity is a separate linear observation. The core accepts a full velocity covariance; the node currently uses the configurable world-axis `velocity_std` diagonal as a conservative approximation, not automatic attitude/twist covariance propagation.

The IMU input is configured under `relative_ekf.imu` in `config/tethered_drone_params.yaml` and is enabled by default in EKF mode. Set `enabled: false` and restart to recover the previous prediction. RAW mode does not run the IMU adapter. An empty `topic` selects `<mavros_namespace>/imu/data_raw`; this topic supplies body-frame specific force and gyro data. UAV odometry supplies world-ENU attitude, associated using acquisition timestamps. `body_frame` defaults to `base_link` and must match both the IMU header and odometry child frame. The raw Gazebo `/gz/imu` sensor has a 180-degree mounting rotation and is **not** a drop-in replacement for this MAVROS FLU body-frame input.

`ImuAcceleration` in `include/tethered_drone/imu_acceleration.hpp` removes the configured body-frame accelerometer `bias`, rotates into world ENU and adds `[0, 0, -gravity]`. It also adds `R * (angular_acceleration.cross(d) + angular_velocity.cross(angular_velocity.cross(d)))` for the IMU-to-attachment offset `d`. The supplied offset is `[-0.08, 0, -0.06]` m, assuming the IMU lies at the modeled body origin. Angular acceleration comes from filtered differences of successive gyro samples; `angular_acceleration_tau` is 0.05 s. The first sample and the first sample after a gap use zero angular acceleration. Bias is calibrated configuration, not an estimated state.

**Station/fairlead acceleration is assumed zero in this first implementation**, including when the station odometry topic is configured. Thus the prepared UAV attachment acceleration is used directly as relative acceleration. The future station-acceleration fusion path must supply gravity-compensated world fairlead acceleration, including its mounting/attachment correction, to subtract before prediction. Accelerating and turning cars violate the present zero-station-acceleration approximation; the optional odometry velocity observation is disabled by default. The new station sensor is not yet used to subtract acceleration in prediction.

The six-state prediction is `x_next = F*x + G*a`, where `F = [[I, dt*I], [0, I]]` and `G = [[0.5*dt*dt*I], [dt*I]]`. Tether and velocity correction formulas, their H/R structures and sensor-noise settings remain unchanged. IMU white-noise density contributes to Q through `D = diag(acceleration_spectral_density) + R_body_to_world * diag(imu.noise_density^2) * R_body_to_world.transpose()`, then `Q = [[dt^3/3*D, dt^2/2*D], [dt^2/2*D, dt*D]]`. `imu.noise_density` is a continuous amplitude density in m/s²/sqrt(Hz); its square has units m²/s³. This is a continuous-white-noise model, **not** the held-sample covariance formula `G*Sigma_sample*G.transpose()`. The ROS IMU covariance availability flags are checked, but their per-sample covariance values are not interpreted as spectral densities. The supplied IMU amplitude densities are `[0.02, 0.02, 0.02]`; residual model spectral densities are `[0.1, 0.1, 0.05]`. These are effective simulation settings, not a hardware IMU noise calibration. They affect covariance, not the values published on `/gz/tether/ekf/imu_acceleration`. Existing model spectral density represents remaining uncertainty; do not independently count the same IMU noise twice. Attitude uncertainty, gyro differentiation error, persistent bias uncertainty and correlations with the ArduPilot-derived velocity are not explicitly estimated; residual model Q only approximates their effects.

Acceleration-noise tuning on 4 December 2026 used two isolated 90-second headless Gazebo/SITL flights: a stationary-car hover with altitude targets 10 → 6 → 10 m, followed by forward/reverse driving, turns and stops at 10 m. Shadow EKFs compared parameter sets on the same sensor streams; only the primary EKF commanded the aircraft. PID gains, tether/velocity measurement noise and IMU freshness settings were held unchanged. The moving run used `/car/ground_truth`, matching the current station input, and retained the zero-station-acceleration model. Over seconds 5–90, the selected settings gave approximately 0.150 m relative-position RMSE and 0.136 m/s relative-velocity RMSE; the low-density shadow (`imu.noise_density=[0.001,0.001,0.001]`, model density `[0.02,0.02,0.01]`) gave 0.232 m and 0.196 m/s. EKF and IMU availability were 100% in that moving evaluation window, and evaluated covariance matrices stayed positive definite. The first, five-filter comparison had about 86% IMU availability, so its errors also include fallback behavior. Truth was interpolated to ROS receipt times because estimate vectors have no acquisition stamps; shadow callback timing differs. These are comparative simulation results, not statistically independent trials or a guarantee for noisy station odometry, faster motion, or hardware. Noise tuning does not remove omitted station acceleration or stale-input problems.

`src/imu_prediction.cpp` buffers all received IMU samples between control ticks. It uses SLERP for valid bracketing attitudes, or a single nearby attitude within `max_attitude_skew` (0.1 s). Prediction is split at acquisition timestamps and at input expiration, including prediction of the temporary control-time copy. No input is applied before its timestamp. This integrates every received sample, but cannot recover IMU samples omitted by the MAVLink telemetry stream; the existing stream-request rate is unchanged. Bad samples with usable ordered timestamps terminate the preceding hold. Invalid/future/out-of-order timestamps are discarded, and the last usable input expires normally. Missing or expired inputs revert to the original prediction after `max_age` (0.15 s). Zero/future timestamps, non-finite data, unavailable acceleration/gyro fields, unexpected body frames and missing/invalid attitude associations produce throttled diagnostic warnings. Duplicate samples are not reintegrated, late samples do not replay already-processed history, and clock rewind clears IMU/attitude/input histories. Buffers have fixed bounds (4096 IMU/input samples, 512 attitudes). Existing headerless tether and velocity receipt-time association is retained, so this is not a full delayed-measurement replay estimator.

For PlotJuggler, `/gz/tether/ekf/imu_acceleration` is the prepared ENU attachment acceleration in m/s², also the assumed relative acceleration while station acceleration is zero. `/gz/tether/ekf/imu_valid` reports whether a fresh usable input exists at control time. It can be false while the EKF remains valid through its constant-velocity fallback. Both diagnostics are present in EKF mode; the vector is published only with a valid input. The existing relative-state outputs now include the acceleration-assisted prediction whenever input is usable. At rest, the prepared acceleration should be close to zero even with a tilted UAV. All IMU parameters are read-only after startup.

An 80-second isolated headless Gazebo/ArduPilot/MAVROS hover check held the car commands at zero. Over the evaluated 5–80 s window, both EKF and IMU-input validity were 100%; prepared mean ENU acceleration was approximately `[0.0019, 0.0016, -0.0005]` m/s². This checks live MAVROS frames, acquisition timestamps and gravity handling. It is not a comparison against the previous EKF, a moving-station acceleration validation, or a noise calibration. C++ and ROS tests additionally exercise the mathematical conversion and prediction/fallback paths.

Initialization converts the first coherent raw tether triple to Cartesian position, maps the same radial/tangent observation covariance to position with an added position floor, and optionally consumes a nearby velocity once as an uncertain prior. It never initializes to the requested target altitude. `tether_std` describes raw range/azimuth/elevation standard deviations in metres/radians/radians (currently 0.15, 0.08, 0.08); `velocity_std` uses m/s (0.8, 0.8, 0.2) for the optional, disabled-by-default velocity observation. The default 11.345 NIS gate is a starting three-residual 99% threshold, not a flight-tuned guarantee. Zero disables gating. Invalid inputs, geometry, outliers or numerical failures do not corrupt an accepted state.

The projected measurement uses `u = r / norm(r)` and a 2x3 orthonormal basis `B` perpendicular to the predicted direction. The innovation is `[range_measured - norm(r); B * (u_measured - u)]`, and its 3x6 Jacobian has position rows `[u.transpose(); B / norm(r)]` and zero velocity columns. Keep `B` fixed for one correction; it is recomputed at the next event. `max_bearing_innovation` (default 1.0471975511965976 rad, 60 degrees) rejects large direction disagreements before their projection can alias opposite directions.

The raw independent angular covariance is propagated through the angle-to-direction Jacobian and `B`. First-order propagation loses a tangent variance at a pole, so `pole_cos_threshold` (0.2) blends toward the conservative isotropic envelope `sigma_azimuth^2 + sigma_elevation^2` as the smaller of measured/predicted horizontal unit-direction magnitudes approaches zero. `bearing_noise_floor` (0.02 rad) adds explicit direction-model uncertainty in both tangent axes. This is a conservative approximation, not an exact converted Gaussian likelihood or a numerical epsilon. Calibration remains necessary. The raw Gaussian plugin can publish elevation just beyond +/-pi/2; finite samples are converted periodically instead of discarding half the overhead noise. Non-finite observations and range below `minimum_range` remain rejected. The obsolete `minimum_horizontal_range` parameter is removed.

The adapter in `src/relative_state_estimator.cpp` runs from the existing 100 ms control timer. It samples the latest inputs, requiring a new message in every tether channel before another tether correction and a new message from both moving-platform odometry streams before another velocity correction. Intermediate faster samples are deliberately decimated. Tether scalars lack acquisition stamps: association uses ROS simulation receipt times with `max_input_skew` (0.05 s), not claimed exact sensor synchronization. Velocity streams also use this receipt-time tolerance. Events are ordered by receipt time; late events are discarded without replay. A temporary copy predicts to control time, preserving stored filter history. Pause does not repeatedly fuse cached samples; clock rewind clears the state and consumed IDs for reinitialization. A stamped combined tether interface and delayed-update replay remain future work.

The EKF publishes `/gz/tether/ekf/relative_position` and `/gz/tether/relative_velocity_estimated`, and the selected-state topics above carry the same position/velocity. The estimator can coast for `max_measurement_age` (0.5 s) after an accepted tether sample. Missing/rejected tether data beyond that interval, invalid geometry or failed prediction makes `/gz/tether/ekf/valid` and `/gz/tether/relative_state_valid` false. The adapters clear cached selected state each tick, so a failed update cannot reuse a previously valid output indefinitely. Read retained plot values with validity flags.

For PlotJuggler, compare `/gz/tether/relative_position` (raw), `/gz/tether/relative_position_corrected` (selected feedback), and `/gz/tether/ekf/relative_position` (present in EKF mode). Include the validity flags and `/mavros/setpoint_raw/local` to see the applied velocity request.

Dedicated diagnostics are published on the controller timer while `filter_type=EKF`. Velocity innovation/NIS/status topics are inactive unless `odometry_velocity_enabled=true`; a retained or zero value is not evidence that a velocity correction occurred:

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

The retained tests are `test_relative_state_ekf.cpp` and `test_relative_state_estimator.py`. Acceleration regressions cover gravity compensation when level/tilted, body-to-world noise rotation, attachment rotational acceleration, input integration/covariance and interval splitting, invalid inputs, and a ROS IMU pulse while position/velocity corrections pause. Core regressions cover the frozen-basis Jacobian, covariance geometry, process covariance, velocity coupling, noisy replay, pole crossings and overhead uncertainty. The ROS integration tests exercise RAW and EKF selection, actual PID velocity requests from selected feedback, rejection of removed filter names, EKF outlier/coasting behavior, stale-input stopping, clock rewind and overhead recovery without a flight controller. Other car/yaw/winch test programs and the tuning executable are removed.

```bash
colcon test --packages-select tethered_drone --event-handlers console_direct+
colcon test-result --verbose
```

Historical headless Gazebo/SITL results elsewhere in this guide used intelligent EMA feedback. They do not validate EKF-based closed-loop control. Revalidate controller gains and tracking with RAW/EKF before relying on comparable flight performance.

### Headless EKF noise tuning (3 December 2026)

The selected starting configuration is:

```yaml
relative_ekf:
  acceleration_spectral_density: [0.5, 0.5, 0.25] # m²/s³
  tether_std: [0.15, 0.08, 0.08]                  # m, rad, rad
  velocity_std: [0.8, 0.8, 0.2]                  # m/s
  max_input_skew: 0.05                          # s
  max_measurement_age: 0.5                      # s
```

Five completed headless Gazebo/ArduCopter/MAVROS runs each recorded an **80-second** flight window (400 seconds total). Metrics exclude the first five seconds of each window, leaving 75 seconds per case. The target was `(0,0,10)` m relative to the fairlead. The repeatable sequence was 12 s hover, 12 s forward at 0.6 m/s, 12 s forward with +0.15 rad/s turning, 8 s stopped, 12 s reverse at -0.6 m/s, 12 s forward with -0.15 rad/s turning, and 12 s settling. Camera rendering was disabled only in temporary test overlays; physical models, forces, controller algorithms and PID gains were unchanged. Each run used an isolated Gazebo partition, ROS domain, SITL directory and ports.

First, a stationary 500-sample sensor check measured standard deviations of **0.1495 m**, **0.0797 rad**, and **0.0782 rad** for requested values 0.15/0.08/0.08. Other measurement noise still uses the legacy `std_noise`; it was not silently changed. The moving station used the normal noisy `/car/state`, not clean car truth. The EKF measurement settings were matched to the injected raw noise before process/velocity tuning.

Non-actuating copies of the existing supervisor compared candidate settings on a shared sensor stream with independent ROS receipt/timer scheduling. A low-process-noise candidate `[0.1,0.1,0.1]` lost tracking during takeoff, and `[0.15,0.15,0.15]` velocity standard deviations were too confident. Increasing horizontal velocity uncertainty reduced the influence of noisy, correlated and sometimes biased car/MAVROS-derived relative velocity. This is effective modelling uncertainty, not a claim that the underlying velocity sensor white noise is exactly 0.8 m/s.

A lower-process-noise candidate looked good as an observer (0.190 m position RMS), but its independent controlling run reached 0.581 m. The selected `[0.5,0.5,0.25]` process density with `[0.8,0.8,0.2]` velocity standard deviations was more robust. In its 20-Hz telemetry run it achieved **0.181 m** 3D position-estimation RMS and 100% EKF availability; a baseline observer on the same stream had **0.356 m** RMS. Baseline observer scheduling is not perfectly sample-identical, and separate controlling runs follow different noisy trajectories, so these numbers are not a controlled statistical significance claim.

The final compatibility run used the **stock MAVROS APM plugin list and default 10-Hz telemetry request**, with the selected candidate driving the actual controller for 80 seconds. It had:

- 100% EKF availability over the 75-second metric window.
- 3D position-estimation RMS **0.354 m**, versus **0.830 m** for raw tether reconstruction; XYZ RMS was `[0.275,0.217,0.052]` m.
- 3D velocity-estimation RMS **0.602 m/s**; this remains a limitation at the lower telemetry rate.
- Position marginal +/-2-sigma coverage of **97.1%, 99.2%, 99.2%** in XYZ. These bounds were conservative in this run.
- Mean six-state NEES **3.01**, with all checked output covariances positive definite.
- Physical position tracking to the moving target of **0.780 m** 3D RMS. This differs from estimation accuracy and still includes motion transients.

Late in the 10-Hz run, measured velocity-pair receipt skews were around 60–100 ms, exceeding the existing 50-ms gate. The logs show skipped velocity corrections, and the covariance plot shows uncertainty increasing accordingly. A 120-ms skew setting was explored but its recording was interrupted before a full window; it is **not selected**. The validated 50-ms limit is retained. Proper acquisition-time alignment and bias modelling remain future improvements rather than hidden algorithm changes in this tuning.

The small [machine-readable results](../docs/tether-ekf-tuning-2026-12-03.json) retain the candidate metrics, settings, profile and limitations. Full raw experiment logs are external working artifacts. Metrics linearly interpolate Gazebo attachment truth to ROS receipt times; the estimator's headerless Vector3 outputs do not permit exact acquisition-time alignment.

![Final headless EKF position and uncertainty](../docs/images/tether-ekf-tuning-position.png)

#### Reading the covariance propagation

The state is $x=[r_x,r_y,r_z,v_x,v_y,v_z]^T$. Its 6x6 covariance is an uncertainty model:

$$
P=E[(x-\hat x)(x-\hat x)^T]
 =\begin{bmatrix}P_{rr}&P_{rv}\\P_{vr}&P_{vv}\end{bmatrix}.
$$

`P_rr` contains position variances/covariances [m²]; `P_vv` contains velocity variances/covariances [m²/s²]; `P_rv` and `P_vr` contain position/velocity cross-covariance [m²/s]. A marginal position standard deviation is `sqrt(P(i,i))`, not `P(i,i)`. For example, 0.09 m² means 0.30 m standard deviation. Positive `P(rx,vx)` means the model associates positive X position error with positive X velocity error; it does not mean either state value must be positive.

Between observations, the constant-relative-velocity model propagates uncertainty:

$$
F=\begin{bmatrix}I&\Delta t I\\0&I\end{bmatrix},\qquad
P^-=F P^+ F^T+Q,
$$

$$
Q=\begin{bmatrix}\frac{\Delta t^3}{3}Q_a&\frac{\Delta t^2}{2}Q_a\\
\frac{\Delta t^2}{2}Q_a&\Delta t Q_a\end{bmatrix},\qquad
Q_a=\operatorname{diag}(0.5,0.5,0.25).
$$

Here `Delta t` is actual elapsed simulation time, `I` is 3x3 identity, `0` a 3x3 zero block, and `Q_a` is continuous white-acceleration spectral density [m²/s³], not a position standard deviation. Superscript `-` denotes the prediction before correction; `+` denotes the corrected state. At `dt=0.1 s`, the X/Y process contributions are `Q_rr=0.0001667 m²`, `Q_rv=0.0025 m²/s`, and `Q_vv=0.05 m²/s²`; Z receives half these values. Uncertain velocity therefore increases position uncertainty through `F`, while `Q` adds uncertainty for unexpected acceleration. Individual covariance entries need not all increase monotonically.

For an observation `z` with model `h(x)`, Jacobian `H`, and measurement covariance `R`:

$$
\nu=z-h(\hat x^-),\quad S=HP^-H^T+R,\quad
K=P^-H^T S^{-1},\quad \hat x^+=\hat x^-+K\nu,
$$

$$
P^+=(I_6-KH)P^-(I_6-KH)^T+KRK^T.
$$

`nu` is the innovation, `S` its expected covariance, `K` the gain, and `I_6` the 6x6 identity. The code solves the innovation system rather than explicitly inverting `S` and uses the Joseph covariance update above. Smaller measurement uncertainty generally gives that observation more influence. Cross-covariance lets a velocity observation also correct position. These standard prediction/update equations are developed in [Särkkä and Svensson, Bayesian Filtering and Smoothing](https://users.aalto.fi/~ssarkka/pub/bfs_book_2023_online.pdf).

The raw tether measurement covariance starts as `diag(0.15²,0.08²,0.08²)` for range [m] and the two angles [rad]. The code transforms the angular part into the two projected unit-bearing residuals with the direction Jacobian and tangent basis `B`; it does not insert angular variances as Cartesian position variances. At exact overhead, the conservative angular envelope plus noise floor gives tangent variances `0.08²+0.08²+0.02²=0.0132` each. At 10 m, this corresponds approximately to 1.15 m sideways measurement standard deviation per tangent axis before fusion. The velocity observation covariance is `diag(0.8²,0.8²,0.2²)` [m²/s²].

The published covariance is row-major in `/gz/tether/ekf/covariance`, ordered `[rx,ry,rz,vx,vy,vz]` on both axes. It is the output prediction at control time, not a recording of every internal prior/posterior. Plot `sqrt(P(0,0))`, `sqrt(P(1,1))`, `sqrt(P(2,2))` for position uncertainty, and indices 3–5 for velocity uncertainty. Normalized cross-correlation is `P(i,j)/sqrt(P(i,i)*P(j,j))`. Growing bounds during missing/rejected observations are expected; persistently tiny bounds with large truth error indicate overconfidence.

For a calibrated Gaussian model, +/-2 sigma gives approximately 95% marginal coverage for **one component**. A joint 95% 3D position ellipsoid instead satisfies `(r-r_hat)^T P_rr^-1 (r-r_hat) <= 7.815`; its semi-axes are `sqrt(7.815*lambda_i)`, where `lambda_i` are eigenvalues of `P_rr`, along that block’s eigenvectors. See the [NIST chi-square critical values](https://www.itl.nist.gov/div898/handbook/eda/section3/eda3674.htm). The analogous velocity ellipsoid uses `P_vv`.

`NIS = nu^T S^-1 nu` measures innovation size relative to predicted uncertainty; the three-residual gate remains 11.345. `NEES = error^T P^-1 error` uses full state ground truth and has ideal mean six under a correctly calibrated six-state Gaussian model. Neither is a per-sample target. Correlated observations, timing approximations, bias, rejection and the conservative overhead covariance mean these experiments do not establish global statistical calibration. Covariance describes the estimator's belief, not guaranteed physical error bounds.

![Final headless covariance evolution](../docs/images/tether-ekf-tuning-covariance.png)

### Position controller and target altitude

RAW reconstructs the aircraft attachment position relative to the fairlead from endpoint range, azimuth and elevation. EKF supplies its Cartesian position state instead. Angles are in radians and both feedback paths use Gazebo world ENU axes.

```text
position_raw = range × [cos(elevation)*cos(azimuth),
                        cos(elevation)*sin(azimuth), sin(elevation)]
position_corrected = position_raw if filter_type == RAW else ekf.position

error_i = target_i − position_corrected_i
I_i = clamp(I_i + ki_i × error_i × dt, −integral_limit_i, integral_limit_i)
D_i = low_pass(−(position_corrected_i − previous_position_i) / dt)
v_i = clamp(kp_i × error_i + I_i + kd_i × D_i, min_velocity_i, max_velocity_i)
```

The target is `(0.0, 0.0, target_altitude_z)` metres relative to the fairlead; X and Y are hardcoded in `follow_station_at()`. Three independent position PID loops produce world ENU velocity commands. With `station_velocity_feedforward=true`, the controller adds the station attachment velocity and subtracts the aircraft attachment's rotational velocity to command the aircraft body centre. Feed-forward participates in the aircraft's own velocity saturation and anti-windup. ArduPilot's inner velocity and attitude controllers track these commands in GUIDED mode. The X target has been restored to zero; the projected EKF measurement model supports overhead estimation and supplies feedback when `filter_type=EKF`.

Velocity setpoints use an outer heading-to-yaw-rate controller from
`include/tethered_drone/yaw_controller.hpp`. The reference is the station IMU
heading and feedback is the MAVROS aircraft odometry heading. Both quaternions
must be finite and nonzero; they are normalized before extracting yaw. Aircraft
odometry must be received within 0.5 s; station IMU acquisition and receipt ages
must satisfy `station_imu.max_age`. Station and MAVROS ENU references must be aligned.

```text
heading_error = wrap_to_pi(station_yaw - quad_yaw)
P = yaw.kp * heading_error
I_candidate = clamp(I + yaw.ki * heading_error * dt, +/- yaw.integral_limit)
D = yaw.kd * low_pass(station_yaw_rate - wrap_to_pi(quad_yaw - previous_quad_yaw) / dt)
FF = station_yaw_rate + yaw.acceleration_feedforward * low_pass(d(station_yaw_rate)/dt)
yaw_rate_cmd = clamp(FF + P + I + D, +/- yaw.max_rate)
```

This is a full PID outer loop with conditional-integration anti-windup; ArduPilot closes the inner
rate/attitude control. P and I use the shortest heading error across +/-pi. D
uses measured station IMU rate minus the wrapped aircraft heading rate, so following a
turn does not itself create derivative drag. The angle boundary does not create
a 2*pi spike, and a reference-angle step does not kick D. Its filter
uses `alpha_D = dt / (yaw.derivative_tau + dt)`. The optional feed-forward uses
measured station IMU body angular Z as a planar approximation of heading rate. A nonfinite
station rate disables yaw when rate feed-forward is enabled. Filtered measured
station angular acceleration is also fed forward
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
For disabled yaw control or missing/stale/invalid heading data,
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
SITL turning tests on 30 November 2026. The standalone tuning executable has been
removed. Those historical conditions and measured limits are recorded below;
the new RAW/EKF feedback paths need separate flight-level tuning validation.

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

Tune each axis under `pid.x`, `pid.y`, and `pid.z` in `src/tethered_drone/config/tethered_drone_params.yaml`. Each has `kp` [s⁻¹], `ki` [s⁻²], `kd` [dimensionless], `min_velocity` and `max_velocity` [m/s], `integral_limit` [m/s], and `derivative_tau` [s]. The current YAML gains `(kp, ki, kd)` are X `(0.6, 0.001, 0.15)`, Y `(0.6, 0.001, 0.15)`, and Z `(0.7, 0.02, 0.15)`. The integral gains were retuned with noisy car velocity and dead reckoning; the historical headless results below predate this retuning. X/Y velocity limits are ±5 m/s; Z is −5 to +5 m/s. The X/Y integral contributions are limited to ±0.4 m/s and Z to ±0.1 m/s. Derivative time constants are 0.25 s for X/Y and 0.2 s for Z. These are starting values for this simulation, and require retuning if the aircraft, tether, filtering, or update rate changes.

The derivative uses measured position to avoid a derivative kick on a target step. It is smoothed with `alpha_D = dt / (derivative_tau + dt)`. Integration freezes when it would push an output further into saturation, and can unwind when the error reverses. Setting `ki` or `kd` to zero disables that contribution. Limits apply independently per axis, so the combined horizontal speed can reach √2 times the axis limit.

PID timing uses elapsed ROS time, which follows Gazebo with `use_sim_time=true`. A paused clock does not integrate. A backward clock jump or a gap over 0.5 s resets the PID history. The integral and derivative history also reset during takeoff, while disconnected/disarmed/outside GUIDED, or when required measurements are unavailable or stale. Missing telemetry causes a zero-velocity request when GUIDED and armed. The EKF prediction also uses elapsed simulation time, with its own sensor-event history.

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
historical intelligent-EMA configuration, prediction-off, damping and filter candidates, and the final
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

That historical YAML used gentler XY gains, stronger position smoothing with a
matching velocity lead, future-velocity preview instead of position-lead bias,
and measured yaw-rate-error damping plus angular-acceleration feed-forward.
Settling is improved, but **zero overshoot or zero oscillation is not claimed**:
residual noise-driven motion and transient error remain. A queued 2 m/s
stress/direct-reversal test was cancelled when the tuning session was wrapped up;
that speed regime remains unvalidated. The historical checks below describe the
earlier configuration, not the current tuning.

### Initial PID tuning checks

Historical intelligent-EMA validation (that filter is now removed): the initial gains were exercised in three isolated headless Gazebo Harmonic / ArduPilot SITL runs of `quad_x_tether_car`, using the configured tether noise and INTELLIGENT_EMA alpha 0.075 with lag 1.2 s. Temporary test copies disabled camera rendering while retaining aircraft, car, and tether physics. The final run added a diagnostic Gazebo odometry publisher and calculated ground-truth attachment separation using the aircraft offset `(-0.08, 0, -0.06)` and car fairlead offset `(0, 0, 1.82)`, rotated into world axes.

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

A state-topic publisher confirms that the ROS interface is present. Its `connected` field confirms the MAVLink heartbeat connection. The supervisor also requires fresh tether length and valid selected relative position before attempting mode or arming requests. Arming can still be rejected while the estimator and sensors initialize. Read `/mavros/statustext/recv` for the FCU reason. During the isolated startup check, `Arm: Accels inconsistent` cleared after settling and a subsequent request succeeded.

### Optional legacy car state prediction and aircraft preview (disabled by default)

`include/tethered_drone/car_state_predictor.hpp` retains the optional car subscriptions: a nonempty `station_odometry_topic` (`Odometry`) and `car_prediction.command_topic` (normally `/car/cmd_vel`, `Twist`). The default empty state topic creates neither subscription. Explicitly enabling the legacy path also requires `car_prediction.enabled=true`; translational feed-forward and odometry velocity fusion have separate switches. This legacy path does not supply the yaw controller: station IMU heading is used in all cases.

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
by RAW velocity feedback or the EKF observation, the altitude target, or the station IMU heading used by yaw-rate control.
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
ros2 launch tethered_drone controller.launch.py station_odometry_topic:=none car_winch_params_file:=none
```

To run only the aircraft controller with the passive brake, pass `winch_enabled:=false`. A custom YAML is selected with `params_file:=/absolute/path/to/params.yaml`. Launch arguments override `winch.enabled` and `station_odometry_topic` in that file. For a moving station, `tethered_car_winch_params.yaml` is loaded after the main YAML and sets reel command limits to −5/+5 m/s. Edit that file to tune car reel speeds, or pass `car_winch_params_file:=none` to keep the speed settings from your main YAML. The car overrides are independent of odometry; pass `car_winch_params_file:=none` for a fixed station to retain −2/+2 m/s. Direct execution without YAML defaults to winch disabled, fixed station, and RAW position filtering.

The aircraft feedback/diagnostic loop runs at 10 Hz for either RAW or EKF. The winch loop runs separately at 50 Hz and uses a low-delay tension filter. Both tether worlds now publish at 50 Hz. In active mode the plugin uses motor torque to track cable speed, not the legacy ideal velocity command. Commands expire after 0.5 simulation seconds and return to the passive brake. Clock pauses do not consume that lease.

```text
radial_rate = unit(relative_position) dot relative_attachment_velocity
rate_cmd = radial_rate_filtered + winch.kp * (tension_filtered - tension_reference) + I
```

Positive rate means payout. The integral uses simulation time and is limited by `winch.integral_limit`. Integration freezes when it would deepen rate saturation or an observed motor tracking shortfall under torque saturation. Invalid/stale inputs, disarmed/non-GUIDED state, and clock discontinuities reset and release only the winch loop. The active loop uses raw tension through its own time-constant filter; `/gz/tether/winch/tension_filtered` exposes its filtered tension.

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

Car odometry topics remain available for plotting. To inspect them, or explicitly select an optional legacy car input:

```bash
# Optional legacy odometry subscription; not used by default.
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

Position PID gains and per-axis velocity limits are configurable in YAML and at runtime. Current defaults use tether-relative position error only, with no station odometry, translational feed-forward or motion preview. The retained legacy command-driven bicycle preview can add an optional short-horizon XY lead; it is not a Kalman state estimator. Its target altitude is relative to the fairlead, and its takeoff service requests 10 m above home through the length-based gate described above. Tether sample availability, finite range/angle checks, and sample-age rejection are implemented. Service-response sequencing and a flight-state machine remain further development steps. The winch has independent tension control. There is no speed-feasibility guard between aircraft and winch: faster aircraft motion is allowed to produce reel saturation, slack, or increased tension. Anti-windup bounds integrals; it does not make an infeasible motion feasible. Cable mass, physical sag, and cable-shape-aware estimation remain future work.

## Connect MAVROS to a physical flight controller

Run only the MAVROS launch, use wall time, and point `fcu_url` at the controller. Substitute the actual serial device and configured baud rate.

```bash
ros2 launch tethered_drone sim_apm_udp.launch.py \
  fcu_url:=serial:///dev/ttyACM0:115200 use_sim_time:=false bridge_clock:=false
```

The same launch accepts a MAVLink UDP endpoint. The default simulation listener is `udp://127.0.0.1:14560@`. Use `namespace`, `tgt_system`, and `tgt_component` for independently configured vehicles.
