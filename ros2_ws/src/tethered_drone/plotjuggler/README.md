# Nine-state EKF overview

Start the simulation and controller normally. `controller.launch.py` starts the
simulation comparison node by default; `filter_diagnostics:=false` disables it.
It does not provide feedback to the controller or alter the EKF.

After building and sourcing the workspace:

```bash
ros2 run plotjuggler plotjuggler --layout "$(ros2 pkg prefix tethered_drone)/share/tethered_drone/plotjuggler/ekf_overview.xml" --buffer_size 300
```

Start **ROS2 Topic Subscriber** streaming and accept the preselected topics. Use
the same `ROS_DOMAIN_ID` as the simulation. The layout enables covariance arrays
up to 100 elements, covering the full 81-element matrix. The XML contains only
this project's topics, without machine-specific paths or unrelated recordings.

## Reading the tabs

1. **State tracking:** columns X/Y/Z; rows position/velocity/acceleration. Aligned
   EKF estimate, simulation truth and marginal ±2σ bounds.
2. **Errors and uncertainty:** estimate minus truth against ±2σ about zero.
3. **Normalized errors:** error divided by σ; a calibrated Gaussian marginal
   should fall between −2 and +2 about 95% of the time, over a suitable ensemble.
4. **NIS and status:** tether, velocity and acceleration corrections side by side.
   The plot title names the default 11.345 gate; update it if you change the gate.
   Status: 0 uninitialized, 1 initialized, 2 accepted, 3 invalid input,
   4 invalid geometry, 5 outlier, 6 numerical failure. NIS/status are the last
   correction diagnostics, repeated at output cadence, not independent samples.
5. **Innovations:** range and two unit-bearing tangent components, then XYZ
   velocity and acceleration residuals. Bearing components are dimensionless,
   not azimuth/elevation errors.
6. **Native measurements:** raw tether position, native EKF/truth velocity, and
   prepared relative IMU acceleration. Raw IMU observations are shown even when
   the EKF rejects them. Use tab 1, rather than this tab, to judge acceleration lag.
7–8. **Covariance:** nine marginal variances and corresponding within-axis
   position/velocity/acceleration cross-covariances. These blocks have different units.
9. **IMU inputs:** UAV/station specific force and gyro data in their respective
   sensor axes, plus acceleration σ. Specific force includes gravity effects;
   these raw sensor signals are not endpoint-relative world acceleration.
10. **Health/control:** EKF/comparison validity, reference age, car commands,
    UAV velocity commands, tether tension and reel rate.
11. **Trajectories:** relative XY and YZ, comparing like frames and endpoints.

## What the simulation reference means

`ekf_diagnostics.py` subscribes to `/gz/tether/ground_truth/relative_state`.
The plugin evaluates velocity at the actual attachment and fairlead, including
rotational motion. The node fits a quadratic to five velocity samples using their
acquisition times and differentiates it at the centre sample:

`a_relative = d(v_attachment − v_fairlead)/dt`.

At 50 Hz the default five-sample window spans 80 ms and introduces about 40 ms of
availability delay. This is a numerical acceleration reference, not a direct
Gazebo acceleration sensor; very fast dynamics depend on the derivative window.
`derivative_window_samples` is an odd startup parameter (3–51).

The reference is published as `Vector3Stamped` on
`/gz/tether/ground_truth/relative_acceleration`, with the **centre** timestamp.
For tabs 1–3, the node interpolates the EKF state and covariance diagonal back to
that same timestamp and publishes stamped vectors under
`/gz/tether/analysis/{position,velocity,acceleration}/`:
`truth`, `estimate`, `error`, `lower`, `upper`, `minus_two_sigma`,
`plus_two_sigma`, `normalized_error`.

The existing EKF state/P topics are unstamped, so their ROS receipt times only
approximate output time. No extrapolation is allowed; brackets over 0.1 s are
rejected. Simulation rewinds clear history. Missing/invalid inputs stop comparison
curves and set `/gz/tether/analysis/valid` false. Old PlotJuggler values remain
visible: always consult validity. All values use world ENU endpoint-relative axes.

The layout uses **receipt time** for every series, avoiding a mixture of simulation
header time and wall time for unstamped topics. Aligned comparison curves are
emitted together for the same historical sample; their displayed time therefore
includes the common derivative delay. Native acceleration truth in tab 6 arrives
about 40 ms later than native estimates. Do not interpret that offset as EKF lag.
Keep header timestamps if analysing bags offline. `analysis/sample_age` reports
reference availability delay in simulation seconds.

The prepared observation is published separately on
`/gz/tether/ekf/acceleration_measurement` (`Vector3Stamped`, measurement timestamp).
Native acceleration σ and bounds are `/gz/tether/ekf/acceleration_std` and
`/gz/tether/ekf/envelope/acceleration_{lower,upper}`.
