# ArduPilot SITL and Gazebo

This workspace runs ArduCopter SITL with Gazebo Harmonic. It contains the Quad X aircraft, fixed and car-mounted winch stations, a compliant tether model, and the original Iris world.

The winch supports passive take-up/braking or ROS-controlled payout and retraction. Tether telemetry includes range, bearing, tension and reel motion, with separate ground-truth topics for estimator comparisons.

## Setup and launch

Initialize submodules and install the [ArduPilot/Gazebo prerequisites](https://ardupilot.org/dev/docs/sitl-with-gazebo.html). The startup script builds missing firmware and plugin build directories on first use.

From the repository root:

```bash
./ardupilot_ws/start_copter_sim.sh gui quad_x_tether_car
# Alternatives: quad_x_tether, quad_x, iris. Use headless instead of gui if needed.
```

For Gazebo, SITL, MAVROS and the ROS bridge together, use the [ROS combined launch](../ros2_ws/README.md#run-the-simulation).

Rebuild after changing plugin C++ code:

```bash
cmake -S ardupilot_ws/gz_ws/src/ardupilot_gazebo \
      -B ardupilot_ws/gz_ws/src/ardupilot_gazebo/build
cmake --build ardupilot_ws/gz_ws/src/ardupilot_gazebo/build -j4
```

Restart Gazebo after editing SDF models or worlds. SDF-only changes do not require a plugin rebuild.

## Moving-station workflow

The Prius carries a fixed winch base and a rotating drum. ROS keyboard commands drive the car while the aircraft follows the fairlead and the winch regulates tension.

**Current demonstrations explicitly use `/car/ground_truth` for car state and heading.** Noisy odometry and integrated `/car/state` remain available for future estimation work; they are not the heading source in the documented demo.

Optional tools include `start_mavproxy.sh` and `copter_files/scripts/circle_demo.lua`. Model and actuator details remain in the [tether guide](gz_ws/src/ardupilot_gazebo/docs/quad_x_tether.md), [mobile guide](gz_ws/src/ardupilot_gazebo/docs/quad_x_tether_car.md), and [active-winch guide](gz_ws/src/ardupilot_gazebo/docs/active_winch.md).
