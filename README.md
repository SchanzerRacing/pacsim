![Project logo](doc/logo_full.png)
# PacSim
PacSim (Planning and Controls Simuluator) is a simulator for Formula Student Driverless competitions originally developed at [Elbflorace](https://elbflorace.de/).

Example of a pipeline running in PacSim with visualizations in Foxglove:

![Demo gif](doc/demo.gif)

# Features
* Closed loop simulation of the autonomous system.
  * Simulation of vehicle dynamics
  * Simulation of all the relevant sensors (except for raw perception data) for autonomous operation. All sensors simulated are specified by at least their rate, dead time (delay), noise and some sensor-specific additional attributes.
    * IMU, wheel speeds, wheel motor torques, steering angle, GNSS
    * Mock model of the detected cones by the perception system
  * Competition logic
    * Track lap times, evaluate penalties and detect DNF
    * Create report at the end of the run
  * Configurable grip map (different friction coefficients for track segments)
* Additional scripts and tools
  * Track editor (track_editor directory)
  * Converter from [FSSIM](https://github.com/AMZ-Driverless/fssim) sdf to our track format.

# Prerequisites
PacSim requires ROS 2, a C++17 compiler and CMake 3.14 or newer. From a
workspace containing this package under `src/`, source ROS 2 and install the
dependencies declared in `package.xml`, including `generate_parameter_library`.

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select pacsim
source install/setup.bash
colcon test --packages-select pacsim --return-code-on-test-failure
colcon test-result --verbose
```

# How to get started

Run `ros2 launch pacsim example.launch.py` and see the [interface guide](doc/getting_started.md)
for vehicle inputs. Set `PACSIM_REPORT_DIR` before launching to override the
example's default report directory (`/tmp`).

The simulator advances one millisecond per wall timer callback. At a
`realtime_ratio` of 1.0 it targets 1 kHz. Missed timer periods slow the
simulation without changing the integration step. Clock trigger services
pause at the first step boundary at or after the requested time. A finish
request can complete a paused run.

Startup parameters are read-only and defined in
[`src/pacsim_node_params.yaml`](src/pacsim_node_params.yaml). The sensor
noise streams use `random_seed` (default 0), which is recorded in the YAML report.

# Contributing
Contributions in any form (reports, feedback, requests, submissions) are welcome. Preferably create an Issue or Pull request for that.

The project also has a [discord server](https://discord.gg/Ay3XzB5p33).

# Known issues
* In Foxglove Studio (in contrast to RViz) the mesh of the car is displayed incorrectly using default settings. To fix this go to the left sidebar of the 3d panel -> Scene -> Mesh up axis and select Z-up. Restart to apply the change.
* Currently the track editor can't handle the skidpad and acceleration tracks (lanesFirstWithLastConnected = False) properly.
* Currently there exists no editor and visualization for the grip map.

# Acknowledgements
The initial version was developed at Elbflorace by:
* Alexander Phieler (Main development)
* Niklas Leukroth (Track and Config file parser)
* Sergio Antuna (Artwork)
* Tim Hanel (3d car model integration)
