# Intelligent Transportation System — Autonomous Truck Simulation

A highway autonomous truck simulation built with Python, C++, ROS 2, and CARLA.

The project implements basic modules for highway traffic, lane-change decisions, route/waypoint planning, and vehicle speed and steering control. It includes both ROS 2 packages (with a CARLA bridge) and a standalone Python mode so the simulation can be tested without running CARLA.

![Highway simulation](assets/highway_simulation.gif)

## Main parts

- **Traffic simulation (`Python`)**: simulates surrounding vehicles on a 3-lane highway using a simple car-following model (IDM).
- **Lane-change decision (`Python`)**: checks front and rear safety gaps before overtaking slower vehicles or moving back to the right lane.
- **Route planner (`C++` ROS 2 node)**: generates smooth lane-change waypoints and adjusts target speed when approaching slower traffic.
- **Vehicle controller (`Python`)**: uses a PID controller for throttle/brake and Pure Pursuit for steering.
- **CARLA bridge (`Python` + `ROS 2`)**: connects to a local CARLA server to spawn a truck, publish `/truck/state`, and apply `/truck/control`.
- **Standalone simulation (`Python`)**: runs the same core logic locally, saves CSV logs, and generates plots.

## Structure

- `ros2_ws/src/its_interfaces/` - custom ROS 2 messages (`TruckState`, `TrafficArray`, `LaneDecision`, `PlannedRoute`, `ControlCommand`)
- `ros2_ws/src/its_route_planner/` - C++17 ROS 2 node for route and waypoint planning
- `ros2_ws/src/its_truck_sim/` - Python core modules, ROS 2 nodes, launch file, and CARLA bridge
- `simulation/run_simulation.py` - runs the standalone simulation and exports telemetry CSV files
- `simulation/analyze_results.py` - creates the telemetry charts and highway GIF
- `tests/test_simulation.py` - basic unit and simulation tests
- `assets/` - generated plots and animation

## How to run

### Standalone (Python only)

```bash
pip install -r requirements.txt
python -m unittest discover -s tests -v
python simulation/run_simulation.py
python simulation/analyze_results.py
```

### ROS 2 + CARLA (Ubuntu with ROS 2 Humble / Jazzy)

Build the ROS 2 workspace:

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Start CARLA, then launch the nodes:

```bash
ros2 launch its_truck_sim truck_sim.launch.py use_carla:=true
```

## Example results

Comparing a simple keep-lane baseline against the lane-change planner over a 55 s highway run:

| Metric | Keep-lane baseline | With lane changes |
| --- | --- | --- |
| Distance (m) | 835.1 | 1135.2 |
| Avg speed (km/h) | 54.72 | 74.38 |
| Lane changes | 0 | 2 |
| Min front gap (m) | 18.08 | 17.99 |
| Collisions | 0 | 0 |
| Est. fuel (L/100km) | 24.12 | 41.90 |

![Telemetry overview](assets/telemetry_overview.png)

![Baseline vs autonomous planner](assets/scenario_comparison.png)

## Note

This project is only for simulation and learning purposes. Released under the [MIT License](LICENSE).
