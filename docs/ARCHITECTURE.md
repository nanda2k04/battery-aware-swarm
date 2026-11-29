# Architecture

The integrated system: Hari's warehouse fleet (`main`) as the base, with the conformal risk gate,
drain stress tests, engineering pieces and a real-robot Gazebo stack added on top.

## Layers

```
 Fleet (one per site)        allocator_node  +  dashboard_node                 (battery_swarm)
                                   │  ROS 2 topics: /robot_states, /task_assignment, ...
 Robot agent (one per robot) robot_node: core/robot_model.py (decisions)    (battery_swarm)
                              backend = kinematic   built-in simulation (18 robots, fast)
                                      | nav2        real robot, or Gazebo standing in for one
                                   │  standard ROS 2 interfaces only
 Robot platform              Nav2 + AMCL + EKF + ros2_control + BMS + dock detector
                              real AMR: its own drivers   |   Gazebo: battery_swarm_gazebo
```

- **`core/`: pure Python, no ROS.** Allocator, robot state machine, energy and risk gate, warehouse
  layout and routing. Everything is tested here (94 tests, no ROS needed, run by CI).
- **The robot agent is the same on a real robot and in Gazebo.** With `backend:=nav2` it uses only:
  - pose from TF `map → robot_N/base_footprint` (AMCL + EKF; never ground truth)
  - battery from `robot_N/battery_state` (`sensor_msgs/BatteryState`)
  - driving through `robot_N/navigate_through_poses`, with waypoints from the warehouse route, so one-way aisles hold
  - charging through `robot_N/dock_robot` and `robot_N/undock_robot` (Nav2 docking server, docks `bay_<k>`)
- **`battery_swarm/frames.py`** is the one deployment calibration: where the layout sits in `map`.
- **One source of truth.** The layout generates the Gazebo world, the AMCL/Nav2 map, the dock database and the dashboard
  drawing, so they cannot disagree.

## The Gazebo platform (per robot, namespace `robot_N`)

| Part | What runs | Real-robot equivalent |
|---|---|---|
| Body | URDF: round 0.62 m differential-drive AMR, 2 wheels + 2 casters, 360° lidar, IMU, charging contacts | the robot |
| Wheels | `gz_ros2_control` + `diff_drive_controller` (wheel-encoder odometry, slip included) | `ros2_control` hardware interface, same controller |
| Odometry | `robot_localization` EKF: wheels + IMU yaw rate → `odom → base_footprint` | same |
| Localization | AMCL on the map → `map → odom` | same |
| Navigation | Nav2 planner (NavFn), Regulated Pure Pursuit, behaviours, BT navigator, velocity smoother, collision monitor (direction-aware `FootprintApproach`) | same |
| Docking | Nav2 docking server, `SimpleChargingDock` using dock detection and battery status | same |
| Battery | `bms_emulator`: `BatteryState` from distance actually driven × hidden drain, work load, charging only on contact | the robot's BMS driver |
| Dock detection | `dock_detector`: charger pose in the robot frame, in range and in front, 1 cm noise | camera + tag (or charger-shape) detector |
| TF | one tree per robot (`/robot_N/tf`) | same (Nav2 multi-robot practice) |

Shared: Gazebo Harmonic, `ros_gz_bridge`, one map server, the allocator and the dashboard.
Middleware: **Cyclone DDS** (set by the launch), with a raised participant limit for about 80 processes.

## Measured (6 robots, this machine: 24 threads, 16 GB)

| Measure | Result |
|---|---|
| Real-time factor | 1.00 |
| AMCL error vs ground truth | 8–15 cm mean, under 30 cm max |
| Full cycle | undock → tasks along one-way routes → dock → "Robot is charging!" → undock |
| End-to-end handoff (`smoke_test.py 6`, battery forced through the BMS) | PASS |
| Memory | about 12 GB in use |
| Gaussian vs conformal, drain spikes on, ε 5 % (`docs/results/gazebo_experiment.txt`, 2 × 5 min each) | jobs 20.0 vs 24.0, handoffs 12.0 vs 1.0, no robot lost (2 runs: indicative) |

## Why these choices

| Decision | Reason |
|---|---|
| Hari's `main` as the base | It already has the warehouse, routing, chargers and failure handling, all measured |
| Conformal gate off by default | Promise holds under heavy-tailed drain where the Gaussian gate fails (warehouse, ε = 1 %: 0.10 % vs 1.40 % spiky, 0.48 % vs 3.13 % spiky + demanding), but the default stays reproducible |
| Censored residuals | Missions given back for low battery are the expensive ones; leaving them out would make the gate look safer than it is |
| Waypoints from the layout route | One-way aisles are a traffic rule, like Open-RMF's traffic graph; Nav2 drives between waypoints |
| Dock detection for the last metre | AMCL (~10 cm) is not precise enough for charging contacts (~5 cm), on real robots either |
| Direction-aware collision monitor | A robot parked nose-in at a charger must still be able to back out |
| Per-robot TF, Cyclone DDS | With one shared `/tf` every listener processes every robot; Fast DDS dropped lifecycle replies at this scale |

## Not modelled (be honest about it)

- Real battery chemistry: the BMS emulator is linear in distance and work.
- Network delay and loss: everything runs on one host.
- People and forklifts.
- Shelf work: picking and scanning are timed waits, with no arm or lift.

Gazebo results are simulation results until they are tried on hardware.
