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
  layout and routing. Everything is tested here (103 tests, no ROS needed, run by CI).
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
| Realism options off by default (`typed_fleet`, `charge_taper`, `eco_mode`) | Ideas taken from the soms191005 WMS fork, kept off so every published result is unchanged (checked: identical seeded runs). Measured in `docs/results/realism_options.txt` |
| ECO is robot-side only | The allocator gate still plans at normal speed, so ECO can only make a mission cheaper than promised. The fork's version (admit at 90 % of the estimate) weakened the gate |
| Per-robot TF, Cyclone DDS | With one shared `/tf` every listener processes every robot; Fast DDS dropped lifecycle replies at this scale |

## Realism options (measured, `scripts/realism_options.py`, 18 robots, 5 seeds)

| Option | Effect |
|---|---|
| `typed_fleet` (gripper / fork / vision, fixed mix by id) | About 4 % fewer jobs at saturation (342 → 329), normal-load service 16.9 → 22.3 s: the cost of specialisation. Every completed task was done by a robot with the right tool |
| `charge_taper` (slower above 80 %) | Jobs unchanged within noise, but bad ends 0.88 → 1.61 % (default) and 0.95 → 1.56 % (spiky + demanding): robots start more missions with less spare battery, and the gate covers drain noise, not detours |
| `eco_mode` (0.78× speed, 0.75× driving energy, assumed) | Give-backs 13.4 → 8.6 (default), 5.0 → 1.6 (spiky + demanding); bad ends 0.88 → 0.22 % and 0.95 → 0.27 %; jobs unchanged. Robots lost: 15 vs 18 in 20 runs, all while returning with ECO off (the existing return-trip deaths under the harsh profile) |

ECO's energy saving is an assumption carried over from the fork, not a measurement; slower driving saves less on a real AMR,
where electronics draw power per second. ECO is off for Nav2 robots (`backend:=nav2`), which set their own speed.

## Nav2 gridlock (fixed)

With 6 robots in the middle cross-aisle, Nav2 gridlocked: each robot's local planner treated the others as obstacles,
the navigator kept retrying recoveries and never reported failure, so the robot agent never gave the task back
(`NAV_GIVE_UP` counted only failures). Seen once after about 5 minutes on an overloaded machine (load 32 on 24 threads);
the whole fleet stopped.

Fix: in Nav2 mode the core's existing stall detector (`_watch_for_jams`: no closer to the target for `STUCK_AFTER`
25 s) now counts as a navigation failure. The robot model sets `nav_restart`; the backend cancels the stuck goal and
resends it along a route around the jam. After `NAV_GIVE_UP` (3) stalls a task is given back as `unreachable`, and a
robot heading for a charger picks another bay. The built-in kinematic simulation is unchanged.

Checked (6 robots, taper + ECO, 10 min headless, December 2026): the fleet never froze. The longest any robot stood
still on a task was 90 s (three stalls, then the give-back). 42 jobs in 10 min, against 24 and then a full stop
before the fix. Smoke test PASS. Still open: stalls remain frequent (9 `unreachable` give-backs among the last 60
events; give-backs climbed to 54 by about 12 min) on a CPU-saturated machine (load 40 on 24 threads). The BMS and
dock-detector emulators alone used about 250 % CPU, which likely starves Nav2's control loop.

## Not modelled (be honest about it)

- Real battery chemistry: the BMS emulator is linear in distance and work.
- Network delay and loss: everything runs on one host.
- People and forklifts.
- Shelf work: picking and scanning are timed waits, with no arm or lift.

Gazebo results are simulation results until they are tried on hardware.
