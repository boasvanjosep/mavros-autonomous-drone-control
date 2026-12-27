<div align="center">

# MAVROS Autonomous Drone Control

**Hybrid position & velocity motion control research for autonomous quadcopters in ROS 1 & SITL**

*Plugin-level MAVROS source audit, object-oriented flight controller node, yaw-swept waypoint convergence, timed velocity actuation, and shutdown failsafe landing.*

[![ROS 1](https://img.shields.io/badge/ROS-1_(Noetic_/_Catkin)-22314E?style=flat-square&logo=ros&logoColor=white)](https://wiki.ros.org/)
[![MAVROS](https://img.shields.io/badge/Middleware-MAVROS_/_MAVLink-0F766E?style=flat-square)](https://github.com/mavlink/mavros)
[![Python 3](https://img.shields.io/badge/Python-3-3776AB?style=flat-square&logo=python&logoColor=white)](https://www.python.org/)
[![SITL](https://img.shields.io/badge/Simulation-ArduPilot_/_PX4_SITL-334155?style=flat-square)](https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html)

[Architecture & Control Design](docs/architecture.md) · [SITL Testing & Empirical Findings](docs/testing.md) · [Source Node](lw_motion_pkg/scripts/lw1_final.py)

</div>

---

## Overview

This repository documents an experimental robotics study investigating autonomous multirotor motion control over **MAVROS** in a **Software-in-the-Loop (SITL)** environment. Rather than relying solely on high-level wrapper libraries, the study began with a direct audit of the **MAVROS C++ plugin source code** (`mavros/src/plugins`) to map exact topic/service contracts, then implemented and evaluated a modular **object-oriented ROS 1 controller** (`MAVROSNode`) combining closed-loop position control with open-loop linear velocity actuation.

**Author:** Fristian Boas (`boasvanjosep`) — Computer Engineering, Universitas Brawijaya  
**Research Context:** Autonomous drone motion-control experiment conducted within **Robotiik Quadcopter Team** (Programming Division, archived from `LW-Motion-25-26/boas_branch`).

## Key Contributions & Highlights

- **Direct MAVROS Plugin Audit:** Audited 5 core C++ plugins (`sys_status.cpp`, `sys_mode.cpp`, `command.cpp`, `setpoint_pose.cpp`, `setpoint_velocity.cpp`) to verify message semantics and distinguish continuous setpoints from discrete command services.
- **Hybrid Control Strategy:** Combined closed-loop 3D position control (`geometry_msgs/PoseStamped` with Euclidean distance feedback and yaw-to-Quaternion orientation mapping) with timed open-loop velocity control (`geometry_msgs/Twist`) and explicit zero-velocity braking.
- **Design Rationale over `PositionTarget`:** Evaluated and documented why `PoseStamped` was chosen over `mavros_msgs/PositionTarget` (`type_mask`) for point-to-point missions.
- **Modular OOP Node & Runtime Failsafe:** Encapsulated subscribers, publishers, service proxies, mission sequencing, and private ROS parameters (`~takeoff_altitude`, `~waypoint_distance`) inside `MAVROSNode`, paired with a `rospy.on_shutdown()` landing failsafe (`mavros/cmd/land`).
- **Empirical SITL Validation:** Verified end-to-end FCU handshake, arming, takeoff, waypoint convergence (`0.05 m` and `0.12 m` reported errors on the preliminary logged test run), velocity actuation, and `Ctrl+C` shutdown landing.

## Mission Architecture

```mermaid
flowchart LR
    A["FCU Handshake<br/>(mavros/state)"] --> B["Set Mode<br/>GUIDED"]
    B --> C["Arm & Takeoff<br/>(target_alt = 5 m)"]
    C --> D["WP 1<br/>(d, 0, z) · yaw 0°"]
    D --> E["WP 2<br/>(d, d, z) · yaw 90°"]
    E --> F["WP 3<br/>(0, d, z) · yaw 180°"]
    F --> G["Velocity Move<br/>(-0.5, -0.5, 0.1) m/s · 4 s"]
    G --> H["Zero-Vel Brake<br/>& Final Hover"]
    H -. "Ctrl+C / Shutdown" .-> I["Failsafe<br/>Auto-Land"]
```

## Preliminary SITL Findings

Metrics below are extracted directly from the timestamps of the recorded preliminary SITL test run (detailed in [`docs/testing.md`](docs/testing.md)):

| Phase | Command / Target | Elapsed Time (sim) | Reported Result |
| :--- | :--- | :---: | :--- |
| FCU Handshake | Wait for `connected == True` | `0.001 s` | Connected |
| Mode & Arming | `GUIDED` → `arming(True)` | `0.098 s` | Armed |
| Takeoff Wait | `altitude = 5.0 m` | `5.007 s` | Stabilized (`rospy.sleep(5)`) |
| Waypoint 1 | `(5.0, 0.0, 5.0)`, yaw `90°` | `3.150 s` | **Error: `0.05 m`** (~1.59 m/s avg*) |
| Waypoint 2 | `(0.0, 5.0, 5.0)`, yaw `180°` | `3.750 s` | **Error: `0.12 m`** (~1.89 m/s avg*) |
| Velocity Move | `Vx = 1.0 m/s, Vy = 0.0 m/s` | `3.001 s` | Completed timed window |
| Failsafe Shutdown | `Ctrl+C` during hover (`9.923 s`) | `0.001 s` | `shutdown_handler()` triggered land |

*\*Nominal straight-line speed estimated from target coordinate delta divided by elapsed simulation time; see [`docs/testing.md`](docs/testing.md) for the full log and test-version note.*

## Documentation

| Document | Contents |
| :--- | :--- |
| [`docs/architecture.md`](docs/architecture.md) | System & sequence diagrams, MAVROS C++ plugin audit, topic/service contract, control equations, `type_mask` rationale, and trade-off analysis |
| [`docs/testing.md`](docs/testing.md) | SITL screenshots, raw terminal log, timestamped phase analysis, lessons learned, and concrete next-step engineering improvements |

## Repository Structure

```text
mavros-autonomous-drone-control/
├── .gitignore
├── README.md
├── docs/
│   ├── architecture.md         # Plugin audit, control design, & trade-off analysis
│   └── testing.md              # SITL evidence, empirical timeline, & engineering notes
└── lw_motion_pkg/              # ROS 1 Catkin package
    ├── CMakeLists.txt
    ├── package.xml
    └── scripts/
        └── lw1_final.py        # Main OOP mission node (MAVROSNode)
```

## Quick Start

### Prerequisites

- **ROS 1** with an initialized Catkin workspace (e.g., `~/catkin_ws`)
- **MAVROS** and `mavros_msgs`
- **SITL simulator** for ArduPilot or PX4 (e.g., `iq_sim` with Gazebo)
- ROS dependencies: `geometry_msgs`, `nav_msgs`, `tf`, `tf2_geometry_msgs`

### Build & Run

```bash
# 1. Clone into your Catkin workspace
cd ~/catkin_ws/src
git clone https://github.com/boasvanjosep/mavros-autonomous-drone-control.git

# 2. Ensure the Python node is executable
chmod +x ~/catkin_ws/src/mavros-autonomous-drone-control/lw_motion_pkg/scripts/lw1_final.py

# 3. Build and source the workspace
cd ~/catkin_ws && catkin_make
source devel/setup.bash

# 4. Launch SITL and MAVROS (adjust to your simulator launch file)
roslaunch iq_sim runway.launch
```

In a second terminal:

```bash
source ~/catkin_ws/devel/setup.bash
rosrun lw_motion_pkg lw1_final.py
```

Override default mission parameters at runtime:

```bash
rosrun lw_motion_pkg lw1_final.py _takeoff_altitude:=4.0 _waypoint_distance:=3.0
```

Press `Ctrl+C` at any time to trigger the `rospy.on_shutdown()` landing failsafe.

### Runtime Parameters

| Parameter | Default | Description |
| :--- | :---: | :--- |
| `~takeoff_altitude` | `5.0` | Target takeoff and waypoint altitude (meters) |
| `~waypoint_distance` | `5.0` | Side length of the local X/Y waypoint pattern (meters) |

## Future Work

Concrete improvements identified during analysis of the current prototype:

1. **Populate `header.stamp`** on every `PoseStamped` setpoint for stricter PX4/FCU freshness compatibility.
2. **Add explicit `rospy.wait_for_service()` guards** before service proxy calls during startup.
3. **Closed-loop velocity & smooth trajectories:** compare `geometry_msgs/PoseStamped` against `mavros_msgs/PositionTarget` (`type_mask`) for continuous velocity-position blending without stop-and-go pauses.
4. **Timeout / anti-stall guard** inside `reach_position()` so sensor noise cannot stall a waypoint loop under tight tolerances.

## Attribution & License

- **Author:** Fristian Boas (`boasvanjosep`) — [Portfolio](https://portofolio-hazel-pi.vercel.app) · [LinkedIn](https://www.linkedin.com/in/fristian-boas-a2799a357) · [Email](mailto:boasj25@gmail.com)
- **Origin:** Archived from branch `boas_branch` of the internal **Robotiik Quadcopter Team** repository (`LW-Motion-25-26`).
- **License:** Currently unset (`TODO` in [`package.xml`](lw_motion_pkg/package.xml)). Please contact the author or team before reuse outside learning and reference.
