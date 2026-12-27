# Architecture & Control Design

This document details the **MAVROS C++ plugin audit**, software architecture, mathematical formulation, and engineering trade-offs behind `lw_motion_pkg`.

## 1. Software Architecture

The main flight controller node ([`lw1_final.py`](../lw_motion_pkg/scripts/lw1_final.py)) encapsulates all **ROS 1 ↔ MAVROS ↔ FCU** interactions inside the `MAVROSNode` class. Separating telemetry callbacks, actuation routines, and shutdown safety logic makes the controller modular, testable, and easier to extend toward trajectory planning or perception-in-the-loop autonomy.

```mermaid
flowchart LR
    subgraph ROS["ROS 1 Node (lw1_final.py / MAVROSNode)"]
        STATE["state_cb()"]
        POSE["pose_cb()"]
        CTRL["reach_position()<br/>velocity_move()"]
        SAFE["shutdown_handler()"]
    end

    subgraph MAV["MAVROS Plugins"]
        SYS["sys_status / sys_mode"]
        CMD["command"]
        SP_POS["setpoint_pose"]
        SP_VEL["setpoint_velocity"]
    end

    FCU["FCU<br/>(ArduPilot / PX4 SITL)"]

    FCU --> SYS
    SYS -- "mavros/state" --> STATE
    FCU --> SP_POS
    SP_POS -- "mavros/local_position/pose" --> POSE
    CTRL -- "mavros/setpoint_position/local" --> SP_POS
    CTRL -- "mavros/setpoint_velocity/cmd_vel_unstamped" --> SP_VEL
    CTRL -- "set_mode / arming / takeoff" --> CMD
    SAFE -- "mavros/cmd/land" --> CMD
    CMD --> FCU
    SP_POS --> FCU
    SP_VEL --> FCU
```

### Mission Execution Sequence

```mermaid
sequenceDiagram
    participant N as MAVROSNode
    participant M as MAVROS
    participant F as FCU (SITL)

    loop Until connected == true
        M-->>N: mavros/state
    end

    N->>M: mavros/set_mode ("GUIDED")
    M->>F: Switch flight mode

    loop Until armed == true
        N->>M: mavros/cmd/arming (true)
        M->>F: Arm motors
    end

    N->>M: mavros/cmd/takeoff (target_alt)
    M->>F: Autonomous takeoff
    Note over N: sleep(5s) stabilization

    loop 3 Waypoints: (d,0), (d,d), (0,d) · yaw 0°, 90°, 180°
        N->>M: PoseStamped @ 20 Hz
        M-->>N: local_position/pose (feedback)
        Note over N: Break when ||p_target - p_curr|| < 0.3 m
    end

    loop Duration = 4 s
        N->>M: Twist (-0.5, -0.5, 0.1) @ 20 Hz
    end
    N->>M: Twist (0, 0, 0) (zero-velocity brake)

    N->>M: Hold final pose (reach_position)
    Note over N,F: On Ctrl+C / shutdown: invoke mavros/cmd/land
```

---

## 2. MAVROS C++ Plugin Audit

Before implementing the controller, the underlying **MAVROS** plugin sources (`roscd mavros/src/plugins`) were inspected directly to confirm exact topic/service names, message definitions, and command semantics.

| No | Plugin Source | Exposed Interface | Role in Controller |
| :---: | :--- | :--- | :--- |
| 1 | `sys_status.cpp` | Topic: `mavros/state` | Monitors FCU connectivity (`connected`) and motor state (`armed`) |
| 2 | `setpoint_pose.cpp` | Topic: `mavros/setpoint_position/local` | Streams local Cartesian position targets `(x, y, z)` and orientation |
| 3 | `setpoint_velocity.cpp` | Topic: `mavros/setpoint_velocity/cmd_vel_unstamped` | Streams linear velocity commands `(vx, vy, vz)` |
| 4 | `command.cpp` | Services: `mavros/cmd/arming`, `takeoff`, `land` | Executes discrete, one-shot flight-state commands |
| 5 | `sys_mode.cpp` | Service: `mavros/set_mode` | Transitions the FCU flight mode to `GUIDED` |

---

## 3. Topic & Service Contract

| Interface | Type | Message / Service | Selection Rationale |
| :--- | :--- | :--- | :--- |
| `mavros/state` | Subscriber | `mavros_msgs/State` | Gates arming and takeoff until FCU connection and armed state are confirmed |
| `mavros/local_position/pose` | Subscriber | `geometry_msgs/PoseStamped` | Real-time local pose feedback `(x, y, z)` for closed-loop convergence checks |
| `mavros/setpoint_position/local` | Publisher | `geometry_msgs/PoseStamped` | Reliable point-to-point navigation with full Quaternion yaw support |
| `mavros/setpoint_velocity/cmd_vel_unstamped` | Publisher | `geometry_msgs/Twist` | Minimal overhead for direct linear velocity actuation (m/s) |
| `mavros/set_mode` | Service | `mavros_msgs/SetMode` | Switches flight mode into `GUIDED` for companion-computer control |
| `mavros/cmd/arming` | Service | `mavros_msgs/CommandBool` | Arms motors prior to autonomous takeoff |
| `mavros/cmd/takeoff` | Service | `mavros_msgs/CommandTOL` | Commands controlled vertical ascent to `~takeoff_altitude` |
| `mavros/cmd/land` | Service | `mavros_msgs/CommandTOL` | Invoked by `shutdown_handler()` as a safety failsafe on exit |

---

## 4. Control Formulation & Message Design

### Closed-Loop Position Control (`geometry_msgs/PoseStamped`)

Each waypoint target $(x_t, y_t, z_t)$ and desired yaw angle $\psi$ (degrees) are transmitted at **20 Hz**. Yaw is converted from degrees to a unit Quaternion using `tf.transformations.quaternion_from_euler(0, 0, radians(ψ))`:

$$
q = \begin{bmatrix} 0 \\ 0 \\ \sin(\psi / 2) \\ \cos(\psi / 2) \end{bmatrix}
$$

Convergence is evaluated against the latest pose feedback $(x, y, z)$ from `mavros/local_position/pose` using the 3D Euclidean distance:

$$
d = \sqrt{(x_t - x)^2 + (y_t - y)^2 + (z_t - z)^2} < \varepsilon \quad (\varepsilon = 0.3\text{ m})
$$

### Open-Loop Velocity Control (`geometry_msgs/Twist`)

After completing the waypoint sweep, `velocity_move()` publishes linear velocity components $(v_x, v_y, v_z)$ at **20 Hz** for a fixed interval $\Delta t = 4\text{ s}$, followed by a zero-twist message `Twist()` to halt translational velocity before entering hover hold.

### Key Message Fields

| Message | Field | Purpose |
| :--- | :--- | :--- |
| `PoseStamped` | `pose.position.{x,y,z}` | Local target coordinates (meters) |
| `PoseStamped` | `pose.orientation.{x,y,z,w}` | Target heading represented as a Quaternion |
| `PoseStamped` | `header.stamp` | Timestamp indicating setpoint freshness *(not explicitly populated in the current revision of `lw1_final.py`; tracked in [Future Work](../README.md#future-work))* |
| `Twist` | `linear.{x,y,z}` | Commanded linear velocity (m/s) |

### Rationale for Omitting `type_mask`

Instead of publishing `mavros_msgs/PositionTarget` with explicit `type_mask` bit flags to ignore unused velocity or acceleration fields, this controller uses `geometry_msgs/PoseStamped` directly. `PoseStamped` encodes a pure position-and-orientation setpoint by default, reducing configuration complexity and avoiding bitmask misconfiguration during initial SITL validation.

---

## 5. Trade-Off Analysis & Operational Envelope

### Strengths

- **Reliable waypoint convergence:** Closed-loop Euclidean feedback prevents premature transitions to subsequent waypoints.
- **Modular extensibility:** OOP encapsulation isolates telemetry, actuation, and safety logic inside `MAVROSNode`.
- **Fail-safe shutdown hook:** Registering `shutdown_handler()` via `rospy.on_shutdown()` triggers automatic landing upon unexpected node termination (`Ctrl+C`).

### Limitations & Risks

- **Stop-and-go motion profile:** Requiring full convergence at each waypoint produces segmented motion rather than smooth continuous trajectories.
- **Potential stall under tight tolerances:** Setting $\varepsilon < 0.1\text{ m}$ risks an indefinite wait loop in the presence of sensor noise or estimator drift, as there is currently no per-waypoint timeout.
- **Open-loop velocity drift:** Timed `Twist` actuation lacks positional feedback, so wind or inertia will shift the final stop point.
- **Missing startup guards:** `lw1_final.py` relies on connection polling without explicit `rospy.wait_for_service()` checks or `header.stamp` assignment.

### Recommended Operational Envelope

Best suited for **precision point-to-point missions** (e.g., visual inspection, target-point hovering, or simulated payload delivery) in **calm outdoor or indoor environments** with stable local position estimation.
