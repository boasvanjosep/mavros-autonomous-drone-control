# SITL Testing & Empirical Findings

This document records the simulation evidence, timestamped execution analysis, and engineering lessons gathered while testing `lw_motion_pkg` in **SITL**.

## 1. Recorded Simulation Screenshots

### FCU Connection Established

<img width="1920" height="1200" alt="FCU Connection Established" src="https://github.com/user-attachments/assets/3b90e9d9-0a9f-484e-8c25-01a8914642d4" />

### Arming & Autonomous Takeoff

<img width="1920" height="1200" alt="Arming and Autonomous Takeoff" src="https://github.com/user-attachments/assets/88193bae-9a3d-41a4-8395-f88a228a8c69" />

### Waypoint Navigation & Hover

<img width="1920" height="1200" alt="Waypoint Navigation and Hover" src="https://github.com/user-attachments/assets/d83c5f64-fa82-4621-8ac6-85b310fdb20e" />

> **Note:** If these GitHub attachment images fail to render in an incognito/unauthenticated browser (because they originated from a private repository), upload the original PNG files to `docs/images/` and update the image paths above.

---

## 2. Raw Terminal Log (Preliminary Run)

> *Note: This log was captured during an earlier SITL validation run prior to standardizing log strings and updating the mission sequence in the final revision of [`lw1_final.py`](../lw_motion_pkg/scripts/lw1_final.py) (3 waypoints with `0° / 90° / 180°` yaw and a 4 s diagonal velocity move). It is preserved verbatim as original experimental evidence.*

```text
boas@Nath:~$ rosrun lw_motion_pkg lw1_final.py
[INFO] [1777367862.877923, 62.244000]: Tunggu bentar...
[INFO] [1777367862.878952, 62.245000]: FCU konek!
[INFO] [1777367862.879771, 62.246000]: Mengubah Mode ke GUIDED...
[INFO] [1777367862.882598, 62.249000]: Arming...
[INFO] [1777367862.985211, 62.344000]: Drone ARMED!
[INFO] [1777367862.986843, 62.346000]: Takeoff ke ketinggian 5.0 meter...
[INFO] [1777367868.026637, 67.353000]: Takeoff Selesai, Izin tampil
[INFO] [1777367868.028059, 67.354000]: BERGERAK KE: x=5.0, y=0.0, z=5.0 | YAW: 90 deg ---
[INFO] [1777367871.186599, 70.504000]: TARGET TERCAPAI (Error: 0.05m)
[INFO] [1777367871.188367, 70.506000]: BERGERAK KE: x=0, y=5, z=5.0 | YAW: 180 deg ---
[INFO] [1777367874.952950, 74.256000]: TARGET TERCAPAI (Error: 0.12m)
[INFO] [1777367874.954795, 74.258000]: MODE KECEPATAN: Maju Vx=1.0, Vy=0 selama 3 detik ---
[INFO] [1777367877.961028, 77.259000]: Done bos
^C[WARN] [1777367887.921917, 87.182000]: LAH TIBA-TIBA MATI
[WARN] [1777367887.922974, 87.183000]: Landing dulu lah...
```

---

## 3. Quantitative Timeline Analysis

All values below are computed directly from the ROS simulation clock timestamps `[wall_time, sim_time]` recorded in the terminal log above:

| Phase | Start (`sim_time`) | End (`sim_time`) | Duration | Nominal Distance | Avg Speed* | Reported Error / Outcome |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| FCU Wait → Connected | `62.244 s` | `62.245 s` | `0.001 s` | — | — | Connected |
| Mode `GUIDED` + Arming | `62.246 s` | `62.344 s` | `0.098 s` | — | — | Armed |
| Takeoff Stabilization | `62.346 s` | `67.353 s` | `5.007 s` | `5.0 m` (vertical) | — | Wait interval completed |
| WP 1: `(5.0, 0.0, 5.0)`, yaw `90°` | `67.354 s` | `70.504 s` | `3.150 s` | `5.00 m` | `~1.59 m/s` | **`0.05 m`** |
| WP 2: `(0.0, 5.0, 5.0)`, yaw `180°` | `70.506 s` | `74.256 s` | `3.750 s` | `7.07 m` | `~1.89 m/s` | **`0.12 m`** |
| Velocity Move (`Vx=1.0, Vy=0.0`) | `74.258 s` | `77.259 s` | `3.001 s` | `~3.0 m` (cmd) | `1.0 m/s` (cmd) | Timed window completed |
| Hover Hold → `Ctrl+C` | `77.259 s` | `87.182 s` | `9.923 s` | — | — | Sustained until interrupt |
| Failsafe Shutdown Hook | `87.182 s` | `87.183 s` | `0.001 s` | — | — | `mavros/cmd/land` invoked |

*\*Average speed is derived as nominal straight-line distance between consecutive target coordinates divided by elapsed simulation time (not peak speed or integrated odometry).*

### Phase Duration Chart

```mermaid
xychart-beta
    title "Observed Phase Durations (SITL Simulation Seconds)"
    x-axis ["Arming", "Takeoff Wait", "WP 1 (5.0m)", "WP 2 (7.1m)", "Velocity Cmd", "Hover Window"]
    y-axis "Seconds" 0 --> 11
    bar [0.10, 5.01, 3.15, 3.75, 3.00, 9.92]
```

---

## 4. Lessons Learned & Troubleshooting Notes

- **Reading MAVROS plugin C++ sources accelerates debugging:** High-level wikis often leave subtle topic/service mappings ambiguous. Inspecting `sys_status.cpp`, `sys_mode.cpp`, `command.cpp`, `setpoint_pose.cpp`, and `setpoint_velocity.cpp` directly removed guesswork.
- **Euler-to-Quaternion conversion is mandatory for yaw control:** Passing raw degree values fails silently or rotates unexpectedly; `tf.transformations.quaternion_from_euler(0, 0, math.radians(yaw_deg))` ensures valid unit Quaternions in `PoseStamped`.
- **Incremental validation reduces SITL debugging time:** Verifying each stage sequentially — connection state → mode switch & arming → takeoff → single waypoint → multi-waypoint + velocity → shutdown failsafe — caught synchronization issues early.
- **ROS Python executable requirement:** Scripts must reside under `lw_motion_pkg/scripts/`, carry executable permissions (`chmod +x`), and be registered in `catkin_install_python()` inside `CMakeLists.txt` for reliable execution via `rosrun`.

## 5. Planned Validation Enhancements

To advance this study beyond the baseline SITL run:

1. **Log full telemetry (`rosbag`)** to compare commanded vs. actual position/velocity curves (overshoot, settling time, cross-track error).
2. **Benchmark `PoseStamped` vs. `PositionTarget` (`type_mask`)** on identical multi-waypoint paths.
3. **Add `header.stamp`, `rospy.wait_for_service()`, and waypoint timeouts** to harden `lw1_final.py` for hardware-in-the-loop and field flight tests.
