# Arsitektur Sistem & Mekanisme Kontrol

Dokumen ini menjelaskan desain perangkat lunak, antarmuka **MAVROS** (hasil eksplorasi source code plugin), strategi kontrol gerak, serta analisis *trade-off* pada package `lw_motion_pkg`.

## 1. Gambaran Arsitektur

Node utama [`lw1_final.py`](../lw_motion_pkg/scripts/lw1_final.py) membungkus seluruh komunikasi ROS 1 ↔ MAVROS ↔ FCU (ArduPilot/PX4 SITL) dalam satu class `MAVROSNode`. Pendekatan *Object-Oriented Programming* (OOP) ini memisahkan callback sensor, perintah gerak, dan prosedur keamanan (*failsafe*) agar kode mudah dirawat dan dikembangkan.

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

### Sequence Eksekusi Misi

```mermaid
sequenceDiagram
    participant N as MAVROSNode
    participant M as MAVROS
    participant F as FCU (SITL)

    loop Hingga connected == true
        M-->>N: mavros/state
    end

    N->>M: mavros/set_mode (GUIDED)
    M->>F: Set mode GUIDED

    loop Hingga armed == true
        N->>M: mavros/cmd/arming (true)
        M->>F: Arm motors
    end

    N->>M: mavros/cmd/takeoff (target_alt)
    M->>F: Takeoff otomatis
    Note over N: sleep(5s) untuk stabilisasi

    loop 3 Waypoint (d,0), (d,d), (0,d) + yaw 0°, 90°, 180°
        N->>M: PoseStamped @ 20 Hz
        M-->>N: local_position/pose (feedback)
        Note over N: Lanjut saat jarak Euclidean < 0.3 m
    end

    loop Durasi 4 detik
        N->>M: Twist (-0.5, -0.5, 0.1) @ 20 Hz
    end
    N->>M: Twist (0, 0, 0) (berhenti)

    N->>M: Hover di posisi akhir (reach_position)
    Note over N,F: Saat Ctrl+C / shutdown: panggil mavros/cmd/land
```

---

## 2. Eksplorasi Plugin MAVROS

Pemetaan *topic*, *message*, dan *service* dilakukan langsung melalui source code plugin MAVROS (`roscd mavros/src/plugins`).

| No | File Plugin | Topic / Service | Peran dalam Sistem |
| :---: | :--- | :--- | :--- |
| 1 | `sys_status.cpp` | `mavros/state` | Memantau status koneksi ke FCU dan status *arming* |
| 2 | `setpoint_pose.cpp` | `mavros/setpoint_position/local` | Mengirim target koordinat lokal `(x, y, z)` dan orientasi |
| 3 | `setpoint_velocity.cpp` | `mavros/setpoint_velocity/cmd_vel_unstamped` | Mengirim perintah gerak berbasis kecepatan linear |
| 4 | `command.cpp` | `mavros/cmd/arming`, `takeoff`, `land` | Eksekusi perintah diskret berbasis *service* |
| 5 | `sys_mode.cpp` | `mavros/set_mode` | Mengubah mode terbang drone ke `GUIDED` |

---

## 3. Antarmuka Topic & Service

| Nama | Jenis | Tipe Message / Service | Alasan Dipilih |
| :--- | :--- | :--- | :--- |
| `mavros/state` | Topic (Sub) | `mavros_msgs/State` | Memastikan FCU sudah terhubung dan motor berstatus *armed* sebelum perintah terbang dikirim |
| `mavros/local_position/pose` | Topic (Sub) | `geometry_msgs/PoseStamped` | Menyediakan feedback posisi `(x, y, z)` *real-time* untuk perhitungan jarak Euclidean menuju target |
| `mavros/setpoint_position/local` | Topic (Pub) | `geometry_msgs/PoseStamped` | Stabil untuk navigasi *waypoint* presisi dan mendukung orientasi *yaw* |
| `mavros/setpoint_velocity/cmd_vel_unstamped` | Topic (Pub) | `geometry_msgs/Twist` | Sederhana dan langsung untuk perintah kecepatan linear (m/s) |
| `mavros/set_mode` | Service | `mavros_msgs/SetMode` | Memindahkan drone ke mode `GUIDED` agar dapat menerima perintah dari ROS |
| `mavros/cmd/arming` | Service | `mavros_msgs/CommandBool` | Mengaktifkan motor sebelum *takeoff* |
| `mavros/cmd/takeoff` | Service | `mavros_msgs/CommandTOL` | Melakukan lepas landas otomatis ke ketinggian target |
| `mavros/cmd/land` | Service | `mavros_msgs/CommandTOL` | *Failsafe* pendaratan otomatis di `shutdown_handler()` saat node dihentikan |

---

## 4. Detail Message & Mekanisme Kontrol

### Field Utama yang Digunakan

1. **`geometry_msgs/PoseStamped`** *(kontrol posisi)*
   - `pose.position` (`x`, `y`, `z`): target koordinat lokal dalam meter.
   - `pose.orientation` (`x`, `y`, `z`, `w`): orientasi *Quaternion* hasil konversi sudut *yaw* (derajat → radian) melalui `tf.transformations.quaternion_from_euler()`.
   - `header.stamp`: penanda waktu (*timestamp*) pesan. *Catatan: pada versi `lw1_final.py` saat ini, `header.stamp` belum diisi secara eksplisit dan dapat ditambahkan bila dibutuhkan oleh controller/PX4.*
2. **`geometry_msgs/Twist`** *(kontrol kecepatan)*
   - `linear.x`, `linear.y`, `linear.z`: komponen kecepatan linear drone dalam satuan m/s.
   - Pesan `Twist()` kosong (semua nol) dikirim pada akhir durasi gerak untuk menghentikan laju drone.

### Alasan Tidak Menggunakan `type_mask`

Sistem ini tidak memakai `mavros_msgs/PositionTarget` maupun `type_mask` secara manual karena kontrol posisi dikirim langsung lewat `geometry_msgs/PoseStamped`. Message tersebut secara bawaan langsung menginstruksikan FCU menuju posisi dan orientasi yang ditentukan tanpa perlu menonaktifkan bit kecepatan/akselerasi.

### Strategi Kontrol Hibrida (Posisi + Kecepatan)

Misi menggabungkan dua pendekatan kontrol:

- **Kontrol posisi (`reach_position`)** dengan *closed-loop* jarak Euclidean (`tolerance = 0.3 m`) untuk memastikan akurasi setiap *waypoint* dan kestabilan *hover*.
- **Kontrol kecepatan (`velocity_move`)** secara *open-loop* berbasis durasi waktu untuk pergerakan dinamis sebelum kembali ke fase *hover*.

---

## 5. Analisis Trade-Off & Kondisi Operasional

### Kelebihan

- **Akurasi navigasi tinggi:** feedback posisi lokal memastikan drone baru berpindah ke *waypoint* berikutnya setelah jarak error berada di bawah ambang batas toleransi.
- **Modular & mudah diperluas:** struktur OOP (`MAVROSNode`) memisahkan logika komunikasi, navigasi, dan keamanan sehingga penambahan perilaku misi baru menjadi lebih terarah.
- **Prosedur keamanan dasar:** callback `rospy.on_shutdown()` secara otomatis memicu perintah *landing* ketika node dihentikan.

### Keterbatasan & Risiko

- **Pergerakan cenderung patah-patah:** pendekatan *stop-and-go* per *waypoint* membuat lintasan kurang halus dibandingkan *trajectory tracking* berbasis kecepatan/akselerasi kontinu.
- **Risiko loop tertahan (*stuck*):** jika nilai `tolerance` diset terlalu kecil (misalnya `< 0.1 m`) sementara ada *noise* sensor atau gangguan lingkungan, kondisi `distance < tolerance` dapat gagal tercapai.
- **Tanpa feedback jarak pada mode kecepatan:** durasi pada `velocity_move()` bersifat tetap sehingga posisi akhir dapat bervariasi bila kecepatan aktual terpengaruh angin atau inersia.

### Kondisi Operasional Ideal

Arsitektur ini paling sesuai untuk misi yang mengutamakan presisi posisi titik, seperti *delivery* atau inspeksi area spesifik, di lingkungan dengan gangguan angin rendah (*indoor* atau cuaca tenang) dan sinyal posisi lokal/GPS yang stabil.
