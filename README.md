# LW-Motion-25-26

Kontrol gerak drone otonom pada **SITL** (ArduPilot/PX4) menggunakan **ROS 1** dan **MAVROS**. Package `lw_motion_pkg` menyediakan node misi berbasis OOP (`MAVROSNode`) yang mencakup koneksi FCU, perpindahan mode ke `GUIDED`, *arming*, *takeoff*, navigasi *waypoint* dengan kontrol *yaw*, pergerakan berbasis kecepatan linear, *hover*, hingga *failsafe auto-landing* saat program dihentikan.

> Repositori ini merupakan arsip publik dari branch `boas_branch` (karya **Fristian Boas**, Divisi Programming Motion Drone — **Robotiik Quadcopter Team**).

## Fitur Utama

- **Arsitektur OOP (`MAVROSNode`)** — Menyatukan *subscriber*, *publisher*, *service proxy*, dan logika misi dalam satu class modular.
- **Navigasi Waypoint & Yaw** — Kontrol posisi menggunakan `geometry_msgs/PoseStamped`, konversi *yaw* (derajat) ke *Quaternion*, dan feedback jarak Euclidean (`tolerance = 0.3 m`).
- **Kontrol Kecepatan** — Pergerakan linear sementara menggunakan `geometry_msgs/Twist` pada topic `cmd_vel_unstamped`.
- **Parameter ROS** — Ketinggian *takeoff* dan jarak *waypoint* dapat dikonfigurasi saat runtime (`~takeoff_altitude`, `~waypoint_distance`).
- **Failsafe Auto-Landing** — Callback `rospy.on_shutdown()` otomatis memanggil `mavros/cmd/land` ketika node dihentikan (`Ctrl+C`).

## Alur Misi

```mermaid
flowchart LR
    A["Cek Koneksi FCU"] --> B["Set Mode GUIDED"]
    B --> C["Arming & Takeoff (5 m)"]
    C --> D["WP 1: (d, 0, z) · yaw 0°"]
    D --> E["WP 2: (d, d, z) · yaw 90°"]
    E --> F["WP 3: (0, d, z) · yaw 180°"]
    F --> G["Velocity (-0.5, -0.5, 0.1) m/s · 4s"]
    G --> H["Hover di Posisi Akhir"]
    H -. "Ctrl+C / Shutdown" .-> I["Failsafe Auto-Land"]
```

## Dokumentasi

| Dokumen | Isi |
| :--- | :--- |
| [Arsitektur & Mekanisme Kontrol](docs/architecture.md) | Diagram arsitektur & *sequence*, eksplorasi plugin MAVROS, tabel topic/service, detail message, serta analisis *trade-off* |
| [Hasil Pengujian & Catatan Pengembangan](docs/testing.md) | Tangkapan layar simulasi, log terminal lengkap, verifikasi tiap tahap misi, dan catatan teknis/*troubleshooting* |

## Struktur Direktori

```text
LW-Motion-25-26/
├── .gitignore
├── README.md
├── docs/
│   ├── architecture.md         # Arsitektur, eksplorasi MAVROS, & desain kontrol
│   └── testing.md              # Hasil uji simulasi, log terminal, & catatan teknis
└── lw_motion_pkg/              # ROS 1 Catkin package
    ├── CMakeLists.txt
    ├── package.xml
    └── scripts/
        └── lw1_final.py        # Node misi utama (MAVROSNode)
```

## Parameter ROS

| Parameter | Default | Deskripsi |
| :--- | :---: | :--- |
| `~takeoff_altitude` | `5.0` | Target ketinggian *takeoff* dan *waypoint* (meter) |
| `~waypoint_distance` | `5.0` | Jarak sisi lintasan *waypoint* pada sumbu X/Y (meter) |

## Quick Start

### Prasyarat

- **ROS 1** dengan Catkin workspace aktif (misal `~/catkin_ws`)
- **MAVROS** & `mavros_msgs`
- **Simulator SITL** ArduPilot/PX4 (misal `iq_sim` dengan Gazebo)
- Dependensi ROS: `geometry_msgs`, `nav_msgs`, `tf`, `tf2_geometry_msgs`

### Instalasi & Eksekusi

```bash
# 1. Clone repositori ke workspace Catkin
cd ~/catkin_ws/src
git clone https://github.com/boasvanjosep/LW-Motion-25-26.git

# 2. Pastikan script dapat dieksekusi
chmod +x ~/catkin_ws/src/LW-Motion-25-26/lw_motion_pkg/scripts/lw1_final.py

# 3. Build dan source workspace
cd ~/catkin_ws && catkin_make
source devel/setup.bash

# 4. Jalankan simulator SITL dan MAVROS (sesuaikan launch file simulator)
roslaunch iq_sim runway.launch
```

Pada terminal baru:

```bash
source ~/catkin_ws/devel/setup.bash
rosrun lw_motion_pkg lw1_final.py
```

Override parameter saat runtime (opsional):

```bash
rosrun lw_motion_pkg lw1_final.py _takeoff_altitude:=4.0 _waypoint_distance:=3.0
```

Tekan `Ctrl+C` untuk menghentikan misi dan memicu *failsafe auto-landing*.

## Atribusi & Lisensi

- **Penulis:** Fristian Boas (`boasvanjosep`) — Divisi Programming Motion Drone, **Robotiik Quadcopter Team**
- **Lisensi:** Belum ditentukan (`TODO` di [`package.xml`](lw_motion_pkg/package.xml)). Silakan hubungi penulis atau tim asal sebelum penggunaan kembali di luar keperluan pembelajaran.
