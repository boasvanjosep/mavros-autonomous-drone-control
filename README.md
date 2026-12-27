# LW-Motion-25-26 — Kontrol Gerak Drone Otonom (ROS 1 & MAVROS)

Implementasi **Learning Week 1 (LW1)** untuk kontrol gerak drone otonom pada **SITL** (ArduPilot/PX4) menggunakan **ROS 1** dan **MAVROS**. Package `lw_motion_pkg` menyediakan simulasi misi otomatis mulai dari koneksi ke Flight Control Unit (FCU), perubahan mode ke `GUIDED`, *arming*, *takeoff*, navigasi *waypoint* berbasis posisi dengan kontrol *yaw*, pergerakan berbasis kecepatan, *hover*, hingga *failsafe landing* saat node dihentikan.

> Repositori ini merupakan arsip publik dari branch `boas_branch` (karya **Fristian Boas**, divisi Programming Motion Drone — **Robotiik Quadcopter Team**). Seluruh struktur, kode, dan laporan praktikum telah dirapikan agar mudah dibaca.

## Daftar Isi

- [Fitur Utama](#fitur-utama)
- [Alur Misi](#alur-misi)
- [Perbandingan Script](#perbandingan-script)
- [Parameter ROS](#parameter-ros)
- [Topic & Service MAVROS](#topic--service-mavros)
- [Struktur Direktori](#struktur-direktori)
- [Cara Menjalankan](#cara-menjalankan)
- [Laporan Praktikum](#laporan-praktikum)
- [Lisensi & Atribusi](#lisensi--atribusi)

## Fitur Utama

- **Arsitektur OOP (`MAVROSNode`)** — Membungkus *subscriber*, *publisher*, *service proxy*, dan logika misi dalam satu class modular.
- **Navigasi Waypoint & Yaw** — Kontrol posisi menggunakan `geometry_msgs/PoseStamped` dengan konversi sudut *yaw* (derajat) ke *Quaternion* serta pengecekan jarak Euclidean menuju target.
- **Kontrol Kecepatan** — Pergerakan linear sementara menggunakan `geometry_msgs/Twist` melalui topic `cmd_vel_unstamped`.
- **Konfigurasi Fleksibel** — Ketinggian *takeoff* dan jarak *waypoint* dapat diatur melalui parameter ROS privat (`~takeoff_altitude`, `~waypoint_distance`).
- **Failsafe Auto-Landing** — Callback `rospy.on_shutdown()` otomatis memanggil service `mavros/cmd/land` jika program dihentikan (`Ctrl+C` / shutdown).

## Alur Misi

Alur eksekusi pada node utama [`lw1_final.py`](lw_motion_pkg/scripts/lw1_final.py):

```mermaid
flowchart LR
    A["Inisialisasi Node<br/>& Cek Koneksi FCU"] --> B["Set Mode<br/>GUIDED"]
    B --> C["Arming Motor<br/>& Takeoff (5 m)"]
    C --> D["Waypoint 1<br/>(d, 0, z) yaw 0°"]
    D --> E["Waypoint 2<br/>(d, d, z) yaw 90°"]
    E --> F["Waypoint 3<br/>(0, d, z) yaw 180°"]
    F --> G["Velocity Move<br/>(-0.5, -0.5, 0.1) m/s · 4 s"]
    G --> H["Hover di Posisi Akhir"]
    H -. "Shutdown / Ctrl+C" .-> I["Failsafe<br/>Auto-Land"]
```

## Perbandingan Script

| Script | Pendekatan | Fitur | Keterangan |
| :--- | :--- | :--- | :--- |
| [`lw1_coba.py`](lw_motion_pkg/scripts/lw1_coba.py) | Prosedural | Koneksi, `GUIDED`, *arm*, *takeoff*, 3 *waypoint* berbasis iterasi tetap (100 publish/titik) | Prototipe awal (tanpa feedback posisi, tanpa *yaw*, tanpa *velocity*, tanpa *auto-land*) |
| [`lw1_final.py`](lw_motion_pkg/scripts/lw1_final.py) | OOP (`MAVROSNode`) | Feedback jarak Euclidean, kontrol *yaw*, kontrol kecepatan, parameter ROS, *failsafe landing* | **Script utama** yang direkomendasikan untuk dijalankan |

## Parameter ROS

| Parameter | Default | Deskripsi |
| :--- | :---: | :--- |
| `~takeoff_altitude` | `5.0` | Target ketinggian *takeoff* dan *waypoint* (meter) |
| `~waypoint_distance` | `5.0` | Jarak sisi pola *waypoint* pada sumbu X/Y (meter) |

## Topic & Service MAVROS

| Nama | Jenis | Tipe Message / Service | Fungsi |
| :--- | :--- | :--- | :--- |
| `mavros/state` | Subscriber | `mavros_msgs/State` | Memantau status koneksi FCU dan *arming* |
| `mavros/local_position/pose` | Subscriber | `geometry_msgs/PoseStamped` | Feedback posisi lokal (X, Y, Z) untuk perhitungan jarak Euclidean |
| `mavros/setpoint_position/local` | Publisher | `geometry_msgs/PoseStamped` | Mengirim target posisi lokal dan orientasi *yaw* |
| `mavros/setpoint_velocity/cmd_vel_unstamped` | Publisher | `geometry_msgs/Twist` | Mengirim perintah kecepatan linear (m/s) |
| `mavros/set_mode` | Service | `mavros_msgs/SetMode` | Mengubah mode terbang ke `GUIDED` |
| `mavros/cmd/arming` | Service | `mavros_msgs/CommandBool` | Mengaktifkan motor drone (*arming*) |
| `mavros/cmd/takeoff` | Service | `mavros_msgs/CommandTOL` | Lepas landas otomatis ke ketinggian target |
| `mavros/cmd/land` | Service | `mavros_msgs/CommandTOL` | Pendaratan otomatis sebagai *failsafe* saat shutdown |

## Struktur Direktori

```text
LW-Motion-25-26/
├── .gitignore
├── README.md
├── docs/
│   └── LaprakLW1.md            # Laporan praktikum LW1 (hasil eksplorasi, analisis, log uji)
└── lw_motion_pkg/              # ROS 1 Catkin package
    ├── CMakeLists.txt
    ├── package.xml
    └── scripts/
        ├── lw1_coba.py         # Prototipe awal (prosedural)
        └── lw1_final.py        # Script misi utama (OOP)
```

## Cara Menjalankan

### Prasyarat

- **ROS 1** (Catkin workspace sudah diinisialisasi, misal `~/catkin_ws`)
- **MAVROS** & `mavros_msgs`
- **Simulator SITL** ArduPilot/PX4 (misal `iq_sim` dengan Gazebo)
- Paket ROS `geometry_msgs`, `nav_msgs`, `tf`, `tf2_geometry_msgs`

### Langkah Eksekusi

1. **Clone repositori ke dalam `src` workspace Catkin:**
   ```bash
   cd ~/catkin_ws/src
   git clone https://github.com/boasvanjosep/LW-Motion-25-26.git
   ```

2. **Pastikan script memiliki izin eksekusi:**
   ```bash
   chmod +x ~/catkin_ws/src/LW-Motion-25-26/lw_motion_pkg/scripts/*.py
   ```

3. **Build dan source workspace:**
   ```bash
   cd ~/catkin_ws
   catkin_make
   source devel/setup.bash
   ```

4. **Jalankan simulator SITL dan MAVROS** (sesuaikan dengan launch file simulator yang digunakan):
   ```bash
   roslaunch iq_sim runway.launch
   ```

5. **Jalankan node misi utama** di terminal baru (pastikan workspace sudah di-*source*):
   ```bash
   source ~/catkin_ws/devel/setup.bash
   rosrun lw_motion_pkg lw1_final.py
   ```

   Contoh menjalankan dengan parameter kustom:
   ```bash
   rosrun lw_motion_pkg lw1_final.py _takeoff_altitude:=4.0 _waypoint_distance:=3.0
   ```

6. Tekan `Ctrl+C` untuk menghentikan misi; node akan memicu prosedur *failsafe auto-landing*.

## Laporan Praktikum

Dokumentasi lengkap yang mencakup hasil eksplorasi source code plugin MAVROS, analisis mekanisme kontrol, kelebihan & keterbatasan, log pengujian terminal, serta kesimpulan tersedia di:

- [`docs/LaprakLW1.md`](docs/LaprakLW1.md)

## Lisensi & Atribusi

- **Penulis:** Fristian Boas (`boasvanjosep`) — Divisi Programming Motion Drone, **Robotiik Quadcopter Team**
- **Lisensi:** Belum ditentukan (`TODO` di [`package.xml`](lw_motion_pkg/package.xml)). Silakan hubungi penulis atau tim asal sebelum penggunaan kembali di luar keperluan pembelajaran.
