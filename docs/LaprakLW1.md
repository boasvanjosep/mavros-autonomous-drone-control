# Laporan Praktikum LW1 — Implementasi Kontrol Gerak Drone dengan MAVROS

**Package:** `lw_motion_pkg`  
**Platform:** ROS 1, MAVROS, SITL (ArduPilot/PX4)  
**Penulis:** Fristian Boas — Robotiik Quadcopter Team (Divisi Programming Motion Drone)

---

## 1. Deskripsi Singkat

Script ini berfungsi untuk mengontrol pergerakan drone otonom pada simulator SITL menggunakan protokol MAVROS sebagai jembatan komunikasi antara ROS dan ArduPilot/PX4. Kode dirancang dengan struktur *Object-Oriented Programming* (OOP) agar kontrol posisi dan kecepatan lebih terorganisir serta dilengkapi fitur keamanan berupa pendaratan otomatis saat program dihentikan.

Alur kerja script dimulai dari inisialisasi node dan pengecekan koneksi ke *Flight Control Unit* (FCU). Setelah terkoneksi, script mengubah mode terbang drone menjadi `GUIDED` dan melakukan *arming* motor, lalu melakukan *takeoff* secara otomatis hingga mencapai ketinggian target 5 meter.

Setelah stabil di udara, drone mengeksekusi misi *waypoint* menuju koordinat yang telah ditentukan menggunakan kontrol posisi (`setpoint_position`). Pada setiap titik tujuan, script mengecek jarak (*Euclidean Distance*) untuk memastikan drone sudah mencapai target sebelum melanjutkan ke misi berikutnya. Terakhir, drone melakukan pergerakan berbasis kecepatan (`setpoint_velocity`) sebelum memasuki kondisi *hover* (diam di posisi akhir).

---

## 2. Hasil Eksplorasi MAVROS

Eksplorasi dilakukan langsung pada source code plugin MAVROS (`roscd mavros/src/plugins`) untuk memetakan *topic*, *message*, dan *service* yang tersedia.

### 2a. Plugin yang Dieksplorasi

| No | Nama File Plugin | Topic / Service yang Ditemukan | Catatan |
| :---: | :--- | :--- | :--- |
| 1 | `sys_status.cpp` | Topic: `mavros/state` | Mengecek status koneksi ke FCU dan status *arming* |
| 2 | `setpoint_pose.cpp` | Topic: `mavros/setpoint_position/local` | Mengirim target koordinat lokal `(x, y, z)` dan orientasi |
| 3 | `setpoint_velocity.cpp` | Topic: `mavros/setpoint_velocity/cmd_vel_unstamped` | Mengirim perintah gerak berbasis kecepatan |
| 4 | `command.cpp` | Service: `mavros/cmd/arming`, `takeoff`, & `land` | Perintah berbasis *service* (eksekusi satu kali) |
| 5 | `sys_mode.cpp` | Service: `mavros/set_mode` | Mengubah mode terbang drone |

### 2b. Tabel Topic / Message / Service

| Nama Topic / Service | Tipe Message / Srv | Fungsi | Alasan Dipilih |
| :--- | :--- | :--- | :--- |
| `mavros/state` | `mavros_msgs/State` | Mengecek status koneksi dan mode drone | Memastikan drone sudah terhubung ke FCU dan motor sudah *armed* |
| `mavros/local_position/pose` | `geometry_msgs/PoseStamped` | Memberi data posisi asli drone secara *real-time* | Data feedback `(X, Y, Z)` untuk menghitung jarak Euclidean ke target |
| `mavros/setpoint_position/local` | `geometry_msgs/PoseStamped` | Mengirim target koordinat dan orientasi ke drone | Kontrol posisi yang mendukung input orientasi *yaw* |
| `mavros/setpoint_velocity/cmd_vel_unstamped` | `geometry_msgs/Twist` | Mengirim perintah gerak berdasarkan kecepatan (m/s) | Kontrol gerak berbasis kecepatan linear |
| `mavros/set_mode` | `mavros_msgs/SetMode` | Mengubah mode terbang drone secara *remote* | Berpindah ke mode `GUIDED` agar drone dapat dikontrol script |
| `mavros/cmd/arming` | `mavros_msgs/CommandBool` | Mengaktifkan atau mematikan motor drone | Menyalakan motor drone sebelum *takeoff* |
| `mavros/cmd/takeoff` | `mavros_msgs/CommandTOL` | Memerintahkan drone lepas landas otomatis | *Takeoff* ke ketinggian target secara stabil |
| `mavros/cmd/land` | `mavros_msgs/CommandTOL` | Memerintahkan drone mendarat otomatis | Prosedur keamanan (*failsafe*) saat program dihentikan melalui `shutdown_handler` |

---

## 3. Penjelasan Mekanisme Kontrol yang Dipilih

### 3a. Topic Perintah Gerak

Script menggunakan topic `mavros/setpoint_position/local` untuk kontrol posisi dan `mavros/setpoint_velocity/cmd_vel_unstamped` untuk kontrol kecepatan. Topic posisi dipilih karena paling stabil untuk navigasi *waypoint*, sedangkan topic kecepatan dipilih untuk kontrol gerak berbasis kecepatan linear.

### 3b. Message Type dan Field Penting

Message type yang digunakan adalah `geometry_msgs/PoseStamped` untuk kontrol posisi dan `geometry_msgs/Twist` untuk kontrol kecepatan. Field-field penting yang digunakan antara lain:

1. **`pose.position` (`x`, `y`, `z`):** Berisi target koordinat lokal dalam satuan meter untuk menentukan titik tujuan drone.
2. **`pose.orientation` (`x`, `y`, `z`, `w`):** Berisi data orientasi dalam format *Quaternion* agar drone dapat mengatur sudut hadap (*yaw*) sesuai target.
3. **`linear.x`, `linear.y`, `linear.z`:** Digunakan pada pesan `Twist` untuk mengatur kecepatan gerak linear drone dalam satuan m/s.
4. **`header.stamp`:** Penanda waktu (*timestamp*) pada pesan `PoseStamped` untuk menandakan kebaruan data yang dikirim ke FCU *(catatan: pada revisi akhir `lw1_final.py`, field ini belum diisi secara eksplisit dan dapat ditambahkan bila dibutuhkan oleh controller/PX4).*

### 3c. Penggunaan `type_mask`

Script tidak menggunakan `type_mask` secara eksplisit karena kontrol posisi dilakukan langsung melalui `geometry_msgs/PoseStamped` (bukan `mavros_msgs/PositionTarget`), yang secara bawaan mengarahkan drone ke koordinat target tanpa perlu mengabaikan bit kecepatan secara manual.

### 3d. Basis Kontrol dan Konsekuensinya

Pendekatan kontrol yang digunakan bersifat campuran (**posisi** dan **kecepatan**). Kontrol posisi membuat pergerakan drone lebih presisi menuju titik koordinat tertentu, sedangkan kontrol kecepatan memberikan pergerakan yang lebih dinamis namun lebih sulit untuk berhenti tepat di satu titik tanpa feedback posisi.

---

## 4. Analisis Kelebihan & Keterbatasan

### 4a. Kelebihan

Kelebihan utama dari pendekatan kombinasi posisi dan kecepatan ini adalah stabilitas serta akurasi navigasi yang baik. Dengan kontrol posisi (`PoseStamped`) dan pengecekan jarak Euclidean sebagai feedback, drone dapat mencapai koordinat *waypoint* dengan presisi. Selain itu, penggunaan class (OOP) membuat kode lebih modular dan mudah dikembangkan, termasuk untuk integrasi fitur keamanan *auto-landing* saat program dihentikan.

### 4b. Keterbatasan dan Risiko

Keterbatasan kontrol posisi adalah pergerakan drone yang cenderung kurang luwes (terpatah-patah) karena drone harus melambat dan memastikan target koordinat tercapai sebelum berpindah ke perintah berikutnya. Selain itu, terdapat risiko drone terjebak (*stuck*) di dalam loop apabila nilai toleransi jarak diset terlalu kecil (misalnya di bawah `0.1 m`), terutama jika terjadi gangguan sensor atau kondisi lingkungan yang membuat posisi sulit stabil.

### 4c. Kondisi Operasional yang Paling Sesuai

Pendekatan ini paling sesuai untuk misi otonom yang menuntut akurasi lokasi tinggi, seperti pengiriman barang (*delivery*) atau inspeksi area spesifik di mana drone harus berada tepat di atas objek tertentu. Kondisi idealnya adalah area dengan gangguan angin minimal (indoor atau cuaca tenang) karena kontrol posisi sangat bergantung pada stabilitas data GPS / *Local Position*.

---

## 5. Cara Menjalankan

```bash
# 1. Masuk ke folder src pada workspace ROS dan clone repositori
cd ~/catkin_ws/src
git clone https://github.com/boasvanjosep/LW-Motion-25-26.git

# 2. Beri permission executable pada script Python
chmod +x ~/catkin_ws/src/LW-Motion-25-26/lw_motion_pkg/scripts/*.py

# 3. Build workspace untuk mendaftarkan package
cd ~/catkin_ws && catkin_make

# 4. Source workspace agar environment ROS mengenali package
source devel/setup.bash

# 5. Jalankan simulator SITL dan MAVROS (sesuaikan launch file simulator)
roslaunch iq_sim runway.launch

# 6. Di terminal baru, source workspace lalu jalankan node misi
source ~/catkin_ws/devel/setup.bash
rosrun lw_motion_pkg lw1_final.py
```

> **Catatan:** Pastikan file Python berada di dalam folder `lw_motion_pkg/scripts/` dan sudah diberi izin eksekusi (`chmod +x`) agar dapat ditemukan oleh perintah `rosrun`.

---

## 6. Log Output & Hasil Pengujian

### 6a. Koneksi FCU Berhasil

<img width="1920" height="1200" alt="Koneksi FCU Berhasil" src="https://github.com/user-attachments/assets/3b90e9d9-0a9f-484e-8c25-01a8914642d4" />

### 6b. Proses Arming & Takeoff

<img width="1920" height="1200" alt="Proses Arming dan Takeoff" src="https://github.com/user-attachments/assets/88193bae-9a3d-41a4-8395-f88a228a8c69" />

### 6c. Eksekusi Waypoint & Hover

<img width="1920" height="1200" alt="Eksekusi Waypoint dan Hover" src="https://github.com/user-attachments/assets/d83c5f64-fa82-4621-8ac6-85b310fdb20e" />

### 6d. Log Terminal Pengujian

> *Catatan: Log di bawah ini diambil dari sesi pengujian sebelumnya sebelum penyederhanaan teks log dan penyesuaian urutan waypoint/kecepatan pada versi akhir `lw1_final.py`.*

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

## 7. Kesimpulan

Melalui praktikum ini, kontrol gerak otonom pada drone berhasil diimplementasikan menggunakan integrasi ROS 1 dan MAVROS. Poin utama yang dipelajari:

- **Integrasi Sistem:** Memahami alur interaksi script Python dengan *Flight Control Unit* (FCU) melalui protokol MAVLink yang dijembatani MAVROS.
- **Mekanisme Kontrol:** Memahami perbedaan penerapan kontrol posisi (`PoseStamped`) untuk navigasi *waypoint* presisi dan kontrol kecepatan (`Twist`) untuk pergerakan dinamis.
- **Feedback Loop:** Memahami pentingnya data sensor posisi lokal sebagai feedback agar perintah program sinkron dengan pergerakan drone di simulator.

### Kesulitan yang Ditemui

Tantangan terbesar adalah memahami alur kerja MAVROS dengan kurva pembelajaran yang cukup curam. Eksplorasi manual pada **MAVROS Wiki**, **rospy Wiki**, serta file plugin `.cpp` diperlukan untuk memastikan topic dan service yang tepat. Selain itu, konversi logika koordinat Kartesius ke format *Quaternion* dan sinkronisasi antara node ROS dan FCU membutuhkan ketelitian serta beberapa kali *trial-error* di simulator.

### Cara Mengatasinya

Kendala diatasi melalui studi dokumentasi resmi dan forum komunitas drone, dilanjutkan *debugging* bertahap mulai dari pengecekan koneksi `state`, perintah *takeoff* sederhana, hingga navigasi *waypoint* lengkap. Penerapan pendekatan OOP membantu membungkus fungsi MAVROS agar lebih modular, mudah dipelihara, dan minim kesalahan saat eksekusi misi.
