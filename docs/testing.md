# Hasil Pengujian & Catatan Pengembangan

Dokumen ini memuat bukti pengujian simulasi pada SITL, log eksekusi terminal, serta catatan teknis selama pengembangan node `lw_motion_pkg`.

## 1. Tangkapan Layar Simulasi

### Koneksi FCU Berhasil

<img width="1920" height="1200" alt="Koneksi FCU Berhasil" src="https://github.com/user-attachments/assets/3b90e9d9-0a9f-484e-8c25-01a8914642d4" />

### Proses Arming & Takeoff

<img width="1920" height="1200" alt="Proses Arming dan Takeoff" src="https://github.com/user-attachments/assets/88193bae-9a3d-41a4-8395-f88a228a8c69" />

### Eksekusi Waypoint & Hover

<img width="1920" height="1200" alt="Eksekusi Waypoint dan Hover" src="https://github.com/user-attachments/assets/d83c5f64-fa82-4621-8ac6-85b310fdb20e" />

> **Catatan:** Apabila tautan gambar di atas tidak tampil pada mode akses publik/incognito, unggah ulang tangkapan layar secara lokal ke folder `docs/images/` lalu perbarui path gambarnya.

---

## 2. Log Terminal Pengujian

> *Catatan: Log di bawah ini direkam dari sesi pengujian awal sebelum penyederhanaan teks log serta penyesuaian urutan waypoint dan parameter kecepatan pada versi akhir [`lw1_final.py`](../lw_motion_pkg/scripts/lw1_final.py).*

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

### Tahapan yang Terverifikasi

| Tahap | Perilaku yang Diamati |
| :--- | :--- |
| Koneksi FCU | Node menunggu `mavros/state` hingga `connected = True` |
| Mode & Arming | Pergantian mode ke `GUIDED` diikuti aktivasi motor (*armed*) |
| Takeoff | Drone lepas landas menuju ketinggian target `5.0 m` |
| Waypoint | Error posisi mencapai `0.05 m` dan `0.12 m` (di bawah toleransi) |
| Velocity Move | Perintah kecepatan linear dieksekusi selama durasi yang ditetapkan |
| Failsafe Shutdown | Sinyal `Ctrl+C` memicu `shutdown_handler()` untuk perintah *landing* |

---

## 3. Catatan Pengembangan & Troubleshooting

Beberapa poin teknis yang menjadi pelajaran utama selama proses implementasi:

- **Eksplorasi source code plugin MAVROS:** Dokumentasi umum tidak selalu langsung menunjukkan nama topic/service yang kompatibel. Memeriksa langsung file `.cpp` di `mavros/src/plugins` membantu memastikan tipe pesan dan perilaku setiap plugin.
- **Konversi orientasi Kartesius → Quaternion:** Pengaturan arah hadap (*yaw*) pada `PoseStamped` harus dikonversi ke format *Quaternion* menggunakan `tf.transformations.quaternion_from_euler()` (dalam radian).
- **Sinkronisasi ROS ↔ FCU:** Pengembangan dilakukan bertahap — dimulai dari pengecekan koneksi `state`, perintah *takeoff* dasar, hingga rangkaian *waypoint*, *velocity*, dan *failsafe*.
- **Penempatan & izin script ROS:** Pastikan script Python berada di dalam `lw_motion_pkg/scripts/` dan memiliki izin eksekusi (`chmod +x`) agar dikenali oleh `rosrun`.
