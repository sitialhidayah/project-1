# 🚤 ASV Sim — Simulasi Kapal Otonom KKI 2026

Simulasi **ROS 2 Jazzy + Gazebo Harmonic + RViz** untuk misi ASV (*Autonomous Surface Vehicle*)
pada lapangan 30 × 30 m sesuai Panduan KKI 2026. Robot melewati 10 gerbang bola merah-hijau,
memotret dua kotak (hijau dan biru), lalu docking ke 3 bola biru.

> Catatan: robot di simulasi ini **beroda diferensial (darat)**, bukan kapal sungguhan.
> Foto "bawah air" disimulasikan sebagai kotak biru di lantai.

![Jalur A* pada lapangan](docs/images/jalur_astar.png)

*Gambar: lapangan, 10 gerbang, 2 kotak, dermaga, dan jalur oranye hasil planner A\*.*

---

## 📑 Daftar Isi
1. [Misi yang disimulasikan](#-misi-yang-disimulasikan)
2. [Fitur](#-fitur)
3. [Kebutuhan sistem](#-kebutuhan-sistem)
4. [Instalasi dan cara menjalankan](#-instalasi-dan-cara-menjalankan)
5. [Cara kerja sistem](#-cara-kerja-sistem)
6. [Struktur folder](#-struktur-folder)
7. [Tampilan RViz dan topik ROS](#-tampilan-rviz-dan-topik-ros)
8. [Hasil uji](#-hasil-uji)
9. [Mengubah layout lapangan](#-mengubah-layout-lapangan)
10. [Troubleshooting](#-troubleshooting)
11. [Batasan](#-batasan)

---

## 🎯 Misi yang disimulasikan

| No | Tugas | Keterangan |
|----|-------|------------|
| 1 | Start di dermaga | Robot mulai di atas dermaga, menghadap utara |
| 2 | Lewati 10 gerbang | Setiap gerbang = 1 bola hijau + 1 bola merah, lebar 2 m |
| 3 | Foto kotak biru dan hijau | Berhenti di titik foto, menghadap kotak, memusatkan kotak di kamera, lalu jepret |
| 4 | Docking | Sejajarkan dengan dermaga, maju pelan sampai moncong menempel 3 bola biru |

Penilaian otomatis (`scorer_node`) mengikuti rumus Panduan KKI 2026:

- Jika `NM = 20`: `Total = 100 × ((2·NM − P) / NT) + IM + DC`
- Jika `NM < 20`: `Total = 10 × ((2·NM − P) / 900)`

`P` = 5 poin per pelanggaran (sentuhan), `NT` = waktu misi (detik). Nilai `NM` parsial hanyalah perkiraan.

## ✨ Fitur

- Lapangan 30 × 30 m lengkap (garis batas, grid 5 m, label koordinat, bola, kotak, dermaga) di Gazebo
- **Path planning otomatis**: peta biaya + A\* + penghalusan jalur (bukan jalur tulis tangan)
- Pengendali **pure pursuit** untuk mengikuti jalur
- **Deteksi warna HSV** (OpenCV) untuk memotret kotak
- **Juri virtual**: hitung sentuhan, gerbang terlewati, docking, dan skor
- Visualisasi lengkap di RViz (peta biaya, jalur, jejak, kamera, foto hasil)
- Tes offline tanpa Gazebo (`tools/route_check.py`)

## 💻 Kebutuhan sistem

- **Ubuntu 24.04** (satu-satunya yang resmi untuk ROS 2 Jazzy)
- ROS 2 Jazzy, Gazebo Harmonic (via `ros-jazzy-ros-gz`), RViz2
- Python 3 dengan `numpy` dan `opencv`

## 🚀 Instalasi dan cara menjalankan

```bash
# 1. Pasang ROS 2 Jazzy (ikuti https://docs.ros.org/en/jazzy/Installation.html), lalu:
sudo apt install ros-jazzy-ros-gz ros-jazzy-rviz2 ros-jazzy-tf2-ros-py \
                 python3-opencv python3-colcon-common-extensions

# 2. Ambil kode ke workspace
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/sitialhidayah/project-1.git asv_sim

# 3. Build
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select asv_sim --symlink-install
source install/setup.bash

# 4. Jalankan simulasi
ros2 launch asv_sim sim.launch.py
```

Opsi launch:

| Opsi | Fungsi |
|------|--------|
| `rviz:=false` | Tanpa RViz |
| `gui:=false` | Tanpa jendela Gazebo (headless) |
| `imaging_order:=green,blue` | Foto kotak hijau dulu (default `blue,green`) |

Foto hasil jepretan tersimpan di `~/asv_captures/`.

## 🧠 Cara kerja sistem

```
 layout.py ──► titik wajib misi ──► Planner (peta biaya + A*) ──► jalur global
                                                                      │
 Gazebo ──► /asv/pose (posisi) ──► mission_node (pure pursuit) ──► /cmd_vel ──► Gazebo
     │                                  ▲
     └──► /camera/image_raw ──► vision.py (deteksi warna)
                                        │
                      scorer_node ◄── /asv/status, /asv/pose ──► /asv/score
```

**Path planning** (`planner.py`):
1. **Titik wajib** (`layout.build_route`): titik sebelum dan di tengah tiap gerbang, titik foto kotak, titik sejajar dermaga.
2. **Peta biaya** resolusi 10 cm per sel. Bola, kotak, dermaga, dan tepi lapangan dianggap rintangan, digemukkan sebesar radius robot (0,50 m). Biaya naik dekat rintangan, sehingga jalur condong ke tengah gerbang.
3. **A\*** 8 arah antar titik wajib, lalu *shortcut* garis-pandang, penghalusan Chaikin, dan resample tiap 15 cm.

**Kontrol** (`core.py`, `mission_node.py`): pure pursuit dengan titik kejar 0,8 m. Kecepatan turun hanya di titik berhenti (foto dan dermaga).

**Foto**: robot berhenti di titik foto, berputar menghadap kotak, memusatkan kotak di gambar, lalu menjepret.

**Docking**: robot menyejajarkan diri, lalu maju pelan sampai moncong menempel 3 bola biru.

**Frame koordinat**: frame `map` berpusat di tengah lapangan, x ke timur, y ke utara, rentang −15 sampai +15 m.

## 📁 Struktur folder

```
asv_sim/
├── asv_sim/
│   ├── layout.py          # Koordinat semua objek lapangan dan titik wajib misi
│   ├── planner.py         # Peta biaya dan A*
│   ├── core.py            # Pure pursuit dan fungsi geometri
│   ├── mission_node.py    # State machine misi (jalan, foto, docking)
│   ├── vision.py          # Deteksi warna HSV (OpenCV)
│   ├── scorer_node.py     # Juri virtual dan perhitungan skor
│   ├── viz_node.py        # Marker dan peta biaya untuk RViz
│   └── generate_world.py  # Pembuat file dunia Gazebo (.sdf)
├── launch/sim.launch.py   # Menjalankan semua node
├── worlds/asv_field.sdf   # Dunia Gazebo hasil generate
├── rviz/asv.rviz          # Konfigurasi RViz
├── tools/route_check.py   # Tes planner tanpa Gazebo
├── docs/images/           # Gambar dokumentasi
├── package.xml, setup.py, setup.cfg
└── README.md
```

## 📊 Tampilan RViz dan topik ROS

| Tampilan | Topik |
|---|---|
| Peta biaya (merah = tidak boleh dilewati) | `/asv/costmap` |
| Jalur A\* (hijau) | `/asv/global_path` |
| Jejak robot (oranye) | `/asv/trail` |
| Titik kejar pure pursuit (magenta) | `/asv/lookahead` |
| Lapangan, bola, kotak, label | `/asv/field_markers` |
| Kamera live + kotak deteksi | `/asv/debug_image` |
| Foto kotak hijau / biru | `/asv/surface_image`, `/asv/underwater_image` |

Topik lain: `/cmd_vel`, `/odom`, `/asv/pose` (ground truth), `/camera/image_raw`, `/asv/status`, `/asv/score`.

## ✅ Hasil uji

Diuji dengan `python3 tools/route_check.py` (robot kinematik, tanpa Gazebo):

| Urutan foto | Waktu misi | Jarak tempuh | Gerbang | Jarak terdekat ke objek | Kontak |
|---|---|---|---|---|---|
| biru → hijau (default) | ±121 s | 74 m | 10/10 | 0,43 m | Tidak ada |
| hijau → biru | ±129 s | 79 m | 10/10 | 0,26 m (kotak biru) | Tidak ada |

### Tampilan simulasi

![Simulasi di Gazebo (kiri) dan RViz (kanan)](docs/images/simulasi.png)

*Gazebo (kiri) dan RViz (kanan). Robot sudah memotret kotak biru dan hijau, jalur A\* berwarna oranye.*

## 🗺️ Mengubah layout lapangan

Semua koordinat ada di `asv_sim/layout.py` (hasil ukur dari gambar panduan, jadi **perkiraan**).

```bash
python3 -m asv_sim.generate_world           # buat ulang worlds/asv_field.sdf
colcon build --packages-select asv_sim --symlink-install
python3 tools/route_check.py                # tes planner tanpa Gazebo
```

## 🛠️ Troubleshooting

| Masalah | Solusi |
|---|---|
| Robot diam | `ros2 topic echo /asv/pose --once` dan `gz topic -l \| grep rover`. Jika kosong, cek `child_frame_id` vs `layout.MODEL` |
| Robot berputar/miring/tersangkut | Kurangi `max_*_acceleration` di plugin DiffDrive (`generate_world.py`) |
| RViz kosong | Pastikan `Fixed Frame = map` |
| Kamera hitam / berat | `LIBGL_ALWAYS_SOFTWARE=1 ros2 launch asv_sim sim.launch.py`, atau ganti `ogre2` jadi `ogre` di `generate_world.py` |

## ⚠️ Batasan

- Jalur planner statis (dihitung sekali di awal); posisi rintangan dianggap diketahui dari layout.
- Kontrol memakai pose ground-truth. Di robot asli diganti encoder dan sensor lain (plus koreksi visual gerbang).
- Koordinat objek adalah perkiraan dari gambar panduan.

## 📄 Lisensi

MIT
