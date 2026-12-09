# Go2 EDU + RealSense vizualizasiya

`realsense_viewer.py` Jetson-da işləyir və bir pəncərədə 4 panel göstərir:

| RGB görüntü + məsafə ölçmə | Dərinlik xəritəsi (rənglənmiş) |
|---|---|
| **Lokal maneə xəritəsi** (yuxarıdan baxış) | **Qlobal xəritə** (Go2 odometriyası ilə) |

## Quraşdırma (Jetson)

```bash
sudo apt install python3-opencv python3-numpy
pip3 install pyrealsense2        # aarch64 wheel yoxdursa librealsense-i mənbədən qur:
#   cmake .. -DBUILD_PYTHON_BINDINGS=true -DFORCE_RSUSB_BACKEND=true -DPYTHON_EXECUTABLE=$(which python3)
# Qlobal xəritə üçün (istəyə bağlı):
#   git clone https://github.com/unitreerobotics/unitree_sdk2_python && pip3 install -e unitree_sdk2_python
```

Yoxlama: `rs-enumerate-devices` kameranı göstərməlidir.

## İşə salma

```bash
# Jetson-a monitor qoşulubsa:
python3 realsense_viewer.py

# Ekransız (SSH ilə) — brauzerdə http://<jetson-ip>:8080 aç:
python3 realsense_viewer.py --no-gui --web

# Go2 odometriyası ilə qlobal xəritə (interfeys robota baxan şəbəkə kartıdır):
python3 realsense_viewer.py --web --go2-iface eth0

# D435i / D455 IMU məlumatı ilə:
python3 realsense_viewer.py --imu
```

## Kamera montajını kalibrlə

Xəritənin düzgün olması üçün bunları real montaja uyğun ver:

- `--cam-height 0.30` — kameranın yerdən hündürlüyü (m)
- `--cam-pitch 0` — kamera aşağı əyilibsə, dərəcə ilə (məs. `15`)
- `--cam-x 0.30` — kameranın gövdə mərkəzindən irəli məsafəsi (m)

Yoxlamaq üçün: robotu boş döşəməyə qoy. Lokal xəritədə hər şey **yaşıl** olmalıdır.
Döşəmə qırmızı görünürsə, `--cam-height` və ya `--cam-pitch` səhvdir.

Maneə hündürlük aralığı: `--obs-min-h 0.08 --obs-max-h 0.80`.

## Düymələr

`q`/`ESC` çıxış · `s` snapshot (`snapshots/`) · `r` qlobal xəritəni sıfırla · sol klik — nöqtənin məsafəsi
