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

## Gəzinti + kamera + idarə (`go2_brain/wander.py`)

Robot təsadüfi gəzir (Go2-nin öz LiDAR-ı ilə maneələrdən qaçır) və ya əlini qaldıran insanı izləyir (RealSense kamera);
eyni anda telefondan/PC-dən və ya pultla idarə olunur. Panel bir səhifədir: yuxarıda kamera (rəng + dərinlik,
aşkarlanan insanlar), altında yan-yana LiDAR radarı (LiDAR qırmızı, kamera maneələri narıncı) və LiDAR xəritəsi,
sonra joystik. Görüntü yalnız səhifə görünəndə axır.

Gəzinti və izləmə eyni anda işləmir (biri açılanda o biri bağlanır).
Kamera qoşulmayıbsa proqram yenə işləyir (yalnız LiDAR, izləməsiz). Kamera maneə nöqtələri LiDAR-a əlavə olunur
(paneldə söndürmək olar, və ya `--no-cam-obstacles`); kameranı ümumiyyətlə açmamaq: `--no-camera`.

```bash
cd ~/free_go2/go2_brain
./run_wander.sh            # işə sal (gəzinti bağlı) -> brauzerdə http://<jetson-ip>:8080
./run_wander.sh --auto     # açılan kimi gəzintiyə başla
./run_wander.sh --dry-run  # sınaq: robota hərəkət əmri getmir
./run_wander.sh stop       # dayandır
```

- Joystik / klaviatura (W/S/A/D, Q/E) ilə idarəni ələ al; buraxanda 3 s sonra gəzinti davam edir.
- Pulta toxunan kimi proqram əmr göndərmir, idarə pultdadır; pult buraxılandan 3 s sonra gəzinti davam edir.
- `Space` = STOP (gəzinti və izləmə bağlanır), `G` = gəzinti aç/bağla, `T` = izləmə aç/bağla.
- İzləmə: əlini ~1 s qaldır -> robot 1.5 m məsafədə izləyir; iki əlini 1 s qaldır -> buraxır; kamera datası 0.5 s
  gəlməsə dayanır. Sürəti "Gəzinti / izləmə" sürgüsüdür.
- Parametrlər: `--speed 0.3 --manual-speed 0.5 --resume-after 3 --no-pauses --need-panel`,
  kamera: `--follow-dist 1.5 --model models/yolov8n-pose.engine --cam-height --cam-x 0.30` (`python3 wander.py --help`).
- Robotsuz sınaq (PC-də): `python3 wander.py --sim --auto` (`--sim-scene tight` - dar otaq: 0.75 m qapı, 0.9 m dəhliz).
  Paneldə yuxarıdan xəritə: robotun yolu, titrəmə (bənövşəyi) və toqquşma (qırmızı) yerləri.
- Gəzinti planlayıcısı (`nav.Wanderer`): hər 100 ms-də ~65 qövs robotun düzbucaqlı gövdəsi ilə 1.2 m+ irəli
  yoxlanılır (künclər də), dar keçidlərdən keçir; yerində dönmə tərəfi robot 0.4 m uzaqlaşana qədər dəyişmir.
- Dalan: robot irəli əmr alıb 2 s tərpənmirsə (və ya dönməyə yer yoxdursa) gəldiyi izlə geri çəkilir (LiDAR arxanı
  görmür - arxa maneələr son 15 s-in yaddaşından), dönməyə yer olanda dönür və 20 s / 1 m dalana tərəf getmir.
  Sınaq: `python3 wander.py --sim --auto --sim-scene deadend`.
- **gridnav.py (2026-12-15-dən əsas planlayıcı):** odometriya çərçivəsində 5 sm-lik davamlı xəritə (küy süzülür:
  xana yalnız təkrar nöqtələrlə maneə olur, LiDAR arxasını görəndə silinir; döşəmə müstəvisi dayanıqlı
  uyğunlaşdırılır; LiDAR-ın düz altındakı yalançı "rampa" nöqtələri atılır). Go2-nin real forması: gövdə+baş ±0.10 m,
  ayaqlar ±0.165 m, arxa dizlər -0.39 m-ə qədər. Hədəf: ətrafında dönməyə yer olan (≥0.45 m), əlçatan, az gedilmiş
  yer; yol maneələrdən uzaq keçir (Dijkstra), DWA onu izləyir. Dalana (dönmək olmayan dar cib) hədəf seçilmir;
  geri getmək yalnız son çarə. Xəritə paneldə görünür (/api/map.png), hər 30 s `maps/last.npz`-ə yazılır,
  növbəti açılışda yer uyğun gəlsə istifadə olunur (`--fresh-map` - təzədən). Poza yoxdursa köhnə nav.Wanderer işləyir.
- **Tor xəritə + yol planlaması (`gridnav.py`, odometriya - LiDAR pozası - olduqda istifadə olunur):**
  - 5 sm-lik xanalarla davamlı xəritə (odometriya çərçivəsində). Xana bir neçə kadrda təsdiqlənəndə maneə olur,
    yalnız LiDAR onun arxasını görəndə silinir - sərhədlər titrəmir; arxadakı maneələr yadda qalır.
    Döşəmə hündürlüyü hər 25 sm-lik sahənin ən aşağı nöqtələrindən; LiDAR-ın düz altındakı döşəmə (şüa dik
    aşağıdır, xəta böyükdür) üçün hündürlük həddi yüksəkdir.
  - Gövdə forması ölçülüb (bud 0.72, diz -1.52 rad): gövdə+baş ±0.10 m (-0.24..+0.33), ön ayaqlar
    0..+0.28, arxa ayaqlar -0.39..-0.11 (arxa dizlər arxaya çıxır), en ±0.165. Bütün yoxlamalar bu forma iledir.
  - Hədəf: ətrafında yerində dönməyə yer olan (≥0.45 m), əlçatan, az gedilmiş xana. Yol (Dijkstra) maneələrdən
    ~0.65 m uzaq qalmağa çalışır - künclərə geniş qövslə girir. Dar cibə (dalana) hədəf seçilmir -> ora girmir.
    Geri getmək ağır cərimə ilə yalnız son çarədir.
  - Xəritə `maps/last.npz`-ə yazılır (30 s-dən bir); proqram yenidən açılanda robot eyni yerdədirsə davam
    edir, deyilsə (robot yenidən yüklənib) arxivə gedir. Paneldə "Xəritə" kartı və "Xəritəni sil" düyməsi.
    `--fresh-map` - köhnəni yükləmə. Hələ yoxdur: sürüşmə düzəlişi / yenidən yükləmədən sonra yerini tapma.
  - Simulyasiya testi: `python3 wander.py --sim --auto --sim-scene deadend` (dalanlara girmir).
- Go2-nin daxili maneə qaçması (ObstaclesAvoid) wander.py işləyərkən SÖNDÜRÜLÜR (o, ~0.3 m-də irəli və geri
  hərəkəti bloklayır, robot dalandan çıxa bilmirdi); proqram dayananda əvvəlki vəziyyət bərpa olunur.
  Söndürməmək üçün: `./run_wander.sh --keep-builtin-avoid`.
