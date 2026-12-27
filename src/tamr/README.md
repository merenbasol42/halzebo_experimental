# tamr

Halzebo'nun büyük örneği ve deneme robotu: dikdörtgen gövdeli, iki tahrik ve dört avare tekerlekli, lidarlı,
kameralı ve IMU'lu bir AMR. Halzebo'ya yeni başlıyorsanız önce [ana README](../../README.md)'deki küçük
örneğe bakın. Kurulumu ve derlemesi de [oradadır](../../README.md#büyük-örnek-tamr). Buradaki komutlar repo kökünden,
`source install/setup.bash` yapılmış terminalde çalışır.

Yazılımı, gerçek bir AMR'deki gibi paketlere bölünmüştür:

| Paket | Görevi | Gerçek robotta |
|---|---|---|
| `tamr_description` | Robotun modeli (URDF) | bilgisayarda |
| `tamr_protocol` | MCU ile bilgisayar arasındaki seri port protokolü; iki taraf da bunu derler | ikisinde |
| `tamr_firmware` | Kart kodu, bir Arduino sketch'i: motor denetimi, enkoder, IMU, acil durdurma | MCU'da |
| `tamr_base` | Seri port sürücüsü ve odometri | bilgisayarda |
| `tamr_slam` | Harita çıkarma (slam_toolbox) | bilgisayarda |
| `tamr_navigation` | Haritada konum bulma (AMCL) ve gezinme (Nav2) | bilgisayarda |
| `tamr_bringup` | Hepsini açan `robot.launch.py`, RViz ayarı | bilgisayarda |
| `tamr_teleop` | Klavyeyle sürme | herhangi bir bilgisayarda |
| `tamr_gazebo` | Simülasyon: dünyalar, lidar ve kamera köprüsü, `sim.launch.py` | yok |

```
        Gazebo süreci                                     ROS 2
┌──────────────────────────┐   seri port   ┌─────────────┐ joint_states  ┌──────────┐
│ tamr_firmware (tamr.ino) │◄─────────────►│ base_driver │──────────────►│ odometry │─► odom, tf
│ motor, enkoder, IMU      │ tamr_protocol └─────────────┘ imu/data_raw  └──────────┘      │
└──────────────────────────┘                      ▲ cmd_vel                                ▼
  lidar, kamera ──── ros_gz_bridge ───► scan ─────┼───────────────────────► SLAM / AMCL, Nav2
                                                  └────────────────────────────────┘
```

Gazebo'dan odometri, eklem açısı ya da hız alınmaz ve Gazebo'ya hız komutu verilmez; hepsi seri
porttan geçer. Gerçek robotta değişen yalnızca `port`'un `/dev/ttyACM0` olması ile lidar ve kameranın kendi
sürücüleridir.

## Çalıştırma

Her yeni terminalde önce `source install/setup.bash`.

```bash
ros2 launch tamr_gazebo sim.launch.py             # yalnızca robot
ros2 launch tamr_gazebo sim.launch.py slam:=true  # harita çıkar
ros2 launch tamr_gazebo sim.launch.py nav:=true   # kayıtlı haritada Nav2 ile gez
ros2 launch tamr_gazebo sim.launch.py slam:=true nav:=true  # bilinmeyen yerde gez

ros2 run tamr_teleop teleop.py   # başka bir terminalde: klavyeyle sür
```

**Hedef vermek:** `nav:=true` iken RViz'de "2D Goal Pose" ile. Robot haritanın başlangıç noktasında
değilse önce "2D Pose Estimate" ile yeri gösterilir.

**Haritayı kaydetmek:** SLAM açıkken

```bash
ros2 run nav2_map_server map_saver_cli -f ~/haritam --ros-args -p save_map_timeout:=10.0
ros2 launch tamr_gazebo sim.launch.py nav:=true map:=$HOME/haritam.yaml
```

**Klavye:** açılan pencere seçiliyken robot `W` `A` `S` `D` ile sürülür: tuşlar birlikte basılabilir
(`W`+`A` yay çizer), `Shift` hızlandırır, bırakınca robot durur. Hızlar parametredir:
`--ros-args -p linear:=0.3 -p angular:=0.8`.

**Acil durdurma butonu:** `gz topic -t /tamr/estop -m gz.msgs.Boolean -p 'data: true'` (`false` bırakır).
MCU ayrıca 0.6 saniye komut almazsa robotu kendisi durdurur.

| Launch argümanı | Varsayılan | Açıklama |
|---|---|---|
| `slam` | `false` | `true` ise harita çıkarılır |
| `nav` | `false` | `true` ise Nav2 açılır; `slam` kapalıysa `map`'teki haritada |
| `map` | odanın haritası | Kayıtlı haritanın `.yaml` dosyası |
| `world` | `room` | `src/tamr/tamr_gazebo/worlds` altındaki dünya; oraya eklenen her `.sdf`, yeniden derleyince seçilebilir |
| `headless` | `false` | `true` ise Gazebo arayüzü açılmaz |
| `rviz` | `true` | `false` ise RViz açılmaz |
| `nvidia` | `false` | `true` ise Gazebo ve RViz NVIDIA kartında çizilir (çift ekran kartlı bilgisayarlar için) |

Gerçek robotta aynı yazılım Gazebo'suz açılır:

```bash
ros2 launch tamr_bringup robot.launch.py port:=/dev/ttyACM0 nav:=true map:=/yol/harita.yaml
```

| Konu | Yayınlayan | |
|---|---|---|
| `/cmd_vel` | teleop, Nav2 | `base_driver` MCU'ya iletir |
| `/joint_states`, `/imu/data_raw` | `base_driver` | MCU'nun ölçümleri, 50 Hz |
| `/odom`, `odom → base_footprint` | `odometry` | yol tekerleklerden, dönüş jiroskoptan |
| `/diagnostics` | `base_driver` | bağlantı, acil durdurma, okunamayan IMU, bozuk çerçeveler |
| `/scan`, `/camera/image_raw`, `/camera/camera_info` | Gazebo | gerçek robotta sensör sürücüleri |
| `/map`, `map → odom` | slam_toolbox ya da AMCL | |

Protokolün çerçevesi ve iletileri [`protocol.h`](tamr_protocol/include/tamr_protocol/protocol.h) içinde anlatılır.

## Test

Kart kodu iki ayrı ortamda denenir: `test_drive` sürüş denetleyicisini Gazebo'suz, `test_simulation.py`
bütün sketch'i Gazebo'da, robotun üstünde dener. `test_nodes.py` ise sürücü ile odometriyi, seri portun ucunda MCU gibi
konuşan bir testle dener.

## Kart kodu

Bir Arduino sketch'idir: [`tamr_firmware/tamr`](tamr_firmware/tamr). Gazebo'da da gerçek kartta da bu klasör derlenir.

| Dosya | İçinde ne var |
|---|---|
| `tamr.ino` | Döngü: komutları alır, motorları sürer, ölçümleri yollar |
| `drive.cpp` | Sürüş denetleyicisi: ivme sınırları, tekerlek başına PI, zaman aşımı, acil durdurma |
| `encoder.cpp` | Enkoder sayacı: ESP32'de PCNT donanımı, simülasyonda A/B kesmeleri |
| `imu.cpp` | MPU6050, `Wire` üzerinden |
| `robot.h` | Pinler, ölçüler, sınırlar |

Simülasyonda karta takılı komponentler, pinleri ve motorun değerleri robotun modelindedir:
[`gazebo.xacro`](tamr_description/urdf/gazebo.xacro).

## ESP32-S3'e yüklemek

```bash
cd src/tamr/tamr_firmware
pio run -e bench -t upload               # motorsuz deneme
python3 -m pytest bench/test_board.py    # karttaki kodu ölçer, yaklaşık 1 dakika
pio run -e tamr -t upload                # gerçek robot
```

**`bench`**, motor ve kablo olmadan denemek içindir: kart, sürücünün göreceği PWM ve yön pinlerini
kendisi okur, enkoder dalgasını enkoder pinlerine kendisi basar. `imu.cpp` dışında sketch gerçek robottakiyle
aynıdır; jiroskobu da kart taklit eder. BOOT düğmesi acil durdurmadır. Pinlerden birine bir şey bağlıysa hiçbirini sürmeden durur.
Yüklüyken robot ROS'tan sürülebilir:

```bash
ros2 launch tamr_bringup robot.launch.py port:=/dev/ttyACM0
```

**`tamr`** için kablolama ([`robot.h`](tamr_firmware/tamr/robot.h)):

| | Sol | Sağ |
|---|---|---|
| PWM (20 kHz) | GPIO 4 | GPIO 5 |
| Yön (yüksek: ileri) | GPIO 6 | GPIO 7 |
| Enkoder A, B | GPIO 15, 16 | GPIO 17, 18 |

MPU6050 kartın I2C pinlerine takılır: SDA GPIO 8, SCL GPIO 9.

Acil durdurma butonu GPIO 10 ile toprak arasına, **normalde kapalı** bağlanır: basınca da kablo kopunca
da robot durur. Buton takılı değilken robot bu yüzden hiç sürülmez. Pinler 3.3 V'tur; 5 V'luk
enkoder doğrudan bağlanmaz.

IMU okunamazsa kart bunu bildirir, `/diagnostics` hata verir ve `/imu/data_raw` yayınlanmaz. IMU'suz bir robotta
[`base.yaml`](tamr_base/config/base.yaml) içinde `use_imu: false` yapılmalıdır, yoksa odometri
hesaplanmaz.
