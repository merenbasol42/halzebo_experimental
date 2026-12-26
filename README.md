# Halzebo Experimental

Bu repo, Halzebo'nun geliştirilmesi ve denenmesi için oluşturulmuş bir çalışma alanıdır. **Halzebo'nun kendi reposu değildir.** Buradaki kodlar deneme amaçlıdır.

## Çalışma alanı

Repo kökü doğrudan bir colcon çalışma alanıdır (ROS 2 Jazzy, Gazebo Harmonic) ve
başka bir repoya ihtiyaç duymaz. İki bölümü vardır:

- **`src/halzebo`**: HAL arayüzü (`hal.hpp`) ve MCU kodunu çalıştıran Gazebo eklentisi. Robottan habersizdir.
- **`src/tamr`**: deneme robotu. Dikdörtgen gövdeli, iki tahrik ve dört avare tekerlekli, lidarlı,
  kameralı ve IMU'lu bir AMR. Yazılımı, gerçek bir AMR'deki gibi paketlere bölünmüştür:

| Paket | Görevi | Gerçek robotta |
|---|---|---|
| `tamr_description` | Robotun modeli (URDF) | bilgisayarda |
| `tamr_protocol` | MCU ile bilgisayar arasındaki seri port protokolü; iki taraf da bunu derler | ikisinde |
| `tamr_firmware` | MCU yazılımı: motor denetimi, enkoder, IMU, acil durdurma | MCU'da |
| `tamr_base` | Seri port sürücüsü ve odometri | bilgisayarda |
| `tamr_slam` | Harita çıkarma (slam_toolbox) | bilgisayarda |
| `tamr_navigation` | Haritada konum bulma (AMCL) ve gezinme (Nav2) | bilgisayarda |
| `tamr_bringup` | Hepsini açan `robot.launch.py`, RViz ayarı | bilgisayarda |
| `tamr_teleop` | Klavyeyle sürme | herhangi bir bilgisayarda |
| `tamr_gazebo` | Simülasyon: dünyalar, lidar ve kamera köprüsü, `sim.launch.py` | yok |

`tamr`, `halzebo`'yu kullanabilir, tersi olmaz. Halzebo olgunlaştığında kendi reposuna böyle taşınabilecek.

```
        Gazebo süreci                                     ROS 2
┌──────────────────────────┐   seri port   ┌─────────────┐ joint_states  ┌──────────┐
│ tamr_firmware (MCU kodu) │◄─────────────►│ base_driver │──────────────►│ odometry │─► odom, tf
│ motor, enkoder, IMU      │ tamr_protocol └─────────────┘ imu/data_raw  └──────────┘      │
└──────────────────────────┘                      ▲ cmd_vel                                ▼
  lidar, kamera ──── ros_gz_bridge ───► scan ─────┼───────────────────────► SLAM / AMCL, Nav2
                                                  └────────────────────────────────┘
```

Gazebo'dan odometri, eklem açısı ya da hız alınmaz ve Gazebo'ya hız komutu verilmez; hepsi seri
porttan geçer. Gerçek robotta değişen yalnızca `port`'un `/dev/ttyACM0` olması ile lidar ve kameranın kendi
sürücüleridir.

### Kurulum

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
```

### Çalıştırma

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
| `/diagnostics` | `base_driver` | bağlantı, acil durdurma, bozuk çerçeveler |
| `/scan`, `/camera/image_raw`, `/camera/camera_info` | Gazebo | gerçek robotta sensör sürücüleri |
| `/map`, `map → odom` | slam_toolbox ya da AMCL | |

Protokolün çerçevesi ve iletileri [`protocol.h`](src/tamr/tamr_protocol/include/tamr_protocol/protocol.h) içinde anlatılır.

### Test

```bash
colcon test && colcon test-result --verbose
```

MCU kodu iki ayrı ortamda denenir: `test_firmware` Gazebo'suz, sahte bir HAL ile; `test_simulation.py`
Gazebo'da, robotun üstünde. `test_nodes.py` ise sürücü ile odometriyi, seri portun ucunda MCU gibi
konuşan bir testle dener. Hiçbiri pencere ve donanım istemez.

### MCU kodunu değiştirmek

`src/tamr/tamr_firmware/firmware/app.hpp` uygulamanın kendisidir, donanıma yalnızca
[`hal.hpp`](src/halzebo/include/halzebo/hal.hpp) ile erişir. Değiştirip yeniden derleyin, simülasyonu
yeniden başlatın. Motorların ve enkoderlerin hangi eklemde olduğu, motor
sürücülerinin pinleri ve motor sınırları `src/tamr/tamr_firmware/config/halzebo.yaml` içindedir.

Kod Gazebo sürecinin içinde çalışır. Durdurup incelemek için simülasyonu `headless:=true` ile
açın, `sudo gdb -p $(pgrep -f '^gz sim')` ile bağlanın, `break tamr::App::step` ve `continue` yazın.

### Aynı kodu gerçek karta taşımak

Uygulama `App<Board>` şablonudur. `Board`, aygıtları toplayan sade bir yapıdır; ortak donanım
(PWM, pin, enkoder, saat, seri port) sanal işlevi olmayan bir CRTP arayüzünden, `Hal`'den
türer (C++17). Uygulama kodu iki ortamda da aynıdır:

```cpp
class EspHal : public halzebo::Hal<EspHal> {
public:
    void pwm_write_impl(std::uint8_t channel, float duty) { /* ledc_set_duty ... */ }
    std::uint32_t time_us_impl() { /* esp_timer_get_time ... */ }
    // ...
};

struct EspBoard { EspHal hal; };
```

Hangi kartın kullanılacağını yalnızca giriş dosyası söyler:

```cpp
HALZEBO_APP(tamr::App, GazeboBoard)                  // Gazebo: firmware/gazebo_main.cpp

static EspBoard board; static tamr::App app{board};  // ESP32: açılışta app.init(), her 10 ms'de app.step()
```

Çalışan `EspHal`, ESP32-S3 (N16R8) için
[`tamr_firmware/esp32`](src/tamr/tamr_firmware/esp32) içindedir.

### ESP32-S3'e yüklemek

[PlatformIO](https://platformio.org) ister; ilk derleme ESP-IDF'i indirir (birkaç GB). Kart, üstündeki
çipin kendi USB'sinden bağlanır ve bilgisayarda `/dev/ttyACM0` olur.

```bash
cd src/tamr/tamr_firmware/esp32
pio run -e bench -t upload          # motorsuz deneme
python3 -m pytest test_board.py     # karttaki kodu ölçer, yaklaşık 1 dakika
pio run -e tamr -t upload           # gerçek robot
```

**`bench`**, motor ve kablo olmadan denemek içindir: kart, sürücünün göreceği PWM ve yön pinlerini
kendisi okur, enkoder dalgasını enkoder pinlerine kendisi basar. Uygulama ve `EspHal` gerçek robottakiyle
aynıdır. BOOT düğmesi acil durdurmadır. Pinlerden birine bir şey bağlıysa hiçbirini sürmeden durur.
Yüklüyken robot ROS'tan sürülebilir:

```bash
ros2 launch tamr_bringup robot.launch.py port:=/dev/ttyACM0
```

**`tamr`** için kablolama ([`pins.hpp`](src/tamr/tamr_firmware/esp32/src/pins.hpp)):

| | Sol | Sağ |
|---|---|---|
| PWM (20 kHz) | GPIO 4 | GPIO 5 |
| Yön (yüksek: ileri) | GPIO 6 | GPIO 7 |
| Enkoder A, B | GPIO 15, 16 | GPIO 17, 18 |

Acil durdurma butonu GPIO 8 ile toprak arasına, **normalde kapalı** bağlanır: basınca da kablo kopunca
da robot durur. Buton takılı değilken robot bu yüzden hiç sürülmez. Pinler 3.3 V'tur; 5 V'luk
enkoder doğrudan bağlanmaz.

`tamr` programında henüz IMU yoktur, ölçümü hep sıfırdır. IMU eklenene kadar
[`base.yaml`](src/tamr/tamr_base/config/base.yaml) içinde `use_imu: false` yapılmalıdır, yoksa odometri
robotun döndüğünü görmez.

### Kendi sensörünüzü eklemek

Halzebo'yu değiştirmeniz gerekmez. Sensörün simülasyonda ne kadar ayrıntı istediğine göre üç yol var.

**1. Sınır anahtarı, buton:** `halzebo.yaml`'a yazılır, uygulama `board_.hal.gpio_read(4)` ile okur.

```yaml
inputs:
  - {pin: 4, joint: lift_joint, above: 0.30}   # konum 0.30'u geçince yüksek (tersi: below)
  - {pin: 5, topic: /amr/estop}                # gz topic -t /amr/estop -m gz.msgs.Boolean -p 'data: true'
```

**2. Ölçen sensör (IMU, mesafe...):** Gazebo'dan okuyan bir sınıf yazıp karta eklenir. IMU hazırdır,
[`gazebo_imu.hpp`](src/halzebo/include/halzebo/gazebo_imu.hpp) kendi sınıfınız için de örnektir:

```cpp
struct MyGazeboBoard : halzebo::GazeboBoard {
    using GazeboBoard::GazeboBoard;
    halzebo::GazeboImu imu{"imu_link"};

    // Her step()'ten hemen önce çağrılır
    void update(gz::sim::EntityComponentManager& ecm, const gz::sim::Model& model)
    {
        imu.update(ecm, model);
    }
};
HALZEBO_APP(MyApp, MyGazeboBoard)

struct MyEspBoard { EspHal hal; Mpu6050 imu; };   // gerçek kartta: read() aynı ImuSample'ı döndürür
```

Uygulama ikisinde de `board_.imu.read()` yazar. İşlev bir kartta eksikse o kart derlenmez; birimleri
ise derleyici denetleyemez, `ImuSample` gibi ortak bir yapıda belirtin.

**3. Simülasyonu önemsiz olan (sıcaklık...):** `struct FakeThermometer { float read() { return 25.0f; } };`

### Kendi robotunuz

Kendi robotunuz için `tamr` örnek alınabilir: uygulama CMake'te `halzebo_add_app` ile
derlenir, eklenti robotun modeline `<plugin filename="halzebo-system" name="halzebo::System">`
olarak eklenir. Kararlar ve nedenleri: [docs/tasarim.md](docs/tasarim.md).

## Halzebo nedir?

**MCU kodunuzu, robotunuz daha ortada yokken Gazebo'da test edin.**

Halzebo, mikrodenetleyici (MCU) yazılımını Gazebo simülasyonuna bağlamayı amaçlayan bir projedir. Adı HAL (donanım soyutlama katmanı) ve Gazebo kelimelerinin birleşiminden gelir.

> **Durum:** Erken deneme. Aşağıda anlatılanlar hedeflerdir; bugün yalnızca ilk dilimi çalışıyor.
>
> - **Çalışıyor:** MCU kodu Gazebo'da motorları gerilim ve tork sınırlarıyla sürüyor, enkoder, IMU ve anahtar okuyor, seri port üzerinden ROS 2 ile haberleşiyor; aynı kod Gazebo'suz da test ediliyor. Aynı kod ESP32-S3'te de çalışıyor, ama şimdilik yalnızca sanal tekerleklerle denendi.
> - **Henüz yok:** gerçek motorlarla deneme, ESP32'de IMU, CAN, I2C ve analog giriş, aynı uygulamayı birden çok robotta çalıştırma, bloklayan (`while(1)`, `delay`) MCU kodu.

## Neden?

Robotların çoğunda iki ayrı bilgisayar birlikte çalışır:

- **Edge device:** Navigasyon, görüntü işleme ve planlama gibi üst seviye işleri yapar.
- **MCU:** Motorları sürer, sensörleri okur ve kontrol döngülerini çalıştırır.

Edge device üzerindeki kod Gazebo'da rahatça test edilebiliyor. MCU'daki kod ise genellikle simülasyonun dışında kalıyor: onun işini hazır bir Gazebo eklentisi üstleniyor ve robotta çalışacak asıl kod hiç denenmemiş oluyor.

Bunun sonuçları tanıdıktır:

- MCU kodundaki hatalar ancak gerçek robotta ortaya çıkar.
- Test için donanımın hazır ve boşta olması gerekir.
- Bir hata motoru, sürücüyü veya robotu bozabilir.
- Edge device ile MCU arasındaki haberleşme en son aşamada denenir.
- Aynı hatayı aynı koşullarda tekrar oluşturmak zordur.

## Ne yapmak istiyoruz?

MCU kodunu simülasyonda taklit etmek yerine **kodun kendisini** çalıştırmak istiyoruz.

Uygulama kodu donanıma doğrudan değil, bir HAL üzerinden erişir. Gerçek robotta bu katmanın arkasında gerçek donanım, simülasyonda ise Gazebo bulunur. Uygulama kodu iki durumda da aynı kalır.

```
              MCU uygulama kodu
                     │
                    HAL
              ┌──────┴──────┐
       Gerçek donanım     Gazebo
```

Robotun motorları ve sensörleri kod yazmadan, bir yapılandırma dosyasıyla tanımlanır. Böylece aynı altyapı farklı robotlarda kullanılabilir.

## Hedefler

- **Aynı kod, iki ortam:** Simülasyonda test edilen uygulama kodu, değiştirilmeden robotta da çalışmalı.
- **Sistemi bütün olarak test etmek:** Edge device ve MCU yazılımı, aralarındaki haberleşmeyle birlikte denenebilmeli.
- **Gerçekçi davranış:** Motor ve sensörler ideal kabul edilmemeli, fiziksel sınırları da simülasyona yansımalı.
- **Tekrarlanabilirlik:** Aynı test aynı koşullarda aynı sonucu vermeli.
- **Genişletilebilirlik:** Yeni motor, sürücü ve sensör türleri mevcut yapı bozulmadan eklenebilmeli.
- **Kolay hata ayıklama:** MCU kodu, bilgisayarda alışılmış geliştirme araçlarıyla incelenebilmeli.
- **Otomatik test:** Testler donanım olmadan, CI ortamında da çalışabilmeli.

## Neyi hedeflemiyoruz?

Halzebo bir MCU emülatörü değildir. İşlemcinin iç yapısını, register ayarlarını, gerçek kesme zamanlamasını veya elektriksel sorunları simüle etmeyi amaçlamaz.

Gerçek donanım testlerinin yerini de almaz. Amaç, donanıma geçmeden önce mümkün olduğunca çok hatayı yakalamak ve robot başında geçen süreyi azaltmaktır.

## Kimler için?

- Kendi robotunu geliştiren ekipler ve öğrenciler
- Donanımı beklemeden yazılıma başlamak isteyen gömülü yazılım geliştiricileri
- Robotun tüm yazılımını tek bir simülasyonda denemek isteyen ROS 2 ve Gazebo kullanıcıları

## Katkı

Proje henüz yolun başında olduğu için fikirler, kullanım senaryoları ve eleştiriler en az kod kadar değerlidir. Önerilerinizi issue açarak paylaşabilirsiniz.