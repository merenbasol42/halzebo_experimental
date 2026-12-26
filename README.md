# Halzebo Experimental

Bu repo, Halzebo'nun geliştirilmesi ve denenmesi için oluşturulmuş bir çalışma alanıdır. **Halzebo'nun kendi reposu değildir.** Buradaki kodlar deneme amaçlıdır.

## Çalışma alanı

Repo kökü doğrudan bir colcon çalışma alanıdır (ROS 2 Jazzy, Gazebo Harmonic) ve
başka bir repoya ihtiyaç duymaz. Deneme robotu `test_amr`'dir: dikdörtgen gövdeli, iki tahrik ve dört
avare tekerlekli, lidarlı ve kameralı basit bir AMR.

| Paket | Görevi |
|---|---|
| `src/halzebo` | HAL arayüzü (`hal.hpp`) ve MCU kodunu çalıştıran Gazebo eklentisi. Robottan habersizdir. |
| `src/test_amr` | Test robotu: modeli (`urdf/`), dünyası (`worlds/`), MCU kodu (`firmware/`), motor ve enkoder yapılandırması (`config/`), ROS köprüsü ve launch dosyası |

`test_amr`, `halzebo`'yu kullanabilir, tersi olmaz. Halzebo olgunlaştığında kendi reposuna böyle taşınabilecek.

### Kurulum

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
```

### Çalıştırma

Her yeni terminalde önce `source install/setup.bash`.

```bash
ros2 launch test_amr sim.launch.py
ros2 run test_amr teleop.py   # başka bir terminalde
```

Açılan pencere seçiliyken robot `W` `A` `S` `D` ile sürülür: tuşlar birlikte basılabilir (`W`+`A` yay çizer),
`Shift` hızlandırır, bırakınca robot durur. Hızlar parametredir: `--ros-args -p linear:=0.3 -p angular:=0.8`.

MCU kodu 0.6 saniye komut almazsa robotu kendisi de durdurur (`drive:=gz` durdurmaz).

| Launch argümanı | Varsayılan | Açıklama |
|---|---|---|
| `drive` | `halzebo` | Tekerlekleri kim sürüyor: `halzebo` (robotun MCU kodu) veya karşılaştırma için `gz` (Gazebo'nun hazır DiffDrive eklentisi) |
| `world` | `room` | `src/test_amr/worlds` altındaki dünya; oraya eklenen her `.sdf`, yeniden derleyince seçilebilir |
| `headless` | `false` | `true` ise Gazebo arayüzü açılmaz |
| `rviz` | `true` | `false` ise RViz açılmaz |
| `nvidia` | `false` | `true` ise Gazebo ve RViz NVIDIA kartında çizilir (çift ekran kartlı bilgisayarlar için) |

Robotun konuları: `/cmd_vel` (giriş), `/odom`, `/scan`, `/camera/image_raw`, `/camera/camera_info`,
`/joint_states`.

### Test

```bash
colcon test && colcon test-result --verbose
```

MCU kodu iki ayrı ortamda denenir: `test_firmware` Gazebo'suz, sahte bir HAL ile; `test_simulation.py`
Gazebo'da, robotun üstünde. İkisi de pencere ve donanım istemez.

### MCU kodunu değiştirmek

`src/test_amr/firmware/app.hpp` uygulamanın kendisidir, donanıma yalnızca
[`hal.hpp`](src/halzebo/include/halzebo/hal.hpp) ile erişir. Değiştirip yeniden derleyin, simülasyonu
yeniden başlatın. Motorların ve enkoderlerin hangi eklemde olduğu, motor
sürücülerinin pinleri ve motor sınırları `src/test_amr/config/halzebo.yaml` içindedir.

Kod Gazebo sürecinin içinde çalışır. Durdurup incelemek için simülasyonu `headless:=true` ile
açın, `sudo gdb -p $(pgrep -f '^gz sim')` ile bağlanın, `break test_amr::App::step` ve `continue` yazın.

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
HALZEBO_APP(test_amr::App, halzebo::GazeboBoard)         // Gazebo: firmware/gazebo_main.cpp

static EspBoard board; static test_amr::App app{board};  // ESP32: açılışta app.init(), her 10 ms'de app.step()
```

ESP32 örneği arayüzü gösteren bir taslaktır; depoda çalışan bir `EspHal` henüz yok.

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

Kendi robotunuz için `test_amr` örnek alınabilir: uygulama CMake'te `halzebo_add_app` ile
derlenir, eklenti robotun modeline `<plugin filename="halzebo-system" name="halzebo::System">`
olarak eklenir. Kararlar ve nedenleri: [docs/tasarim.md](docs/tasarim.md).

## Halzebo nedir?

**MCU kodunuzu, robotunuz daha ortada yokken Gazebo'da test edin.**

Halzebo, mikrodenetleyici (MCU) yazılımını Gazebo simülasyonuna bağlamayı amaçlayan bir projedir. Adı HAL (donanım soyutlama katmanı) ve Gazebo kelimelerinin birleşiminden gelir.

> **Durum:** Erken deneme. Aşağıda anlatılanlar hedeflerdir; bugün yalnızca ilk dilimi çalışıyor.
>
> - **Çalışıyor:** MCU kodu Gazebo'da motorları gerilim ve tork sınırlarıyla sürüyor, enkoder, IMU ve anahtar okuyor, seri port üzerinden ROS 2 ile haberleşiyor; aynı kod Gazebo'suz da test ediliyor.
> - **Henüz yok:** gerçek MCU'da çalışan HAL, CAN, I2C ve analog giriş, aynı uygulamayı birden çok robotta çalıştırma, bloklayan (`while(1)`, `delay`) MCU kodu.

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