# Halzebo Experimental

**MCU kodunuzu, robotunuz daha ortada yokken Gazebo'da çalıştırın; sonra aynı dosyayı gerçek karta yükleyin.**

Halzebo, mikrodenetleyici (MCU) yazılımını Gazebo simülasyonuna bağlar. Adı HAL (donanım soyutlama
katmanı) ve Gazebo kelimelerinin birleşiminden gelir.

> **Durum:** Erken deneme. Bu repo Halzebo'nun geliştirildiği çalışma alanıdır, kendi reposu değildir.
>
> - **Çalışıyor:** MCU kodu Gazebo'da motorları gerilim ve tork sınırlarıyla sürüyor, enkoder, IMU ve anahtar okuyor, LED yakıyor, seri porttan haberleşiyor. Aynı kod ESP32-S3'te de çalışıyor, ama şimdilik yalnızca sanal motorlarla denendi.
> - **Henüz yok:** gerçek motorlarla deneme, ESP32'de IMU, CAN, I2C ve analog giriş, aynı uygulamayı birden çok robotta çalıştırma, bloklayan (`while(1)`, `delay`) MCU kodu.

## 5 dakikada başla

ROS 2 Jazzy ve Gazebo Harmonic gerekir. Repo kökü doğrudan bir colcon çalışma alanıdır:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/halzebo src/halzebo_example --ignore-src -y
colcon build --symlink-install --packages-up-to halzebo_example
source install/setup.bash
gz sim -r src/halzebo_example/gazebo/arm.sdf
```

Tek motorlu bir kol 3 saniyede bir 0 ile 1 radyan arasında gidip gelir, hedefe varınca LED yanar.
Kolu süren, [`app.hpp`](src/halzebo_example/firmware/app.hpp) içindeki MCU kodudur:

```cpp
void step()  // 10 ms'de bir
{
    const float target = (board_.hal.time_us() / 3000000u) % 2u == 0u ? 0.0f : 1.0f;
    const float angle =
        static_cast<float>(board_.hal.encoder_ticks(kEncoder)) * kRadiansPerTick;

    drive(kGain * (target - angle));
    board_.hal.gpio_write(kLed, std::fabs(target - angle) < 0.02f);
    // ...
}
```

Hedefi değiştirip `colcon build --symlink-install` ile yeniden derleyin ve Gazebo'yu yeniden açın. MCU'nun
seri porta yazdıkları için, simülasyon açıkken: `cat /tmp/halzebo-arm`.

### Aynı kodu ESP32-S3'e yüklemek

[PlatformIO](https://platformio.org) ister; ilk derleme ESP-IDF'i indirir (birkaç GB). Kartı, çipin kendi
USB'sine bağlı olan girişinden takın; bilgisayarda `/dev/ttyACM0` olur.

```bash
cd src/halzebo_example/esp32
pio run -t upload -t monitor
```

Kartta başka bir şey yokken de çalışır: `hedef 1.00  aci 0.00 rad` gibi satırlar gelir. Bağlantılar
[`main.cpp`](src/halzebo_example/esp32/src/main.cpp) içindedir:

| | GPIO |
|---|---|
| Motor sürücüsü: PWM (20 kHz), yön | 4, 6 |
| LED (220-330 Ω dirençle toprağa) | 7 |
| Enkoder A, B | 15, 16 |

Pinler 3.3 V'tur; 5 V'luk enkoder doğrudan bağlanmaz. Kartın üstündeki RGB LED düz bir çıkışla yanmaz,
ayrı bir LED gerekir. **Motoru enkodersiz çalıştırmayın:** açı değişmediği için kol durmadan döner. Kol ilk
kez ters yöne kaçarsa enkoderin A ve B uçlarını değiştirin.

### Kendi projeniz

Örneği kopyalayıp adını değiştirin:

```bash
cp -r src/halzebo_example src/my_robot
sed -i 's/halzebo_example/my_robot/' src/my_robot/{package.xml,CMakeLists.txt,gazebo/halzebo.yaml}
colcon build --symlink-install && source install/setup.bash
gz sim -r src/my_robot/gazebo/arm.sdf
```

| Dosya | İçinde ne var |
|---|---|
| `firmware/app.hpp` | Uygulamanız. Simülasyonda da kartta da aynı dosya |
| `gazebo/arm.sdf` | Robotun modeli |
| `gazebo/halzebo.yaml` | Simülasyondaki kablolama: hangi motor, enkoder, buton ve LED hangi numarada |
| `esp32/src/main.cpp` | Gerçek kablolama: aynı numaralar hangi GPIO'da |
| `test/test_arm.py` | Uygulamayı Gazebo'da penceresiz deneyen test (`colcon test`) |

Kendi modelinizde eklentiyi `<model>` içine yazın. Göreli yol, model dosyasının klasörüne göredir:

```xml
<plugin filename="halzebo-system" name="halzebo::System">
  <config>halzebo.yaml</config>
  <serial>/tmp/robot-mcu</serial>   <!-- isteğe bağlı: bilgisayarın açacağı seri port -->
</plugin>
```

## Uygulama donanıma nasıl erişir?

Uygulama `App<Board>` şablonudur ve donanıma yalnızca `board_.hal` ile erişir
([`hal.hpp`](src/halzebo/include/halzebo/hal.hpp)):

| İşlev | Simülasyonda (`halzebo.yaml`) | ESP32-S3'te (`Esp32Hal`) |
|---|---|---|
| `pwm_write(kanal, oran)` | `motors` altındaki `pwm` | `.pwm` |
| `gpio_write(pin, seviye)` | motorun `dir`'i ya da `outputs` | `.gpio` içinde `output(...)` |
| `gpio_read(pin)` | `inputs` | `.gpio` içinde `input(...)`, `input_pullup(...)`, `input_pulldown(...)` |
| `encoder_ticks(numara)` | `encoders`, listedeki sırayla | `.encoders` |
| `time_us()` | simülasyon saati | kartın saati |
| `serial_read`, `serial_write` | `<serial>` yolundaki sanal port | kartın USB'si |

Kartta numara, pinin listedeki sırasıdır:

```cpp
struct Board {
    halzebo::Esp32Hal hal{{
        .pwm = {4, 5},
        .gpio = {halzebo::output(6), halzebo::output(7), halzebo::input_pullup(8)},
        .encoders = {{15, 16}, {17, 18}},
    }};
};
```

LED, röle gibi çıkışlar simülasyonda `outputs` altına yazılır; `visual` ve `topic` isteğe bağlıdır:

```yaml
outputs:
  - {pin: 1, visual: led}      # modeldeki bu görsel, pin yüksekken parlar
  - {pin: 3, topic: /relay}    # gz topic -e -t /relay
```

Hangi kartın kullanılacağını giriş dosyası seçer: Gazebo için `HALZEBO_APP(App, halzebo::GazeboBoard)`, ESP32
için `halzebo::run_app(app, 10)`. Başka bir kart için `halzebo::Hal`'den türeyen kendi sınıfınızı yazarsınız;
[`esp32_hal.cpp`](src/halzebo/esp32/halzebo/esp32_hal.cpp) örnektir.

Kod Gazebo sürecinin içinde çalışır. Durdurup incelemek için `gz sim -s -r` ile penceresiz açın,
`sudo gdb -p $(pgrep -f '^gz sim')` ile bağlanın, `break App<halzebo::GazeboBoard>::step` ve `continue` yazın.

## Kendi sensörünüzü eklemek

Halzebo'yu değiştirmeniz gerekmez. Sensörün simülasyonda ne kadar ayrıntı istediğine göre üç yol var.

**1. Sınır anahtarı, buton:** `halzebo.yaml`'a yazılır, uygulama `board_.hal.gpio_read(4)` ile okur.

```yaml
inputs:
  - {pin: 4, joint: lift_joint, above: 0.30}   # konum 0.30'u geçince yüksek (tersi: below)
  - {pin: 5, topic: /robot/estop}                # gz topic -t /robot/estop -m gz.msgs.Boolean -p 'data: true'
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

struct MyEspBoard { halzebo::Esp32Hal hal{kPins}; Mpu6050 imu; };   // gerçek kartta: read() aynı ImuSample'ı döndürür
```

Uygulama ikisinde de `board_.imu.read()` yazar. İşlev bir kartta eksikse o kart derlenmez; birimleri
ise derleyici denetleyemez, `ImuSample` gibi ortak bir yapıda belirtin.

**3. Simülasyonu önemsiz olan (sıcaklık...):** `struct FakeThermometer { float read() { return 25.0f; } };`

## Büyük örnek: tamr

[`src/tamr`](src/tamr) aynı yapıyı kullanan bütün bir robottur: iki tahrik tekerlekli, lidarlı, kameralı ve
IMU'lu bir AMR. MCU kodu seri porttan ROS 2 ile konuşur; üstünde odometri, SLAM ve Nav2 çalışır.

```bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install && source install/setup.bash
ros2 launch tamr_gazebo sim.launch.py slam:=true
```

Çalıştırma, ESP32'ye yükleme ve paketler: [src/tamr/README.md](src/tamr/README.md).

`tamr` ve `halzebo_example`, `halzebo`'yu kullanır, tersi olmaz: Halzebo olgunlaştığında kendi reposuna
böyle taşınabilecek. Kararlar ve nedenleri: [docs/tasarim.md](docs/tasarim.md).

## Test

```bash
colcon test && colcon test-result --verbose
```

Hiçbiri pencere ve donanım istemez. Önce `source install/setup.bash` yapılmış olmalıdır.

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
