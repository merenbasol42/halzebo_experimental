# Halzebo Experimental

**Arduino kodunuzu, robotunuz daha ortada yokken Gazebo'da çalıştırın; sonra aynı dosyayı gerçek karta yükleyin.**

Halzebo, mikrodenetleyici (MCU) yazılımını Gazebo simülasyonuna bağlar. Adı HAL (donanım soyutlama
katmanı) ve Gazebo kelimelerinin birleşiminden gelir; HAL olarak Arduino'yu kullanır.

> **Durum:** Erken deneme. Bu repo Halzebo'nun geliştirildiği çalışma alanıdır, kendi reposu değildir.
>
> - **Çalışıyor:** Arduino sketch'i Gazebo'da motorları gerilim ve tork sınırlarıyla sürüyor, enkoder ve anahtar okuyor, LED yakıyor, seri porttan haberleşiyor. Kendi komponentinizi (motor sürücüsü, sensör, I2C ya da SPI çipi) yazabiliyorsunuz. `delay()` ve bekleyen döngüler simülasyonu durdurmuyor.
> - **Henüz yok:** gerçek motorlarla deneme, `analogRead`, `Servo`, ikinci bir seri port (`Serial1`), aynı kodu birden çok robotta çalıştırma.

## 5 dakikada başla

ROS 2 Jazzy ve Gazebo Harmonic gerekir. Repo kökü doğrudan bir colcon çalışma alanıdır:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/halzebo src/halzebo_arduino src/halzebo_components src/halzebo_example --ignore-src -y
colcon build --symlink-install --packages-up-to halzebo_example
source install/setup.bash
gz sim -r src/halzebo_example/gazebo/arm.sdf
```

Tek motorlu bir kol 3 saniyede bir 0 ile 1 radyan arasında gidip gelir, hedefe varınca LED yanar.
Kolu süren, [`arm.ino`](src/halzebo_example/arm/arm.ino) içindeki Arduino kodudur:

```cpp
void loop() {
  moveTo(1.0);
  delay(1000);
  moveTo(0.0);
  delay(1000);
}

void moveTo(float target) {
  const unsigned long start = millis();
  while (millis() - start < 2000) {
    const float error = target - armAngle();
    drive(GAIN * error);
    digitalWrite(LED, fabs(error) < 0.02 ? HIGH : LOW);
  }
  // ...
}
```

Hedefi değiştirip `colcon build --symlink-install` ile yeniden derleyin ve Gazebo'yu yeniden açın. Kodun
`Serial`'e yazdıkları için, simülasyon açıkken: `cat /tmp/halzebo-arm`.

### Aynı kodu gerçek karta yüklemek

`arm/arm.ino`'yu Arduino IDE'de açıp yükleyin ya da [PlatformIO](https://platformio.org) kullanın:

```bash
cd src/halzebo_example
pio run -e esp32s3 -t upload -t monitor   # Uno için: -e uno
```

ESP32-S3'ü, çipin kendi USB'sine bağlı olan girişinden takın. Kartta başka bir şey yokken de çalışır:
`hedef 1.00  aci 0.00` gibi satırlar gelir. Pinler `arm.ino`'nun başındadır:

| | Pin |
|---|---|
| Motor sürücüsü: PWM, yön | 9, 8 |
| LED (220-330 Ω dirençle toprağa) | 13 |
| Enkoder A, B | 2, 3 |

ESP32-S3'ün pinleri 3.3 V'tur; 5 V'luk enkoder doğrudan bağlanmaz. **Motoru enkodersiz çalıştırmayın:** açı
değişmediği için kol durmadan döner. Kol ilk kez ters yöne kaçarsa enkoderin A ve B uçlarını değiştirin.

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
| `arm/arm.ino` | Arduino kodunuz. Simülasyonda da kartta da aynı dosya |
| `gazebo/arm.sdf` | Robotun modeli ve kablolama: hangi motor, enkoder, buton ve LED kartın hangi pininde |
| `gazebo/halzebo.yaml` | Hangi kodun, en çok hangi aralıkla çalışacağı |
| `platformio.ini` | Kodun derleneceği gerçek kartlar |
| `test/test_arm.py` | Kodu Gazebo'da penceresiz deneyen test (`colcon test`) |

Elinizde bir sketch varsa klasörünü `arm`'ın yanına koyup `CMakeLists.txt`'te adını yazın. İndirdiğiniz
kitaplıkları da orada belirtin:

```cmake
halzebo_add_sketch(${PROJECT_NAME} my_sketch LIBRARIES libraries/PID DEVICES ${HALZEBO_COMPONENTS})
```

`.ino` şart değildir. PlatformIO projelerindeki gibi yalnızca `.cpp` dosyaları olan bir klasör de olur;
alt klasörler de derlenir. Projenin `include/` klasörünü ve `lib/` altındaki kitaplıkları `LIBRARIES`'e yazın:

```cmake
halzebo_add_sketch(${PROJECT_NAME} src LIBRARIES include lib/PID DEVICES ${HALZEBO_COMPONENTS})
```

`.cpp` dosyasında `#include <Arduino.h>` satırını ve sonradan tanımlanan işlevlerin bildirimlerini siz yazarsınız.

Kendi modelinizde eklentiyi `<model>` içine yazın. Göreli yol, model dosyasının klasörüne göredir:

```xml
<plugin filename="halzebo-system" name="halzebo::System">
  <config>halzebo.yaml</config>
  <serial>/tmp/robot-mcu</serial>   <!-- isteğe bağlı: bilgisayarın açacağı seri port -->
  <!-- karta takılı komponentler buraya: aşağıda -->
</plugin>
```

## Arduino kodu Gazebo'da nasıl çalışır?

Karta ne takılıysa pin onu sürer ya da okur. Komponentler model dosyasında, Halzebo'nun `<plugin>`'inin içinde takılır:

```xml
<component type="HalzeboMotor">
  <pwm>9</pwm>
  <dir>8</dir>
  <joint>wheel_joint</joint>
  <stall_torque>2.0</stall_torque>     <!-- Nm, dururken, tam gerilimde -->
  <no_load_speed>6.0</no_load_speed>   <!-- rad/s, yüksüz, tam gerilimde -->
  <max_torque>1.5</max_torque>         <!-- Nm, sürücünün akım sınırı -->
</component>
```

Sık kullanılanlar [`halzebo_components`](src/halzebo_components/components) paketinde hazırdır:

| `type` | Komponent | Alanları | Kodda |
|---|---|---|---|
| `HalzeboMotor` | DC motor ve PWM/yön sürücüsü | yukarıdakiler | `analogWrite(9, ...)`, `digitalWrite(8, ...)` |
| `HalzeboEncoder` | A/B enkoder | `a`, `b`, `joint`, `ticks_per_rev` | `attachInterrupt(...)` |
| `HalzeboSwitch` | Sınır anahtarı | `pin`, `joint`, `above` ya da `below` (rad ya da m) | `digitalRead(4)`, `attachInterrupt(...)` |
| `HalzeboButton` | Buton | `pin`, `topic` | `digitalRead(5)`, `attachInterrupt(...)` |
| `HalzeboLed` | LED ya da röle | `pin`; `visual`, `topic` ya da ikisi | `digitalWrite(13, ...)` |

```bash
gz topic -t /button -m gz.msgs.Boolean -p 'data: true'   # butona basmak
gz topic -e -t /led                                      # LED'in seviyesini izlemek
```

Hazır olmaları dışında sizin yazacağınız komponentten farkları yoktur ve sketch'inizle birlikte derlenirler.
`CMakeLists.txt`'te şu iki satır onları seçer:

```cmake
find_package(halzebo_components REQUIRED)
halzebo_add_sketch(${PROJECT_NAME} arm DEVICES ${HALZEBO_COMPONENTS})
```

Listede olmayan sürücü ya da sensör için [kendi komponentinizi](#kendi-komponentiniz) yazarsınız; bu,
[I2C ya da SPI çipi](#i2c-ve-spi-komponenti) de olabilir.

Kod simülasyon saatiyle çalışır: beklerken Gazebo ilerler, sonuç bilgisayarın hızına bağlı değildir. Bilinmesi
gerekenler:

- **İçinde hiçbir Arduino işlevi çağrılmayan bekleme Gazebo'yu dondurur:** `while (!bayrak);` yerine
  `while (!bayrak) yield();` yazın.
- **Kesmeler `period_us` aralıklarında, topluca gelir.** O aralıktan kısa darbeler de kesme olur, ama
  `loop()` içindeki `digitalRead` onları göremez. Enkoderi kesmeyle okuyun, yoksa tik kaçırırsınız.
- **`int` 32 bittir,** Uno'da 16. Uno'daki taşma hatası simülasyonda görülmez.
- **Karta özel kod derlenmez:** `PORTB` gibi yazmaçlar, ESP32'nin `ledc` işlevleri, FreeRTOS. Böyle satırları
  `#ifndef ARDUINO_ARCH_GAZEBO` ile ayırabilirsiniz. Henüz karşılığı olmayan Arduino işlevleri de derlenirken
  `undefined reference to 'analogRead'` gibi bir hata verir, sessizce boş çalışmaz.

Kod Gazebo sürecinin içinde çalışır. Durdurup incelemek için `gz sim -s -r` ile penceresiz açın,
`sudo gdb -p $(pgrep -f '^gz sim')` ile bağlanın, `break loop` ve `continue` yazın.

## Kendi komponentiniz

L298N gibi hazırı olmayan bir sürücüyü ya da sensörü, Halzebo'yu değiştirmeden projenizde yazarsınız. Komponent
kartın pinine bakar, Gazebo'daki ekleme ne yapacağına karar verir:

```cpp
// gazebo/l298n.cpp
#include "halzebo/component.hpp"

class L298n : public halzebo::Component {
    void configure(const sdf::Element& sdf, const gz::sim::Model& model,
                   gz::sim::EntityComponentManager& ecm) override   // açılışta
    {
        ena_.connect(halzebo::required<int>(sdf, "ena"));           // ayarlar model dosyasından
        // ...
    }
    void update(gz::sim::EntityComponentManager& ecm) override      // her fizik adımında
    {
        const double voltage = in1_.duty() - in2_.duty();           // pinlerdeki PWM oranı
        // ...
        joint_.SetForce(ecm, {ena_.duty() * torque});               // Gazebo'nun kendi arayüzü
    }
};
HALZEBO_COMPONENT(L298n)
```

Kablolaması model dosyasında, Halzebo'nun `<plugin>`'inin içindedir. Değişince yeniden derlemek gerekmez:

```xml
<component type="L298n">
  <ena>7</ena> <in1>5</in1> <in2>6</in2>
  <joint>arm_joint</joint>
  <stall_torque>2.0</stall_torque>
  <no_load_speed>6.0</no_load_speed>
</component>
```

```cmake
halzebo_add_sketch(${PROJECT_NAME} arm DEVICES ${HALZEBO_COMPONENTS} gazebo/l298n.cpp)
```

Çalışan örnek [`halzebo_example_l298n`](src/halzebo_example_l298n)'dir, kopyalayıp değiştirin:

```bash
colcon build --symlink-install --packages-up-to halzebo_example_l298n && source install/setup.bash
gz sim -r src/halzebo_example_l298n/gazebo/arm.sdf   # yazdıkları: cat /tmp/halzebo-l298n
```

Pin değişince haber almak (step motor) ve pine yazmak (enkoder, anahtar) için:
[nasil-calisir.md, 5. bölüm](docs/nasil-calisir.md#5-komponent-eklemek). L298N örneği gerçek sürücü ve motorla henüz
denenmedi.

## I2C ve SPI komponenti

Bir I2C ya da SPI çipi de aynı `halzebo::Component`'tir; içinde pin yerine hattın ucu durur. Çoğu çip bir yazmaç
tablosudur: komponent Gazebo'dan ölçtüğünü yazmaçlara koyar, gerisini Halzebo taşır.

```cpp
// gazebo/tmp102.cpp: hep 25 derece gösteren sıcaklık sensörü
#include "halzebo/component.hpp"
#include "halzebo/i2c.hpp"

class Tmp102 : public halzebo::Component {
    void configure(const sdf::Element& sdf, const gz::sim::Model&,
                   gz::sim::EntityComponentManager&) override
    {
        registers_.connect(halzebo::required<int>(sdf, "address"));
        registers_.set_be16(0x00, 25.0 * 256);   // 0 numaralı yazmaç: sıcaklık, yüksek bayt önce
    }
    halzebo::board::I2cRegisters registers_;
};
HALZEBO_COMPONENT(Tmp102)
```

```xml
<component type="Tmp102"> <address>0x48</address> </component>
```

SPI'da adres yerine seçme pini vardır: `#include "halzebo/spi.hpp"`, `halzebo::board::SpiRegisters` ve `<cs>10</cs>`.

Kod bunu bilmez: `Wire`, `SPI` ya da çipin hazır kitaplığıyla, gerçek çiple konuşur gibi konuşur. Çalışan iki örnek vardır:

| Örnek | Ne yapar? | Açmak için |
|---|---|---|
| [`halzebo_example_imu`](src/halzebo_example_imu) | I2C: MPU6050'yi hazır bir kitaplıkla okuyup tablayı sabit hızda döndürür ([`mpu6050.cpp`](src/halzebo_example_imu/gazebo/mpu6050.cpp)) | `gz sim -r src/halzebo_example_imu/gazebo/turntable.sdf` |
| [`halzebo_example_spi`](src/halzebo_example_spi) | SPI: kolun açısını, MCP3008 çeviricisine takılı potansiyometreden okur ([`mcp3008.cpp`](src/halzebo_example_spi/gazebo/mcp3008.cpp)) | `gz sim -r src/halzebo_example_spi/gazebo/arm.sdf` |

Önce `colcon build --symlink-install && source install/setup.bash`. Yazdıkları: `cat /tmp/halzebo-turntable`,
`cat /tmp/halzebo-spi`.

- **Yazmaçları çipin veri sayfasından alın.** Hiç `set` edilmemiş yazmaca dokunan kod için terminale bir uyarı yazılır.
- **Hattın süresi sayılır.** 100 kHz I2C'de 14 bayt okumak 1,5 ms sürer, `loop()` simülasyonda da yavaşlar.
- **Veri sayfasını yanlış anlarsanız** aynı hata hem kodda hem komponentte olabilir ve simülasyon bunu göstermez.
  Kodda hazır kitaplık kullanmak bu olasılığı azaltır.

Sıfırlama biti gibi özel yazmaçlar, yazmacı olmayan çipler ve I2C'li motor için:
[nasil-calisir.md, 6. bölüm](docs/nasil-calisir.md#6-i2c-ve-spi-komponenti-nasıl-yazılır).

## Arduino'suz yol: `hal.hpp`

Halzebo'nun Arduino'dan önceki arayüzüdür. [`tamr`](src/tamr) hâlâ bunu kullanır; Arduino'ya taşınınca kalkacak.
Yeni projede kullanmayın.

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

Bu yolda `<component>` kullanılamaz, kablolamanın tamamı `halzebo.yaml`'dadır:

```yaml
app: libmy_robot.so
period_us: 10000
motors:
  - joint: wheel_joint
    driver: {type: pwm_dir, pwm: 0, dir: 0}
    stall_torque: 2.0          # alanlar HalzeboMotor'unkilerdir
    no_load_speed: 6.0
    max_torque: 1.5
encoders:
  - {joint: wheel_joint, ticks_per_rev: 4000}
inputs:
  - {pin: 4, joint: lift_joint, above: 0.30}   # tersi: below
  - {pin: 5, topic: /robot/estop}
outputs:
  - {pin: 13, visual: led}
  - {pin: 12, topic: /relay}
```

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

Hangi kartın kullanılacağını giriş dosyası seçer: Gazebo için `HALZEBO_APP(App, halzebo::GazeboBoard)`, ESP32
için `halzebo::run_app(app, 10)`. Başka bir kart için `halzebo::Hal`'den türeyen kendi sınıfınızı yazarsınız;
[`esp32_hal.cpp`](src/halzebo/esp32/halzebo/esp32_hal.cpp) örnektir.

Kendi sensörünüz Halzebo değişmeden eklenir. Gazebo'dan okuyan bir sınıf yazıp karta koyarsınız. IMU hazırdır,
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

## Büyük örnek: tamr

[`src/tamr`](src/tamr) bütün bir robottur: iki tahrik tekerlekli, lidarlı, kameralı ve
IMU'lu bir AMR. MCU kodu şimdilik `hal.hpp` ile yazılıdır, seri porttan ROS 2 ile konuşur; üstünde odometri, SLAM ve Nav2 çalışır.

```bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install && source install/setup.bash
ros2 launch tamr_gazebo sim.launch.py slam:=true
```

Çalıştırma, ESP32'ye yükleme ve paketler: [src/tamr/README.md](src/tamr/README.md).

`tamr` ve örnekler `halzebo`, `halzebo_arduino` ve `halzebo_components`'i kullanır, tersi olmaz: Halzebo olgunlaştığında kendi reposuna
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

Uygulama kodu donanıma doğrudan değil, bir HAL üzerinden erişir. Bu HAL'i yeniden icat etmiyoruz: Arduino zaten odur. Gerçek robotta arkasında kartın kendi Arduino çekirdeği, simülasyonda ise Gazebo bulunur. Uygulama kodu iki durumda da aynı kalır.

```
                Arduino kodu
                     │
              Arduino işlevleri
              ┌──────┴──────┐
       Gerçek donanım     Gazebo
```

Robotun sık kullanılan motorları ve sensörleri kod yazmadan, model dosyasında tanımlanır. Böylece aynı altyapı farklı robotlarda kullanılabilir.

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
- Donanımı beklemeden Arduino kodunu denemek isteyenler
- Robotun tüm yazılımını tek bir simülasyonda denemek isteyen ROS 2 ve Gazebo kullanıcıları

## Katkı

Proje henüz yolun başında olduğu için fikirler, kullanım senaryoları ve eleştiriler en az kod kadar değerlidir. Önerilerinizi issue açarak paylaşabilirsiniz.
