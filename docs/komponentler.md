# Komponentler

Karta takılan her şey **komponenttir**: motor, enkoder, buton, sensör, I2C çipi. Kod onları görmez, yalnızca kartın
pinlerini bilir. Pinin nasıl olup da Gazebo'daki motoru döndürdüğü [nasil-calisir.md](nasil-calisir.md)'dedir.

1. [Hazır komponentler](#1-hazır-komponentler)
2. [Kendi komponentinizi yazmak](#2-kendi-komponentinizi-yazmak)
3. [Pinle bağlanan komponent](#3-pinle-bağlanan-komponent)
4. [I2C ve SPI komponenti](#4-i2c-ve-spi-komponenti)
5. [Komponentinizi paylaşmak](#5-komponentinizi-paylaşmak)
6. [Baştan sona bir örnek: sınır anahtarı](#6-baştan-sona-bir-örnek-sınır-anahtarı)

## 1. Hazır komponentler

Kod yazmadan, model dosyasında Halzebo'nun `<plugin>`'inin içine yazılır. Her `<component>` ayrı bir komponenttir:

```xml
<component type="HalzeboMotor">
  <pwm>9</pwm>                         <!-- kartın hangi pinlerine takılı -->
  <dir>8</dir>
  <joint>wheel_joint</joint>           <!-- Gazebo'da hangi eklemi döndürüyor -->
  <stall_torque>2.0</stall_torque>     <!-- Nm, dururken, tam gerilimde -->
  <no_load_speed>6.0</no_load_speed>   <!-- rad/s, yüksüz, tam gerilimde -->
  <max_torque>1.5</max_torque>         <!-- Nm, sürücünün akım sınırı -->
</component>
```

| `type` | Komponent | Alanları | Kodda |
|---|---|---|---|
| `HalzeboMotor` | DC motor ve PWM/yön sürücüsü | yukarıdakiler | `analogWrite(9, ...)`, `digitalWrite(8, ...)` |
| `HalzeboL298n` | L298N sürücüsünün bir kanalı ve DC motor | `ena`, `in1`, `in2`, `joint`, `stall_torque`, `no_load_speed` | `analogWrite(5, ...)`, `digitalWrite(7, HIGH)` |
| `HalzeboServo` | Hobi servosu | `pin`, `joint`, `min`, `max` (0 ve 180 derecedeki açı, rad), `stall_torque`, `no_load_speed` | `servo.write(90)` |
| `HalzeboEncoder` | A/B enkoder | `a`, `b`, `joint`, `ticks_per_rev` | `attachInterrupt(...)` |
| `HalzeboAs5600` | I2C açı sensörü (0x36) | `joint` | `Wire` ya da çipin kitaplığı |
| `HalzeboSwitch` | Sınır anahtarı | `pin`, `joint`, `above` ya da `below` (rad ya da m) | `digitalRead(4)`, `attachInterrupt(...)` |
| `HalzeboPotentiometer` | Ekleme bağlı potansiyometre | `pin`, `joint`, `min`, `max` (0 ve en büyük değerin okunduğu yer, rad ya da m) | `analogRead(A0)` |
| `HalzeboMcp3008` | SPI analog çevirici ve bir kanalındaki potansiyometre | `cs`, `channel`, `joint`, `min`, `max` | `SPI` ya da çipin kitaplığı |
| `HalzeboMpu6050` | I2C jiroskop ve ivmeölçer | `address` (0x68), `link` | `Wire` ya da çipin kitaplığı |
| `HalzeboUltrasonic` | HC-SR04 mesafe sensörü | `trig`, `echo`, `link`; isteğe bağlı `pose` | `pulseIn(11, HIGH)` |
| `HalzeboButton` | Buton | `pin`, `topic` | `digitalRead(5)`, `attachInterrupt(...)` |
| `HalzeboLed` | LED ya da röle | `pin`; `visual`, `topic` ya da ikisi | `digitalWrite(13, ...)` |

Alanların açıklaması her komponentin kendi dosyasının başındadır:
[`halzebo_components/components`](../src/halzebo/halzebo_components/components).

```bash
gz topic -t /button -m gz.msgs.Boolean -p 'data: true'   # butona basmak
gz topic -e -t /led                                      # LED'in seviyesini izlemek
```

`CMakeLists.txt`'te şu iki satır hepsini sketch'inizle birlikte derler; hangisinin takılacağını model dosyası belirler:

```cmake
find_package(halzebo_components REQUIRED)
halzebo_add_sketch(${PROJECT_NAME} arm DEVICES ${HALZEBO_COMPONENTS})
```

Hepsinin Gazebo'da otomatik testi vardır, ama hiçbiri gerçek çiple ya da motorla karşılaştırılmadı.

## 2. Kendi komponentinizi yazmak

Listede olmayan bir sürücüyü ya da sensörü, Halzebo'yu değiştirmeden projenizde bir C++ sınıfı olarak yazarsınız. Hazır
olanlar da aynı araçla yazılmıştır: kendinizinkine en çok benzeyeni `gazebo/` klasörünüze kopyalayıp sınıfın adını
değiştirerek başlayın.

| Komponentiniz karta nasıl bağlanıyor? | Başlangıç dosyası |
|---|---|
| PWM ve aç/kapa pinleriyle | [`l298n.cpp`](../src/halzebo/halzebo_components/components/l298n.cpp) |
| Süresi ölçülen darbeyle | [`ultrasonic.cpp`](../src/halzebo/halzebo_components/components/ultrasonic.cpp) (ölçen kod), [`servo.cpp`](../src/halzebo/halzebo_components/components/servo.cpp) (ölçen komponent) |
| Analog gerilimle | [`potentiometer.cpp`](../src/halzebo/halzebo_components/components/potentiometer.cpp) |
| I2C ile | [`as5600.cpp`](../src/halzebo/halzebo_components/components/as5600.cpp), ayarlı bir çip için [`mpu6050.cpp`](../src/halzebo/halzebo_components/components/mpu6050.cpp) |
| SPI ile | Yazmaçları varsa I2C'deki gibi, yoksa [`mcp3008.cpp`](../src/halzebo/halzebo_components/components/mcp3008.cpp) |
| CAN ya da ikinci bir seri portla | Henüz olmaz; önce sanal karta eklenmeleri gerekir |

Dosyayı `DEVICES`'a ekleyin. Yalnızca simülasyonda derlenir, gerçek karta gitmez:

```cmake
halzebo_add_sketch(${PROJECT_NAME} arm DEVICES ${HALZEBO_COMPONENTS} gazebo/surucum.cpp)
```

Sınıfın iki işlevi vardır:

- **`configure()`** açılışta bir kez çağrılır: alanları okur, pinleri takar, eklemi bulur.
- **`update()`** her fizik adımında, koddan hemen önce çağrılır. Kod sensörün o adımdaki değerini görür; motor ise yeni
  PWM'i bir fizik adımı (1 ms) sonra uygular.

Sonuna `HALZEBO_COMPONENT(Surucum)` yazınca model dosyasında `type="Surucum"` kullanılabilir. İki komponent aynı adı
taşıyamaz; hazır olanların adı bu yüzden `Halzebo` ile başlar.

### Ayarları okumak

- **Zorunlu alan için `halzebo::required<int>(sdf, "ena")`.** Alan yoksa ya da okunamıyorsa hata verir. Gazebo'nun kendi
  `sdf.Get<int>("ena")` işlevi ise sessizce 0 döndürür ve sürücünüz pin 0'a takılırdı.
- **Sıfırdan büyük olması gereken sayı için `halzebo::required_positive(sdf, "stall_torque")`**, `<joint>`'te adı yazılı
  eklem için `halzebo::required_joint(sdf, model, ecm)`. Eklem yoksa ileti, modeldekileri sayar.
- **İsteğe bağlı alan için `sdf.Get<double>("max_torque", 1.5).first`.** Alan yazılmamışsa 1,5 olur. Hangi alanların
  olduğunu yalnızca sınıfınız bildiği için, isteğe bağlı bir alanın adını yanlış yazarsanız Halzebo uyaramaz.

## 3. Pinle bağlanan komponent

Hazır L298N'i örnek alalım. Komponent iki yana bakar:

```mermaid
flowchart LR
    B["SANAL KART
halzebo::board
pin 5'te 0,675 PWM var"]
    L["KOMPONENT
HalzeboL298n sınıfı
tork hesaplar"]
    G["GAZEBO
gz::sim
arm_joint'i döndürür"]
    B -->|"in1_.duty()"| L -->|"joint_.SetForce(...)"| G
    G -->|"joint_.Velocity(...)"| L

    classDef kod fill:#fff3bf,stroke:#e67700,color:#212529
    classDef sim fill:#d0ebff,stroke:#1971c2,color:#212529
    classDef gz fill:#e9ecef,stroke:#495057,color:#212529
    class L kod
    class B sim
    class G gz
```

```cpp
class HalzeboL298n : public halzebo::Component {
    void configure(const sdf::Element& sdf, const gz::sim::Model& model,
                   gz::sim::EntityComponentManager& ecm) override
    {
        ena_.connect(halzebo::required<int>(sdf, "ena"));   // in1 ve in2 de böyle
        stall_torque_ = halzebo::required_positive(sdf, "stall_torque");
        joint_ = halzebo::required_joint(sdf, model, ecm);
        joint_.EnableVelocityCheck(ecm);
        // ...
    }

    void update(gz::sim::EntityComponentManager& ecm) override
    {
        const auto velocity = joint_.Velocity(ecm);
        const double speed = velocity && !velocity->empty() ? (*velocity)[0] : 0.0;
        const double voltage = in1_.duty() - in2_.duty();
        const double torque = stall_torque_ * (voltage - speed / no_load_speed_);
        joint_.SetForce(ecm, {ena_.duty() * torque});
    }

    halzebo::board::Pin ena_, in1_, in2_;
    // ...
};
HALZEBO_COMPONENT(HalzeboL298n)
```

IN1 pin 5'te, `stall_torque` 2,0 iken kod `analogWrite(5, 172)` derse, kol dururken:

| Adım | Ne olur? |
|---|---|
| Sanal kart | Pin 5'in oranı 172 / 255 = 0,675 olur |
| `update()` pinleri okur | ENA 1, IN1 0,675, IN2 0 |
| `update()` torku hesaplar | 1 × 2,0 × (0,675 − 0 − 0 / 6) = 1,35 Nm |
| Gazebo | Ekleme 1,35 Nm uygular, kol hızlanır |

Formül veri sayfasındaki davranışı verir: ENA düşükken motor **serbest** kalır; ENA yüksek, IN1 ile IN2 aynıyken
**frenler**. Bu yüzden kolun hedefte durması için PWM'i ENA'ya değil IN uçlarına verin.

### Pinle neler yapılabilir?

| Komponentte | Ne işe yarar? | Örnek |
|---|---|---|
| `pin.duty()` | Pindeki PWM oranı, 0 ile 1 arası | Motor sürücüsü |
| `pin.level()` | Pin yüksek mi? | LED, röle |
| `pin.on_change(...)` | Pin her değiştiğinde haber verir | Step motorun STEP darbeleri |
| `pin.write(true)` | Pini komponent sürer, kod `digitalRead` ya da kesmeyle görür | Enkoder, anahtar |
| `pin.write_at(an, true)` | `write` gibi, ama kartın saati o ana gelince | HC-SR04'ün yankısı |
| `pin.write_analog(0.33)` | Pindeki gerilimi komponent belirler, kod `analogRead` ile okur | Potansiyometre, pil gerilimi |

- **`on_change` kısa darbeleri de yakalar.** Kod 1 ms içinde 50 darbe yollarsa 50'sinin de yükselişi ve düşüşü,
  mikrosaniye zamanıyla gelir. Yalnızca `level()`'e bakan komponent bunları kaçırır. Bu işlevin içinde Gazebo'ya
  erişemezsiniz; darbeleri sayın, sayıyı `update()` içinde kullanın.
- **`write` ya da `write_analog` eden komponent ilk seviyeyi `configure()` içinde yazar.** Unutursanız Halzebo bunu söyler.
- **Arka arkaya yazılan kenarların her biri kesme olur.** Kesme işlevi pinleri o kenarın anındaki hâliyle okur.
- **`update()` koddan hemen önce çalışır.** Kod sensörün o adımdaki değerini görür; motor ise yeni PWM'i bir fizik adımı
  (1 ms) sonra uygular.
- **Eklemin konumu ve hızı ilk `update()`'te henüz boştur.** Gazebo onları ilk fizik adımında hesaplar.

### Süresi ölçülen darbe

HC-SR04 mesafeyi sayı olarak değil, bir darbenin süresi olarak söyler. Kod önce TRIG'i 10 µs yükseltir, sensör ses yollar.
Yankı dönene kadar da ECHO'yu yüksek tutar. 1 m ötedeki duvar için:

| Adım | Ne olur? |
|---|---|
| Kod TRIG'i düşürür | `on_change`, düştüğü anı verir: `change.time_us` |
| Komponent yolu hesaplar | Ses 1 m gider, 1 m döner: 2 / 343 = 5831 µs |
| Komponent darbeyi ısmarlar | `echo_.write_at(start, true)`, `echo_.write_at(start + 5831, false)` |
| Kod | `pulseIn(ECHO, HIGH)` 5831 döndürür |

Darbe fizik adımına yuvarlanmaz; 1 ms'lik adımla bile mesafe milimetrenin altında doğrudur. Kod `pulseIn` yerine kesme
kullanırsa kesme de tam o anda gelir. Bütünü [`ultrasonic.cpp`](../src/halzebo/halzebo_components/components/ultrasonic.cpp)'dedir;
uzaklığı Gazebo'nun fizik motoru, sensörden çıkan ışınlarla ölçer.

`Servo` ve `tone` ters yöndedir: darbeyi kart üretir, komponent `on_change` ile ölçer
([`servo.cpp`](../src/halzebo/halzebo_components/components/servo.cpp)).

### Analog sensör

Analog pinde yalnızca yüksek ve düşük değil, aradaki gerilimler de vardır. Kart gerilimi ölçüp sayıya çevirir. Komponent
gerilimin kendisini değil, **kartın ölçebildiği en yüksek gerilime oranını** yazar. 3,3 V'luk kartta 1,1 V veren bir
sensör:

```cpp
void update(gz::sim::EntityComponentManager&) override { pin_.write_analog(1.1 / 3.3); }
```

| Adım | Ne olur? |
|---|---|
| Komponent | Pine 0,333 yazar |
| Sanal kart | 0,333 × 1024 = 341,3; kesri atar |
| Kod | `analogRead(A0)` 341 döndürür |

Ölçüm kusursuzdur. Gürültüyü denemek isterseniz onu komponentte kendiniz ekleyin.

## 4. I2C ve SPI komponenti

I2C ya da SPI ile konuşan bir çipi, içinde numaralı kutular olan bir dolap gibi düşünün. Bu kutulara **yazmaç** denir. Kod kutulara sayı
yazar ya da kutulardan sayı okur, konuşma bundan ibarettir. Hangi kutuda ne olduğunu çipin veri sayfası söyler.

Komponenti yazmak, bu dolabı Gazebo'ya bağlamaktır:

```mermaid
flowchart LR
    K["KOD
Wire.write, Wire.read"]
    Y["YAZMAÇLAR
numaralı kutular"]
    U["update()
sizin yazdığınız işlev"]
    G["GAZEBO
eklemler, gövdeler"]
    K <-->|"Halzebo taşır"| Y
    Y <--> U
    U <--> G

    classDef kod fill:#fff3bf,stroke:#e67700,color:#212529
    classDef sim fill:#d0ebff,stroke:#1971c2,color:#212529
    classDef gz fill:#e9ecef,stroke:#495057,color:#212529
    class K,U kod
    class Y sim
    class G gz
```

Çip de öbürleri gibi bir `halzebo::Component`'tir: `configure()` açılışta bir kez, `update()` her fizik adımında, koddan
hemen önce çağrılır. Yalnızca pinin yerini yazmaç tablosu alır. `update()` içinde iki yönden birine gidersiniz:

- **Sensörse** Gazebo'dan ölç, yazmaca koy: `registers_.set(...)`
- **Motorsa** yazmacı oku, Gazebo'ya uygula: `registers_.get(...)`

### En kısa örnek

Hep 25 derece gösteren bir TMP102 sıcaklık sensörü. Gazebo'da sıcaklık olmadığı için değer sabittir:

```cpp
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

Kod bunu bilmez: `Wire` ya da çipin hazır kitaplığıyla, gerçek çiple konuşur gibi konuşur. Saniyede 90 derece dönen bir
tablada, hazır MPU6050'nin bir ölçümünün yolu şöyledir:

```mermaid
sequenceDiagram
    participant G as Gazebo
    participant C as mpu6050.cpp (komponent)
    participant W as Wire (sanal kart)
    participant K as Kod ve hazır kitaplık

    G->>C: tablanın hızı 1,571 rad/s
    C->>C: 90 derece/s × 65,5 = 5895
    C->>C: yazmaçlara koy, 0x17 ve 0x07
    K->>W: 0x68'deki çipten 14 bayt oku
    W->>C: yazmaçları ver
    C-->>W: ... 0x17 0x07
    W-->>K: 14 bayt
    K->>K: 5895 / 65,5 = 90 derece/s
```

Kitaplık internetten indirilen MPU6050 kitaplığıdır ve değiştirilmemiştir. Baytlar gerçek çipinkiyle aynı düzende
geldiği için farkı anlamaz.

### SPI'da ne değişir?

Yazmaç tablosu aynıdır, hat değişir:

| | I2C | SPI |
|---|---|---|
| Kod çipi nasıl seçer? | Adresiyle: `Wire.beginTransmission(0x68)` | Seçme piniyle (CS): `digitalWrite(10, LOW)` |
| Model dosyasında | `<address>0x68</address>` | `<cs>10</cs>` |
| Komponentte | `halzebo::board::I2cRegisters` (`halzebo/i2c.hpp`) | `halzebo::board::SpiRegisters` (`halzebo/spi.hpp`) |
| Takmak | `registers_.connect(adres)` | `registers_.connect(cs)` |
| Okuma mı, yazma mı? | Hat söyler | İlk baytın üst biti: 1 okuma, 0 yazma |

- **CS pinini kod HIGH yapana kadar da çip seçili değildir**, modüllerdeki direnç gibi.
- **SPI modu denetlenir.** `connect(cs)` çipin mod 0 ve 3'ü anladığını varsayar, çoğu çip böyledir. Başkaysa yazın:
  `connect(cs, {1})`. Kod yanlış modla konuşursa uyarılır ve 0xFF okur.
- **Bir konuşmada okunan baytlar aynı ölçümündür.** Konuşma sürerken `update()` yeni ölçüm yazsa da kod, CS'in düştüğü
  andakini okumayı sürdürür.
- **SCK, MISO ve MOSI pinleri denetlenmez.** Simülasyonda hat tektir. Uno'da bunlar 13, 12 ve 11'dir; oraya LED takmayın.

### Özel yazmaçlar ve yazmacı olmayan çipler

- **Yazınca ya da okununca bir şey olan yazmaçlar** için `on_write` ve `on_read` haber verir. MPU6050'nin sıfırlama biti:

  ```cpp
  registers_.on_write([this](std::uint8_t number, std::uint8_t value) {
      if (number == 0x6B && (value & 0x80)) {
          power_on();   // yazmaçları açılıştaki değerlerine döndüren işleviniz
      }
  });
  ```

- **Yazmaç düzenine uymayan çiplerde** baytları kendiniz işlersiniz: `halzebo::board::I2c` ya da `halzebo::board::Spi`.
  Örneği [`mcp3008.cpp`](../src/halzebo/halzebo_components/components/mcp3008.cpp)'dir.
- **Kesme ucu olan çipte** aynı sınıfa bir de `halzebo::board::Pin` koyun, ölçüm hazır olunca `write(...)` edin.
- Bu işlevler kod çalışırken çağrılır, içlerinde Gazebo'ya erişemezsiniz. Gazebo işini `update()`'e bırakın.

### Bilinmesi gerekenler

- **Yazmaçları çipin veri sayfasından alın.** Hiç `set` edilmemiş yazmaca dokunan kod için terminale bir uyarı yazılır.
- **Hattın süresi sayılır.** 100 kHz I2C'de 14 bayt okumak 1,5 ms sürer, `loop()` simülasyonda da yavaşlar.
- **Veri sayfasını yanlış anlarsanız** aynı hata hem kodda hem komponentte olabilir ve simülasyon bunu göstermez.
  Kodda hazır kitaplık kullanmak bu olasılığı azaltır.

## 5. Komponentinizi paylaşmak

Birden çok projede kullanacağınız komponenti ayrı bir pakete koyarsınız. Paket dört dosyadır; örnekteki komponent
yukarıdaki `Tmp102`'dir.

**`src/my_components/components/tmp102.cpp`:** komponentin kendisi.

**`src/my_components/cmake/components.cmake`:** komponentlerin ve istedikleri kitaplıkların listesi. Kullanan projede de
çalıştığı için `${PROJECT_NAME}` yerine paketin adı yazılır:

```cmake
if(NOT TARGET my_components::components)
  add_library(my_components::components INTERFACE IMPORTED)
  target_sources(my_components::components INTERFACE
    "${CMAKE_CURRENT_LIST_DIR}/../components/tmp102.cpp")
  # Komponent bir kitaplık istiyorsa: üstte find_package(angles REQUIRED), burada
  # target_link_libraries(my_components::components INTERFACE angles::angles)
endif()
```

**`src/my_components/CMakeLists.txt`:**

```cmake
cmake_minimum_required(VERSION 3.20)
project(my_components C CXX)

find_package(ament_cmake REQUIRED)
find_package(halzebo_arduino REQUIRED)

install(DIRECTORY components DESTINATION share/${PROJECT_NAME})
ament_export_dependencies(halzebo_arduino)
ament_package(CONFIG_EXTRAS cmake/components.cmake)
```

**`src/my_components/package.xml`:** komponentin istediği kitaplıkları da `<depend>` ile buraya yazın, `rosdep` kursun:

```xml
<package format="3">
  <name>my_components</name>
  <version>0.0.0</version>
  <description>Komponentlerim</description>
  <maintainer email="you@example.com">you</maintainer>
  <license>TODO</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <depend>halzebo_arduino</depend>
  <export><build_type>ament_cmake</build_type></export>
</package>
```

Paketi kullanan onu çalışma alanının `src/` klasörüne koyar, `package.xml`'ine
`<build_depend>my_components</build_depend>` ve `CMakeLists.txt`'ine şu iki satırı yazar:

```cmake
find_package(my_components REQUIRED)
halzebo_add_sketch(${PROJECT_NAME} arm DEVICES ${HALZEBO_COMPONENTS} my_components::components)
```

Komponent kaynak olarak paylaşılır, kullanan projenin koduyla birlikte derlenir. Sınıfa ayırt edici bir ad verin. Testi
için [`halzebo_components/test`](../src/halzebo/halzebo_components/test) örnek olur: komponentleri Gazebo'da penceresiz dener.

## 6. Baştan sona bir örnek: sınır anahtarı

Açılışta kolunun nerede olduğunu bilmeyen robotlar, kolu bir anahtara değene kadar sürüp orayı sıfır sayar. Bunu
kuralım. Önce README'deki [Kendi projeniz](../README.md#kendi-projeniz) komutlarıyla örneği `src/my_robot` olarak
kopyalayın, sonra iki dosyayı değiştirin.

**Komponenti ekleyin.** `gazebo/arm.sdf`'te, öbür `<component>`'lerin yanına:

```xml
<component type="HalzeboSwitch">
  <pin>4</pin>
  <joint>arm_joint</joint>
  <above>0.80</above>
</component>
```

**Kodu yazın.** `arm/arm.ino`'nun yeni içeriği:

```cpp
// Kolu sınır anahtarına kadar götürür, orayı sıfır sayar, sonra 0.5 radyan geri çekilir.
const int MOTOR_PWM = 9;
const int MOTOR_DIR = 8;
const int LED = 13;
const int LIMIT_SWITCH = 4;
const int ENCODER_A = 2;
const int ENCODER_B = 3;

const float RADIANS_PER_TICK = 2 * PI / 4000;

volatile long ticks = 0;

void setup() {
  Serial.begin(115200);
  pinMode(MOTOR_PWM, OUTPUT);
  pinMode(MOTOR_DIR, OUTPUT);
  pinMode(LED, OUTPUT);
  pinMode(LIMIT_SWITCH, INPUT);
  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), onEncoderA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B), onEncoderB, CHANGE);

  drive(0.15);
  while (digitalRead(LIMIT_SWITCH) == LOW) {}  // anahtara değene kadar bekle
  drive(0);
  const float pressed = armAngle();
  delay(500);
  Serial.print("anahtar ");
  Serial.print(pressed, 3);
  Serial.print("  durdu ");
  Serial.println(armAngle(), 3);

  noInterrupts();
  ticks = 0;  // sıfır noktası artık burası
  interrupts();
  digitalWrite(LED, HIGH);
}

void loop() {
  drive(constrain(-0.5 - armAngle(), -0.3, 0.3));
  static unsigned long last = 0;
  if (millis() - last >= 1000) {
    last = millis();
    Serial.println(armAngle(), 3);
  }
}

// duty: -1 (tam geri) .. 1 (tam ileri)
void drive(float duty) {
  digitalWrite(MOTOR_DIR, duty >= 0 ? HIGH : LOW);
  analogWrite(MOTOR_PWM, fabs(duty) * 255);
}

float armAngle() {
  noInterrupts();
  const long count = ticks;
  interrupts();
  return count * RADIANS_PER_TICK;
}

void onEncoderA() { ticks = ticks + (digitalRead(ENCODER_A) != digitalRead(ENCODER_B) ? 1 : -1); }
void onEncoderB() { ticks = ticks + (digitalRead(ENCODER_A) == digitalRead(ENCODER_B) ? 1 : -1); }
```

**Çalıştırın.** Seri portu, Gazebo açıkken ikinci bir terminalde okuyun:

```bash
colcon build --symlink-install --packages-up-to my_robot && source install/setup.bash
gz sim -r src/my_robot/gazebo/arm.sdf
cat /tmp/halzebo-arm      # ikinci terminalde
```

```
anahtar 0.800  durdu 0.840
0.000
-0.498
-0.498
```

Çıktı, koda bakınca görünmeyen iki şey söylüyor:

- **Kol anahtara değdiği yerde durmuyor.** 0,800'de değiyor, 0,840'ta duruyor. Anahtarın hemen arkasında mekanik bir
  dayama olsaydı kol ona çarpardı. Çözüm anahtara daha yavaş yaklaşmaktır.
- **Hedef −0,5 iken kol −0,498'de kalıyor.** Hata küçülünce `fabs(duty) * 255` 1'in altına iner, `analogWrite` tam sayı
  aldığı için 0 olur ve motor durur.

Kopyayla gelen `test/test_arm.py` eski kolun hareketini bekler; `colcon test` için onu da yeni harekete uyarlayın.
