# Halzebo Experimental

**Arduino kodunuzu, robotunuz daha ortada yokken Gazebo'da çalıştırın; sonra aynı dosyayı gerçek karta yükleyin.**

Halzebo, mikrodenetleyici (MCU) yazılımını Gazebo simülasyonuna bağlar. Adı HAL (donanım soyutlama
katmanı) ve Gazebo kelimelerinin birleşiminden gelir; HAL olarak Arduino'yu kullanır.

> **Durum:** Erken deneme. Bu repo Halzebo'nun geliştirildiği çalışma alanıdır, kendi reposu değildir.
>
> - **Çalışıyor:** Arduino sketch'i Gazebo'da motorları gerilim ve tork sınırlarıyla sürüyor, servo döndürüyor, enkoder, anahtar, potansiyometre, mesafe sensörü (HC-SR04) ve IMU (MPU6050) okuyor, LED yakıyor, seri porttan haberleşiyor. Kendi komponentinizi (motor sürücüsü, sensör, I2C ya da SPI çipi) yazabiliyorsunuz. `delay()` ve bekleyen döngüler simülasyonu durdurmuyor.
> - **Henüz yok:** gerçek motorlarla deneme, CAN, ikinci bir seri port (`Serial1`), aynı kodu birden çok robotta çalıştırma.

## 5 dakikada başla

Önce [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) kurulu olmalıdır. Gazebo Harmonic'i aşağıdaki `rosdep`
kurar; Gazebo yoksa yaklaşık 400 MB iner. Repo kökü doğrudan bir colcon çalışma alanıdır:

```bash
git clone https://github.com/merenbasol42/halzebo_experimental.git
cd halzebo_experimental
source /opt/ros/jazzy/setup.bash
sudo apt update && rosdep update   # rosdep'i ilk kez kullanıyorsanız önce: sudo rosdep init
rosdep install --from-paths src/halzebo --ignore-src -y
source /opt/ros/jazzy/setup.bash   # yeniden: az önce kurulan Gazebo ancak böyle bulunur
colcon build --symlink-install --packages-up-to halzebo_example
source install/setup.bash
gz sim -r src/halzebo/halzebo_example/gazebo/arm.sdf
```

Tek motorlu bir kol 3 saniyede bir 0 ile 1 radyan arasında gidip gelir, hedefe varınca LED yanar.
Kolu süren, [`arm.ino`](src/halzebo/halzebo_example/arm/arm.ino) içindeki Arduino kodudur:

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

Hedefi değiştirip aynı `colcon build` satırıyla yeniden derleyin ve Gazebo'yu yeniden açın. Kodun
`Serial`'e yazdıkları için, simülasyon açıkken: `cat /tmp/halzebo-arm`.

### Aynı kodu gerçek karta yüklemek

`arm/arm.ino`'yu Arduino IDE'de açıp yükleyin ya da [PlatformIO](https://platformio.org) kullanın:

```bash
cd src/halzebo/halzebo_example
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
cp -r src/halzebo/halzebo_example src/my_robot
sed -i 's/halzebo_example/my_robot/' src/my_robot/{package.xml,CMakeLists.txt,gazebo/arm.sdf}
colcon build --symlink-install --packages-up-to my_robot && source install/setup.bash
gz sim -r src/my_robot/gazebo/arm.sdf
```

`--packages-up-to` yalnızca o paketi ve gerekenleri derler. Yazmazsanız büyük örnek [tamr](#büyük-örnek-tamr) da derlenir;
o, ek paketler ister.

| Dosya | İçinde ne var |
|---|---|
| `arm/arm.ino` | Arduino kodunuz. Simülasyonda da kartta da aynı dosya |
| `gazebo/arm.sdf` | Robotun modeli, hangi kodun çalışacağı ve kablolama: hangi motor, enkoder, buton ve LED kartın hangi pininde |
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

Kendi modelinizde eklentiyi `<model>` içine yazın:

```xml
<plugin filename="halzebo-system" name="halzebo::System">
  <app>libmy_robot.so</app>         <!-- derlenmiş kod: lib<proje adı>.so -->
  <period_us>1000</period_us>       <!-- kod en çok bu kadar aralıkla çalışır; fizik adımının tam katı olmalı -->
  <serial>/tmp/robot-mcu</serial>   <!-- isteğe bağlı: bilgisayarın açacağı seri port -->
  <!-- karta takılı komponentler buraya -->
</plugin>
```

Karta takılan motor, enkoder, sensör ve LED'ler `<plugin>`'in içine birer `<component>` olarak yazılır. On iki tanesi
hazırdır (L298N, servo, HC-SR04, MPU6050...), olmayanı kendiniz yazarsınız: [docs/komponentler.md](docs/komponentler.md).

> **İçinde hiçbir Arduino işlevi çağrılmayan bekleme Gazebo'yu dondurur:** `while (!bayrak);` yerine
> `while (!bayrak) yield();` yazın. Kart farkları ve öbür sınırlar:
> [nasil-calisir.md, 5. bölüm](docs/nasil-calisir.md#5-kod-yazarken-bilinmesi-gerekenler).

## Belgeler

| Ne arıyorsunuz? | Nerede? |
|---|---|
| Hazır komponentler, kendi komponentinizi yazmak ve paylaşmak | [docs/komponentler.md](docs/komponentler.md) |
| Pine yazılan PWM Gazebo'daki motoru nasıl döndürüyor, hata iletileri, sınırlar | [docs/nasil-calisir.md](docs/nasil-calisir.md) |
| İçeride nasıl kurulu, neden böyle yapıldı? | [docs/tasarim.md](docs/tasarim.md) |
| Bütün bir robot | [src/tamr/README.md](src/tamr/README.md) |

```
src/halzebo/   halzebo              Gazebo eklentisi
               halzebo_arduino      sanal kart: Arduino işlevleri, pinler, I2C ve SPI
               halzebo_components   hazır komponentler
               halzebo_example      kopyalanacak küçük proje
src/tamr/      Halzebo'yu kullanan robot
```

`tamr` Halzebo'yu kullanır, tersi olmaz: Halzebo olgunlaştığında `src/halzebo` kendi reposuna taşınabilecek.

## Büyük örnek: tamr

[`src/tamr`](src/tamr) bütün bir robottur: iki tahrik tekerlekli, lidarlı, kameralı ve
IMU'lu bir AMR. Kart kodu [`tamr.ino`](src/tamr/tamr_firmware/tamr/tamr.ino) bir Arduino sketch'idir, seri porttan ROS 2 ile konuşur; üstünde odometri, SLAM ve Nav2 çalışır.

```bash
rosdep install --from-paths src --ignore-src -y
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash
ros2 launch tamr_gazebo sim.launch.py slam:=true
```

## Test

```bash
colcon test --packages-up-to halzebo_example && colcon test-result --verbose
```

`--packages-up-to` olmadan `tamr` dahil hepsi denenir; önce hepsi derlenmiş olmalıdır. Testlerin hiçbiri pencere ve donanım
istemez. Önce `source install/setup.bash` yapılmış olmalıdır.

## Neden?

Robotların çoğunda iki bilgisayar birlikte çalışır: navigasyonu yapan **edge device** ile motorları sürüp sensörleri okuyan
**MCU**. İlki Gazebo'da rahatça denenir. MCU'nun işini ise simülasyonda genellikle hazır bir eklenti üstlenir ve robotta
çalışacak asıl kod hiç denenmemiş olur: hataları ancak gerçek robotta, bazen bir motoru yakarak ortaya çıkar.

Halzebo MCU kodunu taklit etmek yerine **kodun kendisini** çalıştırır:

```
                Arduino kodu
                     │
              Arduino işlevleri
              ┌──────┴──────┐
       Gerçek donanım     Gazebo
```

Bir MCU emülatörü değildir: işlemcinin iç yapısını, gerçek kesme zamanlamasını ve elektriksel sorunları göstermez. Gerçek
donanım testlerinin yerini almaz; donanıma geçmeden önce olabildiğince çok hatayı yakalar.

## Katkı

Proje henüz yolun başında olduğu için fikirler, kullanım senaryoları ve eleştiriler en az kod kadar değerlidir. Önerilerinizi issue açarak paylaşabilirsiniz.
