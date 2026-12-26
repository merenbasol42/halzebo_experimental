# Halzebo Experimental

Bu repo, Halzebo'nun geliştirilmesi ve denenmesi için oluşturulmuş bir çalışma alanıdır. **Halzebo'nun kendi reposu değildir.** Buradaki kodlar deneme amaçlıdır.

## Çalışma alanı

Repo kökü doğrudan bir colcon çalışma alanıdır (ROS 2 Jazzy, Gazebo Harmonic). Deneme robotu
[Kasva](https://github.com/merenbasol42/kasva_ws)'dır; modeli ve dünyaları kendi reposundan gelir.

| Paket | Görevi |
|---|---|
| `src/halzebo` | HAL arayüzü (`hal.hpp`) ve MCU kodunu çalıştıran Gazebo eklentisi. Robottan habersizdir. |
| `src/kasva_halzebo` | Kasva'nın MCU kodu (`firmware/`), motor ve enkoder yapılandırması (`config/`), ROS köprüsü ve launch dosyası |

`kasva_halzebo`, `halzebo`'yu kullanabilir, tersi olmaz. Halzebo olgunlaştığında kendi reposuna böyle taşınabilecek.

### Kurulum

Önce Kasva derlenir, sonra bu çalışma alanı onun üstüne kurulur. İki repo yan yana durmalıdır:

```bash
git clone https://github.com/merenbasol42/kasva_ws.git ../kasva_ws    # yoksa
source /opt/ros/jazzy/setup.bash
(cd ../kasva_ws && rosdep install --from-paths src --ignore-src -r -y && colcon build --symlink-install)

source ../kasva_ws/install/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
```

### Çalıştırma

Her yeni terminalde `source install/setup.bash`; `kasva_ws`'yi de kendisi yükler.

```bash
ros2 launch kasva_halzebo gazebo.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # başka bir terminalde
```

Tuşu basılı tutun: MCU kodu 0.6 saniye komut almazsa robotu durdurur (`drive:=gz` durdurmaz).

| Launch argümanı | Varsayılan | Açıklama |
|---|---|---|
| `drive` | `halzebo` | Tekerlekleri kim sürüyor: `halzebo` (Kasva'nın MCU kodu) veya karşılaştırma için `gz` (Gazebo'nun hazır DiffDrive eklentisi) |
| `world` | `warehouse` | `kasva_simulate` paketindeki dünya: `warehouse`, `factory`, `highbay`, `shipping` |
| `headless` | `false` | `true` ise Gazebo arayüzü açılmaz |
| `rviz` | `true` | `false` ise RViz açılmaz |
| `nvidia` | `false` | `true` ise Gazebo ve RViz NVIDIA kartında çizilir (çift ekran kartlı bilgisayarlar için) |

### Test

```bash
colcon test && colcon test-result --verbose
```

MCU kodu iki ayrı ortamda denenir: `test_firmware` Gazebo'suz, sahte bir HAL ile; `test_kasva.py`
Gazebo'da, Kasva'nın üstünde. İkisi de pencere ve donanım istemez.

### MCU kodunu değiştirmek

`src/kasva_halzebo/firmware/app.hpp` uygulamanın kendisidir, donanıma yalnızca
[`hal.hpp`](src/halzebo/include/halzebo/hal.hpp) ile erişir. Değiştirip yeniden derleyin, simülasyonu
yeniden başlatın. Motorların ve enkoderlerin hangi eklemde olduğu, motor
sürücülerinin pinleri ve motor sınırları `src/kasva_halzebo/config/halzebo.yaml` içindedir.

Kod Gazebo sürecinin içinde çalışır. Durdurup incelemek için simülasyonu `headless:=true` ile
açın, `sudo gdb -p $(pgrep -f '^gz sim')` ile bağlanın, `break kasva::App::step` ve `continue` yazın.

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
HALZEBO_APP(kasva::App, halzebo::GazeboBoard)         // Gazebo: firmware/gazebo_main.cpp

static EspBoard board; static kasva::App app{board};  // ESP32: açılışta app.init(), her 10 ms'de app.step()
```

ESP32 örneği arayüzü gösteren bir taslaktır; depoda çalışan bir `EspHal` henüz yok.

### Kendi sensörünüzü eklemek

Halzebo'yu değiştirmeniz gerekmez. Sensörün simülasyonda ne kadar ayrıntı istediğine göre üç yol var.

**1. Sınır anahtarı, buton:** `halzebo.yaml`'a yazılır, uygulama `board_.hal.gpio_read(4)` ile okur.

```yaml
inputs:
  - {pin: 4, joint: lift_joint, above: 0.30}   # konum 0.30'u geçince yüksek (tersi: below)
  - {pin: 5, topic: /kasva/estop}              # gz topic -t /kasva/estop -m gz.msgs.Boolean -p 'data: true'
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

Kendi robotunuz için `kasva_halzebo` örnek alınabilir: uygulama CMake'te `halzebo_add_app` ile
derlenir, eklenti robotun modeline `<plugin filename="halzebo-system" name="halzebo::System">`
olarak eklenir. Kararlar ve nedenleri: [docs/tasarim.md](docs/tasarim.md).

## Halzebo nedir?

**MCU kodunuzu, robotunuz daha ortada yokken Gazebo'da test edin.**

Halzebo, mikrodenetleyici (MCU) yazılımını Gazebo simülasyonuna bağlamayı amaçlayan bir projedir. Adı HAL (donanım soyutlama katmanı) ve Gazebo kelimelerinin birleşiminden gelir.

> **Durum:** Erken deneme. Aşağıda anlatılanlar hedeflerdir; bugün yalnızca ilk dilimi çalışıyor.
>
> - **Çalışıyor:** MCU kodu Gazebo'da motorları gerilim ve tork sınırlarıyla sürüyor, enkoder, IMU ve anahtar okuyor, seri port üzerinden ROS 2 ile haberleşiyor; aynı kod Gazebo'suz da test ediliyor.
> - **Henüz yok:** gerçek MCU'da çalışan HAL, CAN, I2C ve analog giriş, Kasva'nın lift'i, aynı uygulamayı birden çok robotta çalıştırma, bloklayan (`while(1)`, `delay`) MCU kodu.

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