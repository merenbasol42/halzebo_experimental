# Halzebo: mimari ve değerlendirme raporu

> **Arşiv.** Bugünkü sürümü anlatmaz; ölçümleri ve değerlendirmesi için saklanıyor.

27 Aralık 2026, `9185e82` sürümü; anlattığı `hal.hpp` yolu ve `halzebo.yaml` sonradan silindi, bugünkü yapı
[`nasil-calisir.md`](../nasil-calisir.md)'dedir. Bu rapor Halzebo'nun nasıl çalıştığını anlatır ve iki soruyu yanıtlar: bir
robot geliştiricisi bunu neden kullansın, proje yapılmaya değer mi?

## Kısa cevap

**Evet, yapılmaya değer; ama henüz başkasına önerilecek durumda değil.**

- **Çözdüğü sorun gerçek.** Gazebo'da genellikle robotun bilgisayarındaki kod denenir, mikrodenetleyicideki
  (MCU) kodun yerine hazır bir eklenti geçer. Halzebo o kodun kendisini çalıştırır.
- **Katkısı ölçülebiliyor.** MCU koduna bilerek 14 hata ekledim. Dördünü yalnızca Halzebo yakaladı, üçünü
  yalnızca Gazebo'suz birim testi. İkisi birbirinin yerini tutmuyor.
- **Fikir yeni değil.** ROSflight, PX4 ve ArduPilot aynı şeyi uçuş kontrolcüleri için yıllardır yapıyor.
  Halzebo'nun farkı, tek bir ürüne bağlı olmaması ve pin düzeyinde çalışması.
- **En büyük eksik kanıt.** Kod hiçbir gerçek motoru döndürmedi. "Simülasyonda çalışan robotta da çalışır"
  sözü bugün bir varsayım.

İlk yapılacak iş yeni özellik değil, tek bir gerçek motorla karşılaştırmadır ([ayrıntı](#yapılmaya-değer-mi)).

## Sorun

Bir mobil robotta genellikle iki bilgisayar vardır. Büyük olan harita çıkarır ve yol planlar. Küçük olan,
yani MCU, motorları sürer, enkoderleri okur, bağlantı kopunca robotu durdurur.

Gazebo'da robot sürmenin alışılmış yolları MCU'yu atlar:

- **DiffDrive eklentisi** hız komutunu alıp tekerlekleri kendisi döndürür.
- **gz_ros2_control** denetleyicinin istediği hızı ya da torku
  [ekleme olduğu gibi uygular](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html).

İkisi de yol planlama denemek için yeterlidir. Ama hız denetimi, ivme sınırı, acil durdurma, zaman aşımı ve seri
port protokolü hiç çalışmamış olur. Bunlar ilk kez gerçek robotta, motorlar bağlıyken denenir.

## Mimari

![Aynı uygulama kodu HAL üzerinden ya Gazebo'ya ya gerçek karta bağlanır](rapor/mimari.png)

Uygulama donanıma yalnızca HAL (donanım soyutlama katmanı) üzerinden erişir. HAL'in altında simülasyonda Gazebo,
robotta gerçek çip vardır. Uygulama dosyası ikisinde de aynıdır, içinde `#ifdef` yoktur.

| Parça | Görevi | Dosya |
|---|---|---|
| HAL | Uygulamanın gördüğü yedi işlev | `hal.hpp` |
| Eklenti | MCU kodunu yükler, simülasyon saatiyle çalıştırır, eklemlere bağlar | [`System.cc`](../../src/halzebo/halzebo/src/System.cc) |
| Motor modeli | PWM oranını ve hızı torka çevirir | `Motor.hh` |
| Yapılandırma | Hangi motor ve sensör hangi numarada | `Config.cc` |
| Sanal seri port | Bilgisayardaki yazılımın bağlandığı `/tmp/...` portu | [`SerialPort.cc`](../../src/halzebo/halzebo/src/SerialPort.cc) |
| ESP32 karşılığı | Aynı yedi işlev, gerçek çipte | `esp32_hal.cpp` |

Halzebo'nun tamamı yaklaşık 1500 satırdır, testleri 600 satır.

### HAL

Yedi işlev vardır: `pwm_write`, `gpio_write`, `gpio_read`, `encoder_ticks`, `time_us`, `serial_read`,
`serial_write`. HAL'de "motor" yoktur, çünkü gerçek MCU'da da yoktur. Uygulama PWM kanalını ve yön pinini sürer,
bu sayede ters bağlanmış bir kanal simülasyonda da görülür.

Hangi donanımın kullanılacağı derlerken bellidir (CRTP). Sanal işlev, heap ve istisna gerekmez. Bedeli, uygulamanın
C++ şablonu olarak yazılmasıdır.

### Zaman

![10 ms'de bir sensör okuma ve step, her 1 ms'de motor modeli ve fizik](rapor/zamanlama.png)

MCU kodu ayrı bir süreçte değil, Gazebo'nun fizik döngüsünde çalışır. Her 10 ms'de bir sensörler okunur ve `step()`
çağrılır, motor modeli ise her fizik adımında (1 ms) torku yeniden hesaplar.

- **Kazancı:** sonuç bilgisayarın hızına bağlı değildir. Aynı komutlar aynı anda verilirse iki çalıştırma bit
  düzeyinde aynıdır, bunu denetleyen testler vardır. Gazebo duraklayınca MCU da durur, gdb ile adım adım
  incelenebilir.
- **Bedeli:** `step()` işini bitirip dönmelidir. İçinde `delay()` ya da `while(1)` olan kod Gazebo'yu dondurur,
  MCU kodu çökerse Gazebo da çöker.

### Motor modeli

```cpp
// Motor.hh: hızlandıkça tork düşer, sürücünün akım sınırı da üst sınırı koyar
const double torque = spec.stall_torque * (duty - speed / spec.no_load_speed);
return std::clamp(torque, -spec.max_torque, spec.max_torque);
```

Üç sayı ister: durma torku, yüksüz hız, en yüksek tork. İlk ikisi motorun veri sayfasında bulunur. Sürtünme, ölü
bölge, dişli boşluğu ve pil geriliminin düşmesi modelde yoktur.

## Örnek: sınır anahtarına kadar git

Açılışta kolun nerede olduğunu bilmeyen bir robot, önce kolu bir anahtara kadar götürür ve orayı sıfır sayar.
Aşağıdaki kodu bu rapor için yazdım, iki ortamda da çalıştırdım.

**Uygulama (`app.hpp`).** Simülasyonda da kartta da bu dosya kullanılır:

```cpp
#pragma once
#include <cstdint>
#include "halzebo/hal.hpp"

constexpr std::uint8_t kMotorPwm = 0, kMotorDir = 0, kLed = 1, kSwitch = 2, kEncoder = 0;

template <class Board>
class Homing {
public:
    explicit Homing(Board& board) : board_(board) {}

    void init() { board_.hal.gpio_write(kMotorDir, true); }

    void step()
    {
        if (!homed_ && board_.hal.gpio_read(kSwitch)) {
            homed_ = true;
            zero_ = board_.hal.encoder_ticks(kEncoder);
        }
        board_.hal.pwm_write(kMotorPwm, homed_ ? 0.0f : 0.15f);  // 0: sürücü frenler
        board_.hal.gpio_write(kLed, homed_);
    }

private:
    Board& board_;
    bool homed_ = false;
    std::int32_t zero_ = 0;
};
```

**Simülasyondaki kablolama (`halzebo.yaml`):**

```yaml
app: libhoming.so
period_us: 10000
motors:
  - joint: arm_joint
    driver: {type: pwm_dir, pwm: 0, dir: 0}
    stall_torque: 2.0     # Nm
    no_load_speed: 6.0    # rad/s
    max_torque: 1.5       # Nm, sürücünün akım sınırı
encoders:
  - {joint: arm_joint, ticks_per_rev: 4000}
inputs:
  - {pin: 2, joint: arm_joint, above: 0.80}   # kol 0,80 radyanı geçince anahtar basılır
outputs:
  - {pin: 1, visual: led}
```

**Giriş dosyaları.** Donanımı yalnızca bunlar seçer:

```cpp
// Gazebo
HALZEBO_APP(Homing, halzebo::GazeboBoard)
```

```cpp
// ESP32-S3 (bu dosyayı kartta denemedim; örnek projedeki main.cpp ile aynı kalıptır)
struct Board {
    halzebo::Esp32Hal hal{{
        .pwm = {4},
        .gpio = {halzebo::output(6), halzebo::output(7), halzebo::input_pulldown(8)},
        .encoders = {{15, 16}},
    }};
};
static Board board;
static Homing app{board};

extern "C" void app_main()
{
    board.hal.begin();
    halzebo::run_app(app, 10);
}
```

**Gazebo'suz birim testi.** HAL küçük olduğu için sahtesi birkaç satırdır:

```cpp
struct FakeHal : halzebo::Hal<FakeHal> {
    float pwm = 0.0f;
    bool pressed = false, led = false;
    void pwm_write_impl(std::uint8_t, float duty) { pwm = duty; }
    void gpio_write_impl(std::uint8_t pin, bool level) { if (pin == kLed) led = level; }
    bool gpio_read_impl(std::uint8_t) { return pressed; }
    std::int32_t encoder_ticks_impl(std::uint8_t) { return 1234; }
};
```

Birim testi "anahtar basılınca PWM sıfırlanıyor mu" sorusunu yanıtlar ve geçer. Gazebo ise testin sormadığı bir şeyi
gösterdi: kol anahtara 0,80 radyanda değiyor, ama **0,846 radyanda duruyor**. Anahtarın hemen arkasında mekanik bir
dayama olsaydı kol ona çarpardı.

## Büyük örnek: tamr

![MCU kodu seri porttan ROS 2 tarafıyla konuşur](rapor/tamr.png)

[`tamr`](../../src/tamr/README.md) iki tahrik tekerlekli, lidarlı bir AMR'dir. Halzebo'nun küçük bir örnekten fazlasını
taşıyabildiğini gösterir: MCU'daki hız denetiminden Nav2'ye kadar bütün yazılım birlikte çalışır.

Mimari açıdan önemli olan, Gazebo'nun odometri ya da eklem açısı vermemesidir. Bilgisayar robotun hareketini
yalnızca seri porttan gelen enkoder ve IMU verisinden öğrenir. Gerçek robotta seri port `/dev/ttyACM0` olur, lidar
ve kamera da kendi sürücüleriyle açılır.

## Ne kazandırıyor? Ölçümler

### Hangi hataları yakalıyor?

`tamr`'ın MCU koduna teker teker 14 hata ekledim. Her birinde iki test katmanını ayrı ayrı çalıştırdım: Gazebo'suz
birim testleri ve Halzebo'lu simülasyon testleri.

![14 hatanın 11'ini simülasyon, 10'unu birim testi yakaladı](rapor/hatalar.png)

- **Yalnızca Halzebo'nun yakaladıkları** kod ile robot arasındaki uyuşmazlıklardır: yanlış kanal, enkoder
  çözünürlüğü, tekerlek yarıçapı, tekerlek aralığı. Birim testi bunları göremez, çünkü sahte robot aynı yanlış
  sabitleri kullanır.
- **Yalnızca birim testinin yakaladıkları** acil durdurma, CRC ve saat oynamasıdır. İlk ikisi için simülasyon testi
  yazılmamış, yazılırsa yakalanabilir. Üçüncüsünü Halzebo yapısı gereği göremez, çünkü simülasyonun saati kusursuzdur.
- **Yedi hatayı ikisi de yakaladı.** Yani düzgün birim testi yazan bir ekip için Halzebo'nun ek kazancı ilk bakışta
  göründüğünden küçüktür.

Hataları ben seçtim. Bu oranlar "hataların yüzde kaçı yakalanır" sorusunun yanıtı değildir, iki katmanın farklı
türden hataları yakaladığını gösterir.

### Robot gerçekten öyle mi hızlanır?

Aynı robota 1 m/s komutu verdim, 3 saniye sonra durdurdum.

![DiffDrive iki kütlede de aynı davranır, Halzebo'da ağır robot yavaş hızlanır ve geri kaçar](rapor/motor.png)

| | DiffDrive, 6 kg | DiffDrive, 40 kg | Halzebo, 6 kg | Halzebo, 40 kg |
|---|---|---|---|---|
| 0,9 m/s'ye ulaşma | 0,19 s | 0,20 s | 0,59 s | 1,15 s |
| "Dur" sonrası en ileri gidiş | 0,10 m | 0,10 m | 0,15 m | 0,49 m |

DiffDrive yükü fark etmiyor. 6 kg'daki farkın çoğu MCU kodunun kendi ivme sınırından gelir ve DiffDrive'a da ivme
sınırı yazılabilir. 40 kg'daki fark ise motorun torkundan gelir, onu DiffDrive'da ifade edecek bir ayar yoktur.

**Bu deneme `tamr`'da yeni bir kusur buldu:** 40 kg'da robot durduktan sonra 5 cm geri kaçıyor. Büyük olasılıkla
hız denetiminin integrali, kütleyi 7 kg sanan ileri besleme yüzünden fazla birikiyor; nedenini ayrıca incelemedim.
Halzebo'nun var olma nedeni tam olarak böyle bir kusurun robottan önce görülmesidir.

### Denetleyici ayarı

Örnekteki kolun `kGain` değerini değiştirince:

![Kazanç 1'de yumuşak varış, 5'te yüzde 11 aşma, 40'ta sürekli titreme](rapor/kol.png)

Yanlış kazanç gerçek kolda dişliyi zorlayabilir, burada bir satır değiştirip yeniden derlemek yeterlidir. Ama bu
sayılar gerçek motora birebir taşınmaz, modelde sürtünme ve boşluk yoktur.

### Maliyeti

Penceresiz ve sensör çizimi olmadan, fizik gerçek zamandan şu kadar hızlı ilerledi (i5-11400H):

| MCU'suz robot | DiffDrive | Halzebo |
|---|---|---|
| yaklaşık 14 kat | yaklaşık 11 kat | yaklaşık 11,5 kat |

MCU kodunu çalıştırmanın hazır eklentiye göre ek bir yükü yok. Bütün projenin temiz derlemesi 25 saniye, 63 testin
tamamı 19 saniye sürdü ve hepsi geçti.

## Zayıf noktalar

**1. Gerçek donanım kanıtı yok.** ESP32-S3'te yalnızca karttaki sanal motorlar sürüldü. Motor, enkoder ve sürücü
değerleri varsayımdır. Projenin ana sözü henüz sınanmadı.

**2. "Aynı kod" dar bir tanımdır.** Aynı olan uygulama dosyasıdır. Şunlar simülasyonda hiç çalışmaz:

| Simülasyonda görünmeyen | Örnek hata |
|---|---|
| `Esp32Hal` ve pin listesi | Yanlış GPIO, yanlış PWM frekansı |
| İşlem süresi (`step()` sıfır sürede biter) | 10 ms'ye sığmayan hesap |
| Bellek ve yığın sınırı | Yığın taşması |
| Kesmeler ve birden çok görev | Yarış koşulu |
| Saat oynaması | 20 ms'lik gönderimin ara sıra 30 ms'ye kayması |
| Seri hattın hızı ve bayt kaybı | Hattın dolması |
| Elektrik | Gürültü, gerilim düşmesi, ısınma |

Saat oynaması örneği gerçektir: hata ilk kart denemesinde çıktı, simülasyonda görülmemişti
([`tasarim.md`](../tasarim.md)).

**3. Var olan kod olduğu gibi çalışmaz.** Kullanıcı kodunu `init`/`step` biçiminde, C++ şablonu olarak ve Halzebo'nun
HAL'iyle yazmalıdır. Arduino kitaplıkları, STM32 HAL'i ya da FreeRTOS görevleri kullanan bir proje büyük ölçüde
yeniden yazılır. **Yayılmanın önündeki en büyük engel budur.**

**4. Kablolama üç yerde yazılıdır:** `robot.h`, `halzebo.yaml` ve `pins.hpp`. Simülasyon ilk ikisinin uyuştuğunu
gösterir, gerçek kablolama ise üçüncüsündedir. Tekerlek ölçüleri de MCU kodunda, ROS ayarında ve robot modelinde ayrı
ayrı yazılıdır. YAML'ı yazan kişi motoru yanlış biliyorsa simülasyon da onunla birlikte yanılır.

**5. Donanım kapsamı dar.** Tek sürücü tipi (PWM ve yön pini), tek çip (ESP32-S3) var. I2C, SPI, CAN, analog giriş,
servo, step ve fırçasız motor yok. Ortak HAL analog okuyamadığı için pil gerilimi ve akım ölçümü bile şimdilik
kullanıcının kendi sınıfını yazmasını ister.

**6. Açık kaynak için temel eksikler var.** Repo herkese açık ama lisansı yok (`package.xml` içinde "TODO").
Lisans olmadan başkasının kodu kullanma izni de yoktur. Testler donanımsız çalıştığı hâlde CI kurulmamış. Bütün
belgeler ve hata iletileri Türkçe, bu da kullanıcı kitlesini daraltır.

## Benzerleri

| Araç | MCU kodunu nasıl çalıştırır | Robot fiziği | Halzebo'ya göre |
|---|---|---|---|
| [ROSflight](https://docs.rosflight.org/v1.3/user-guide/gazebo_simulation/) | Kodu Gazebo eklentisine kitaplık olarak koyar, kart katmanını değiştirir | Gazebo | **Aynı mimari**, uçuş kontrolcüsüne özel |
| [PX4](https://docs.px4.io/main/en/simulation/), [ArduPilot](https://github.com/ArduPilot/ardupilot_gazebo) | Kendi yazılımını bilgisayarda çalıştırır, simülasyonla adım adım eşler | Gazebo ve başkaları | Çok daha olgun; kendi MCU kodunuz için değil |
| [CrazySim](https://github.com/gtfactslab/CrazySim) | Crazyflie yazılımını bilgisayarda çalıştırır | Gazebo | Tek bir drone'a özel |
| [Zephyr native_sim](https://docs.zephyrproject.org/latest/boards/native/native_sim/doc/index.html) | Zephyr uygulamasını Linux programı yapar | Yok | Sürücü ve kart desteği çok daha geniş |
| [Renode](https://antmicro.com/blog/2026/11/xtensa-based-espressif-esp32-platforms-in-renode) | Gerçek ikili dosyayı emüle eder; ESP32-S3 desteği Kasım 2026'da duyuruldu | Hazır robot bağlantısı bulamadım | Kesme ve register hatalarını da görebilir |
| [Wokwi](https://docs.wokwi.com/getting-started/supported-hardware) | ESP32-S3 dahil birçok kartı emüle eder | Belgelerinde bulamadım | Arduino kodu olduğu gibi çalışır, kurulumu kolaydır |
| [gz_ros2_control](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html) | Çalıştırmaz | Gazebo | Denetim bilgisayardaysa doğru araç odur |

Kısa bir taramada, uçuşa özel olmayan, pin düzeyinde çalışan ve YAML ile kablolanan hazır bir Gazebo aracı bulamadım.
Bu "yoktur" demek değildir. İhtiyacın sürdüğünü gösteren bir işaret de var: ESP32 tabanlı uçuş kontrolcüsü
[esp-fc'ye aynı fikir](https://github.com/rtlopez/esp-fc/pull/298) 20 Aralık 2026'da önerildi. Herkes bunu kendi projesi
için yeniden yazıyor, Halzebo'nun doldurabileceği boşluk budur.

## Bir robot geliştiricisi neden kullansın?

**Kullansın, eğer:**

- MCU kodunu kendisi ve sıfırdan yazıyorsa. HAL'e uymanın maliyeti en düşük olduğu an budur.
- Donanımı henüz gelmediyse ya da tek robotu birkaç kişi paylaşıyorsa.
- MCU ile ROS 2 arasındaki protokolü de denemek istiyorsa. Birim testiyle en zor denenen kısım budur.
- Her değişiklikte robotun bütününü otomatik denemek istiyorsa.

**Kullanmasın, eğer:**

- Denetimi bilgisayarda yapıyor, MCU'yu yalnızca aktarıcı olarak kullanıyorsa: gz_ros2_control yeter.
- Çalışan bir Arduino ya da STM32 projesi varsa: yeniden yazmaya değmez, önce birim testi ya da Wokwi denemeli.
- Drone yapıyorsa: PX4 ya da ArduPilot.
- Kesme, sürücü ya da zamanlama hatası arıyorsa: Renode ya da gerçek kart.

**Sık gelecek itirazlar:**

- *"Birim testi yazarım, yeter."* Mantık hatalarının çoğu için doğru. Ama 14 hatanın dördünü birim testleri
  kaçırdı. Kolun 0,046 radyan kayması ve ağır robotun geri kaçması da ancak fizikle birlikte çalıştırınca fark edildi,
  çünkü kimse onları birim testinde sormamıştı.
- *"Simülasyon gerçeği tutmaz."* Doğru, bu yüzden son ayar robotta yapılır. Ters yön, yanlış birim, çalışmayan zaman
  aşımı gibi kaba hatalar için ise tam gerçeklik gerekmez.
- *"Gerçek kartta denerim, daha hızlı."* Tek motor için evet. Aynı denemeyi her değişiklikte, aynı koşulda yinelemek
  için hayır.

## Yapılmaya değer mi?

| Amaç | Değer mi? | Neden |
|---|---|---|
| Öğrenmek, portföy | **Kesinlikle** | Gömülü yazılım, fizik, ROS 2 ve test tek projede birleşiyor, çalışan sonuç var |
| Kendi robotunu geliştirmek | **Evet** | Bugünkü hâliyle bile kusur buluyor |
| Başkalarının kullandığı açık kaynak araç | **Koşullu** | Boşluk var görünüyor; gerçek motor kanıtı, lisans ve daha kolay geçiş gerekiyor |
| Ticari ürün | **Dayanak yok** | Ücretsiz ve olgun komşuları var, ödeme isteğini gösteren bir veri yok |

Robot geliştirmeye katkısı yeni bir yöntem değil, **erişim** olur: drone dünyasında olağan sayılan "asıl yazılımı
simülasyonda çalıştır" alışkanlığını, kendi MCU kodunu yazan küçük ekiplere ve öğrencilere taşır.

### Önerdiğim sıra

1. **Lisans ve CI ekle.** En ucuz iş budur ve lisans olmadan kimse kullanamaz.
2. **Tek motorla gerçeği ölç.** Bir ESP32-S3, enkoderli bir DC motor ve PWM/yön sürücüsü yeter. Aynı `app.hpp` ile aynı
   basamak komutunu iki ortamda ver, eğrileri üst üste çiz. Projenin değerini en çok değiştirecek deney budur.
3. **Geçişi kolaylaştır.** İki yol var. Biri Arduino'nun `digitalWrite`, `analogWrite` ve `millis` işlevlerini HAL'e
   bağlamak. Öbürü Halzebo'yu Zephyr native_sim'in fizik tarafı yapmak. İkincisi hazır sürücüleri, görevleri ve
   beklemeli kodu da getirebilir, bu yüzden önce onu küçük bir denemeyle yoklardım.
4. **Kablolamayı tek kaynağa indir.** Üç dosya yerine birinden üretilirse 4. zayıflık kapanır.
5. **Simülasyonu kasıtlı kötüleştir.** Saat oynaması, seri hatta gecikme ve bayt kaybı, IMU'da kayma. Kusursuz
   simülasyon gerçekte çıkacak hataları gizliyor.

Yeni sensör, yeni kart ve yeni motor tipi bu listenin sonrasıdır.

### Ne zaman vazgeçmeli ya da yön değiştirmeli?

Eşikler benim önerimdir:

- Gerçek motorun hızlanma süresi, veri sayfası değerleriyle simülasyondan **%30'dan fazla** sapıyor ve sürtünme eklemek
  bunu düzeltmiyorsa: "gerçekçi motor" sözü bırakılmalı, araç mantık ve haberleşme testi olarak sunulmalı.
- Projeyle ilgisi olmayan **üç kişiden hiçbiri** kendi robotunu bir günde bağlayamıyorsa: kendi HAL'inden vazgeçip
  Zephyr ya da Arduino üstüne geçilmeli.
- Zephyr denemesi aynı işi az kodla yapıyorsa: Halzebo'nun eklentisi ve motor modeli kalmalı, HAL'i bırakılmalı.

## Ölçümler nasıl yapıldı?

- **Ortam:** Gazebo Sim 8.15.0, ROS 2 Jazzy, fizik adımı 1 ms. Bütün denemeler reponun geçici bir kopyasında yapıldı,
  MCU kodu bu repoda değişmedi.
- **Hata ekleme:** Her hata tek başına eklendi, `tamr_protocol` ve `tamr_firmware` yeniden derlendi. Birim testi sütunu
  `test_firmware` ile `test_protocol`, Halzebo sütunu `test_simulation.py`'dir (yinelenebilirlik testi hariç). Hatasız
  kodda ikisi de geçti.
- **Hız eğrileri:** 20 ms'lik pencereyle konumdan hesaplandı. DiffDrive'a yalnızca tekerlek ölçüleri verildi.
- **Yapılmayanlar:** Kart takılı olmadığı için ESP32 testlerini yinelemedim, karta ilişkin bilgiler reponun
  belgelerindendir. Benzer araçları kurmadım, belgelerinden karşılaştırdım.
- **Çizimler:** `python3 docs/arsiv/rapor/ciz.py`, veriler [`rapor/veriler.json`](rapor/veriler.json) içindedir.
