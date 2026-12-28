# Tasarım kararları

Halzebo'nun ilk çalışan diliminde verilen kararlar ve nedenleri. Hepsi deneme amaçlıdır;
beğenilmeyen değiştirilebilir, son sütun değiştirmenin neye dokunduğunu söyler. `tamr` robotunun kararları
[src/tamr/tasarim.md](../src/tamr/tasarim.md)'dedir.

```
 ROS 2                 seri port              Gazebo süreci
┌─────────────┐   ┌──────────────────┐   ┌─────────────────────────────────────┐
│ base_driver │◄─►│ /tmp/tamr-mcu-*  │◄─►│ halzebo-system ─► tamr.ino          │
│ odometry    │   │ (sanal terminal) │   │                   ▲ pinler, I2C     │
└─────────────┘   └──────────────────┘   │ eklemler ◄─► komponentler           │
                                         └─────────────────────────────────────┘
```

| Karar | Neden | Değiştirilirse |
|---|---|---|
| **Simüle sensör, `update()` içinde Gazebo'nun bileşenlerini (ECM) doğrudan okur**, konu dinlemez. | Fizik ile aynı iş parçacığında, her `step`'ten hemen önce çalışır: sonuç yinelenebilir. Bedeli: kullanıcı biraz Gazebo API'si bilmelidir; kamera ve lidar gibi yalnızca konudan gelen veriler bu yola uymaz. | `component.hpp`, `System.cc` |
| **Uygulama ayrı bir `.so`'dur, eklenti onu `dlopen` ile yükler.** | Eklenti robotu bilmeden derlenir. MCU kodu değişince Gazebo eklentisi derlenmez. gdb, Gazebo sürecinde doğrudan sketch'te durur. Bedeli: MCU kodu çökerse Gazebo da çöker, ve aynı uygulama iki robotta birden çalışamaz (uygulama nesnesi `.so` içinde tektir; eklenti bunu hatayla reddeder). | `App.cc` |
| **Uygulama fizik ile aynı iş parçacığında, simülasyon saatiyle çalışır.** | Sonuç bilgisayarın hızına bağlı kalmaz; duraklatınca MCU da durur. `period_us` fizik adımının tam katı değilse eklenti çalışmayı reddeder, yoksa aralıklar düzensiz olurdu. | `System.cc` |
| **Edge bağlantısı sanal seri porttur** (pseudo-terminal), Gazebo ya da ROS konusu değil. | Edge kodu da değişmeden gerçek robota geçer: yalnızca `port` parametresi `/dev/ttyACM0` olur. Çerçeveleme ve bozuk bayt hataları simülasyonda da görülür. Hat hızı ve gecikme henüz taklit edilmiyor. | `SerialPort.cc`, `tamr_base` |
| **Motor, doğrusal hız-tork eğrisi ve tork sınırıdır.** | Üç sayı motor veri sayfasında bulunur ve en önemli iki sınırı verir: hızlandıkça düşen tork ve sürücünün akım sınırı. Sürtünme, ölü bölge, pil gerilimi düşüşü yok. | `halzebo_components/components/motor.cpp` |
| **Hangi kodun hangi aralıkla çalışacağı da model dosyasındadır** (`<app>`, `<period_us>`), ayrı bir yapılandırma dosyası yoktur. | Ayarlar ve kablolama tek yerdedir. Çalışan Gazebo'ya sonradan eklenen modelin dosya yolu bilinmez; ilk sürümdeki `halzebo.yaml`'ın göreli yolu orada bulunamıyordu. `<plugin>`'de bilinmeyen alan hatadır: yazım yanlışı sessiz kalmaz. | `System.cc`, `fields.hpp`, bütün model dosyaları |
| **Yapılandırma hatasında Gazebo açık kalır, robot sürülmez.** | Eldeki eklemleri sayan ileti terminalde kalır. | `System::Configure` |
| **Hata veren uygulama durdurulur ama `.so`'su dünya kapanana ya da sıfırlanana dek bellekte kalır.** | Komponentin Gazebo'ya verdiği veri (LED'in `VisualCmd`'i gibi) `.so`'daki kodu kullanır; `.so` hemen kapatılınca Gazebo çöküyordu. | `System.cc` |

## Arduino (halzebo_arduino)

| Karar | Neden | Değiştirilirse |
|---|---|---|
| **Kullanıcının gördüğü HAL Arduino'dur.** İlk sürümdeki `hal.hpp` ve `Esp32Hal`, `tamr` taşınınca silindi. | Arduino zaten yaygın bir HAL'dir: aynı kod AVR, STM32 ve ESP32'de derlenir, gerçek kartı onun çekirdeği sürer. İkinci bir HAL öğretmenin karşılığı yok. Bedeli: enkoder sayacı, PWM frekansı gibi karta özel donanım standart işlevlerle kullanılamaz. | Bütün uygulamalar |
| **Sketch, Gazebo ile aynı iş parçacığında ama kendi yığınında (ucontext) çalışır.** Beklerken denetimi eklentiye bırakır. | `delay()` ve bekleyen döngüler Gazebo'yu dondurmaz, kilit gerekmez, sonuç yinelenebilir. Bedeli: Arduino işlevi çağırmadan dönen döngü hâlâ dondurur; kesmeler yalnızca beklerken geldiği için yarış koşulları görülmez. | `core.cpp` |
| **Saat ya da pin okumak ve `loop()`'un bir turu 10 us sürmüş sayılır.** | `while (millis() < t)` ilerler, `micros()` farkı adım içinde de sıfır kalmaz. Hesabın süresi yoktur. | `kCallUs` |
| **Enkoder tikleri A/B kenarlarına çevrilir ve sırayla kesme olarak verilir.** Kolun açılışta durduğu yer tik sayılmaz. | Kullanıcının enkoder kodu da denenmiş olur. Bir aralığın bütün kenarları aynı anda gelir. | `encoder.cpp`, `core.cpp` |
| **`Serial` baud hızında gönderir**, 64 baytlık tampon dolunca bekletir. | 9600 baud'da çok yazmanın `loop()`'u yavaşlatması sık bir hatadır, simülasyonda da görülmeli. Alma yönünde hız sınırı yoktur. | `core.cpp` |
| **Komponent analog pine gerilimi değil, tam ölçeğe oranını (0..1) yazar.** | `duty()` ile aynı birimdir ve sanal kartın 3,3 V mu 5 V mu olduğunu bilmek gerekmez; potansiyometre zaten oran verir. Bedeli: volt veren sensörün komponenti kartın gerilimine kendisi böler, `analogReference` yoktur. | `board.hpp`, `core.cpp` |
| **`analogRead` 10 bittir ve `A0` 14 numaralı pindir**, Uno'daki gibi; 100 us sürer. | Arduino'nun belgelediği varsayılan 10 bittir. ESP32 12 bit okur; `analogReadResolution` ile ikisi eşitlenir. | `core.cpp`, `Arduino.h` |
| **Zamanı gelen pin değişikliği, kodun saati o ana varınca olur** (`write_at`, `tone`, `Servo`), fizik adımının sonunu beklemez; kesmesi de o anda gelir. | HC-SR04'te 1 ms'lik adım 17 cm'dir. `write()` ile yazılanlar (enkoder) yine adımın başında topluca gelir: onların anı bilinmez. | `core.cpp`, `board.cpp` |
| **`tone` ve `Servo` pinde gerçek darbeler üretir**, komponente frekans ya da açı söylenmez. PWM ise yine yalnızca orandır. | Komponent gerçek servo gibi yalnızca pini görür; yanlış darbe eni de görülür. Bir servo saniyede 100 değişikliktir, PWM binlerce olurdu. | `core.cpp`, `servo.cpp` |
| **`Servo.h` çekirdeğin içindedir**, Arduino'nun kitaplığı derlenmez. | O kitaplık her kartın zamanlayıcısına ayrı yazılmıştır, Gazebo'yu tanımaz. | `Servo.h` |
| **Karşılığı olmayan işlev derlenmez.** Tek istisna `Wire.onReceive` ve `onRequest`: çağrılırsa uyarı yazar. | Boş bir işlev, çalışıyormuş gibi görünürdü. SerialTransfer gibi kitaplıklar o ikisini, kullanılmasalar da derler. | `core.cpp` |
| **Halzebo kartın donanımını sağlar, karta takılan çip bir komponenttir**, hazır değilse proje yazar. Çip, `Wire`'ın ya da `SPI`'nin arkasında bayt düzeyinde konuşan bir komponenttir. | Kartın hatları sonlu, çipler sonsuzdur. Bayt düzeyi, çipin hazır kitaplığının da değişmeden çalışmasını ve ölçek, birim, eksen hatalarının görülmesini sağlar. Bedeli: hazırı olmayan çip için kullanıcı veri sayfası okur. | `i2c.hpp`, `spi.hpp`, `wire.cpp`, `spi.cpp` |
| **I2C ve SPI uçları, `board::Pin` gibi komponentin içine konan parçalardır**; komponent onlardan türemez. | Bütün komponentler aynı yoldan takılır, `update` hepsinde her fizik adımında çalışır. Bir çip hattın yanında kesme pini de taşıyabilir, iki adreste durabilir. İlk sürümde I2C çipi ayrı bir sınıftı, adresi C++'ta yazılırdı ve `period_us`'de bir güncellenirdi: `period_us: 10000` ile I2C motor hedefi 0,39 radyan aşıyordu. | `i2c.hpp`, `spi.hpp`, `registers.hpp` |
| **SPI komponenti CS pininden seçilir ve pin, kod dokunana kadar yüksektir.** Mod ve bit sırası denetlenir, SCK/MISO/MOSI denetlenmez. | Yanlış mod ve unutulan CS en sık SPI hatalarıdır, sessiz kalmamalı. Hat pinleri kartın kendisine aittir. | `spi.cpp` |
| **SPI'da bir konuşma, CS düştüğü andaki yazmaçları okur.** | Bayt bayt okuyan kod arada Gazebo'ya sıra verebilir; iki ölçümün baytları karışmasın. Gerçek çiplerin çoğu da böyle yapar. | `SpiRegisters` |
| **Pinle çalışan komponent de aynı yoldan yazılır**: `halzebo::Component`. Kartın pinleri `halzebo::board`'dan, eklemler doğrudan `gz::sim`'den gelir; arada bir `halzebo::sim` yoktur. | L298N gibi her sürücü için eklentiyi değiştirmek gerekmez; kullanıcı Gazebo'nun sunduğu her şeyi kullanabilir. Bedeli: biraz Gazebo API'si bilmek gerekir. | `component.hpp`, `board.hpp`, `board.cpp` |
| **Komponent model dosyasında `<component type="...">` ile takılır ve alanlarını kendisi okur**, Gazebo eklentileri gibi. Halzebo yalnızca türü bulur, elemanı olduğu gibi verir. | YAML listeleri yalnızca Halzebo'nun bildiği komponentleri tanır; burada herkesinki aynı yolla bulunur. Pin değişince yeniden derlenmez. İlk sürümde kablolama C++ dosyasındaydı, bu yüzden değişti. Bedeli: Halzebo alanları bilmediği için, yanlış yazılmış isteğe bağlı bir alanı yakalayamaz; zorunlular `required` ile yakalanır. | `component.hpp`, `System.cc` |
| **Komponent ayrı bir `<plugin>` değildir**, sketch'le aynı `.so`'da derlenir. | Pin tablosu o `.so`'nun içindedir. Bedeli: komponent kaynak olarak paylaşılır, derlenmiş olarak değil. | `board.cpp`, `halzebo_add_sketch.cmake` |
| **Hazır komponentler ayrı bir pakettedir** (`halzebo_components`) ve yalnızca `component.hpp` ile `board.hpp`'yi kullanır. | Kullanıcınınkinden ayrıcalıkları olmaz; bir eksik çıkınca araç herkes için gelişir (`required_joint`, `required_positive`). Eklentinin kendisi hiçbir komponenti tanımaz; YAML'daki eski motor ve enkoder listeleri `tamr` taşınınca silindi. | `halzebo_components` |
| **Hazır komponentler `DEVICES ${HALZEBO_COMPONENTS}` ile seçilir**, kullanıcının dosyalarıyla aynı yoldan. | `halzebo_add_sketch`'e onları tanıyan bir satır girmez, başka bir paket de komponentlerini böyle dağıtabilir. Bedeli: kullanılmayanlar da derlenir. | `halzebo_components.cmake` |
| **Örneklerin çipleri (L298N, MPU6050, MCP3008, AS5600) hazır komponenttir**, ayrı örnek paketleri yoktur. | Her örnek aynı kol modelini ve proje dosyalarını tekrarlıyordu, `mpu6050.cpp` `tamr`'da ikinci kez duruyordu. Kendi komponentini yazan da bu dosyalardan başlar. Bedeli: bu çiplerin açılıp izlenecek kendi demosu kalmadı, davranışlarını `test_components.cc` dener. | `halzebo_components` |
| **Paylaşılan komponent paketi `DEVICES`'a bir CMake `INTERFACE` hedefiyle verilir** (`my_components::components`). | Hedef, kaynaklarla birlikte onların kitaplıklarını da taşır; kullanan proje kitaplığı bilmez. Unutulan `find_package` derlemede söylenir; boş kalan bir değişken ise ancak Gazebo açılınca belli olurdu. Kitaplığı olmayan `${HALZEBO_COMPONENTS}` değişken olarak kaldı. | `halzebo_add_sketch.cmake`, `docs/komponentler.md`, `ci.yml` |
| **Mesafe sensörü uzaklığı fizik motorunun ışınlarıyla ölçer** (`RaycastData`), Gazebo'nun lidar sensörüyle değil. | Ekran kartı ve çizim istemez, `update()` içinde okunur. Bedeli: yalnızca `<collision>` görülür; yüzeyin eğimi ve sesi yutması hesaba katılmaz, 15 derecelik koni 9 ışındır. Gazebo 8.16'da ışın isteme biçimi değişti, ikisi de desteklenir; sonuç hiç gelmezse komponent "önü boş" demez, hata verir. | `ultrasonic.cpp` |
| **Hazır türlerin adı `Halzebo` ile başlar** (`HalzeboMotor`). | Aynı adda iki tür hatadır; kullanıcı kendi komponentine `Motor` diyebilmelidir. | Bütün model dosyaları |
| **Komponentin `update`'i her fizik adımında, koddan önce çağrılır.** | Gazebo torku tek adım uygular; `period_us`'de bir verilseydi motor aradaki adımlarda boşta kalırdı. Tek sıra seçildi: sensör taze okunur, motor yeni PWM'i bir fizik adımı sonra uygular. | `System.cc`, `host.h` |
| **Pin değişikliği komponente anında haber verilir, komponentin yazdığı ise koda sırayla verilir.** Kesme işlevi pini kendi kenarının anındaki, `loop()` ise en son hâliyle okur. | Step darbeleri ve enkoder kenarları fizik adımından kısadır. Kesmeler kapalıyken kenarlar bekler, kaybolmaz. | `core.cpp`, `board.cpp` |
| **Pine yazan komponent ilk seviyeyi `configure` içinde vermelidir.** | Kart açılırken pin bellidir. Ayrı bir giriş/çıkış bildirimi gerekmeden, aynı pine yazan iki komponent açılışta yakalanır. | `board.cpp` |
| **I2C Uno'nunki gibidir**: 32 bayt, `setClock()` hızında. Kart hatların yalnızca denetleyicisidir. | Her kartta geçerli en dar sınır budur. | `Wire.h`, `SPI.h` |
| **`Print`, `Stream` ve `String`, Arduino'nun kendi [ArduinoCore-API](https://github.com/arduino/ArduinoCore-API)'sinden değiştirilmeden kopyalanır.** | Davranışları gerçek kartlarla aynı olsun. Lisansı LGPL 2.1'dir; Halzebo'nun lisansı seçilirken hesaba katılmalıdır. | `third_party/` |
| **Sketch bir `.ino` klasörü ya da yalnızca `.cpp` içeren bir klasördür.** `.ino` varsa Arduino IDE'nin, yoksa PlatformIO'nun `src/` kuralları geçerlidir. | Eldeki proje, dosyaları taşınmadan simülasyona bağlanır. | `halzebo_add_sketch.cmake` |
| **Sketch'ler `-fno-gnu-unique` ile derlenir.** | Gazebo başlıklarındaki tekil simgeler `.so`'yu bellekte sabitliyordu: dünya sıfırlanınca kod yeniden yüklenemiyordu. | `halzebo_add_sketch.cmake` |
| **Çekirdek her sketch'le birlikte derlenir**, ortak kitaplık değildir. | Arduino'da her şey genel değişkendir; iki robotun durumu karışmaz. | `halzebo_add_sketch.cmake` |

## Küçük örnek (halzebo_example)

| Karar | Neden |
|---|---|
| **Kopyalanacak bütün bir pakettir**: model ve kablolaması, sketch, PlatformIO projesi ve test. | Yeni kullanıcı parçaları kendisi birleştirmesin; colcon testleri örneğin hep çalıştığını gösterir. |
| **Pinler Uno'da, ESP32-S3'te ve model dosyasında aynıdır.** | Kodda karta göre ayrılan satır kalmaz. 2 ve 3, Uno'nun kesme alabilen tek pinleridir. |
| **ROS ve launch dosyası yoktur**, `gz sim` ile açılır. | İlk denemede öğrenilecek şey azalır. |
| **Kol yatay döner.** | Yerçekimi yük bindirmez, tek satırlık oransal denetim yeter. |

## CI

[`ci.yml`](../.github/workflows/ci.yml), `main`'e her push'ta README'deki kurulum adımlarını temiz bir `ros:jazzy` kabında
uygular ve bütün testleri çalıştırır; [komponentler.md](komponentler.md)'deki paket tarifini de dener. README'nin ilk derleme adımı temiz bilgisayarda hata veriyordu; geliştirme
bilgisayarında Gazebo zaten kurulu olduğu için görülmedi. Komutlar README'den okunmaz, dosyaya kopyalanmıştır: belge
değişince o da elle değiştirilir. Gerçek kart için derleme (PlatformIO) denenmez.

## Sıradaki adımlar

1. Yük altında denemek: ileri besleme yüksüz robota göredir.
2. ESP32-S3'e gerçek motor sürücüsü, enkoder ve IMU bağlamak; kart şimdilik sanal tekerleklerle denendi.
3. Seri hattın hızını, gecikmesini ve bayt kaybını taklit etmek.
4. IMU'ya gürültü ve sıfır kayması eklemek: simülasyondaki jiroskop kusursuz, bu yüzden odometri
   gerçekte olacağından iyi görünüyor.
5. Lisans seçmek: lisanssız kodu başkası kullanamaz. ArduinoCore-API'nin LGPL 2.1 olması hesaba katılmalı.
