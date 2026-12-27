# Tasarım kararları

Halzebo'nun ilk çalışan diliminde verilen kararlar ve nedenleri. Hepsi deneme amaçlıdır;
beğenilmeyen değiştirilebilir, son sütun değiştirmenin neye dokunduğunu söyler.

```
 ROS 2                 seri port              Gazebo süreci
┌─────────────┐   ┌──────────────────┐   ┌─────────────────────────────────────┐
│ base_driver │◄─►│ /tmp/tamr-mcu-*  │◄─►│ halzebo-system ──hal.hpp── app.hpp  │
│ odometry    │   │ (sanal terminal) │   │   │ motor modeli, enkoder (MCU kodu)│
└─────────────┘   └──────────────────┘   │   └─► eklemler                      │
                                         └─────────────────────────────────────┘
```

| Karar | Neden | Değiştirilirse |
|---|---|---|
| **HAL, C++17 ile yazılmış yedi işlevlik bir CRTP arayüzüdür** (`hal.hpp`): PWM yazma, pin yazma ve okuma, enkoder, saat, seri okuma, seri yazma. Kartın ortak donanımı `Esp32Hal : Hal<Esp32Hal>` gibi kendi adıyla türer. | Kart derlerken bellidir: sanal işlev, heap, RTTI ve istisna yoktur, çağrılar satır içine açılabilir. Bedeli: uygulama kodu başlık dosyasında durur ve C ile yazılmış projeler arayüzü doğrudan kullanamaz. | Bütün uygulamalar |
| **Uygulama bir kart (`Board`) alır: aygıtları toplayan sade bir yapı.** Kullanıcının kendi sensörü `Hal`'e değil karta eklenir. | Yeni sensör için Halzebo'yu değiştirmek gerekmez. Kullanıcı CRTP yazmaz: şablon aynı statik bağlamayı sağlar, bir ortamda eksik işlev orada derleme hatasıdır. Bedeli: birim uyuşmazlığını derleyici yakalamaz, bu yüzden ölçümler `ImuSample` gibi birimleri yazılı ortak yapılarla taşınır. | Bütün uygulamalar |
| **Simüle sensör, `update()` içinde Gazebo'nun bileşenlerini (ECM) doğrudan okur**, konu dinlemez. | Fizik ile aynı iş parçacığında, her `step`'ten hemen önce çalışır: sonuç yinelenebilir. Bedeli: kullanıcı biraz Gazebo API'si bilmelidir; kamera ve lidar gibi yalnızca konudan gelen veriler bu yola uymaz. | `gazebo_hal.hpp`, `System.cc` |
| **Giriş pinleri YAML'da bir eklem eşiğine ya da `gz.msgs.Boolean` konusuna bağlanır.** | Sınır anahtarı ve buton için C++ yazmak gerekmez. Konudan gelen girişin hangi adımda ulaşacağı kesin değildir, eklem eşiğininki kesindir. | `Config.cc`, `System.cc` |
| **Motora bağlı olmayan çıkışlar `outputs` altında yazılır**; seviyesi modeldeki bir görseli parlatır ya da `gz.msgs.Boolean` konusunda yayınlanır. | LED ve röle C++ yazmadan görülür. Listede olmayan pine yazmak yine hatadır: yanlış numara sessiz kalmaz. | `Config.cc`, `System.cc` |
| **HAL motoru bilmez, PWM kanalını ve pini bilir.** Motor sürücüsünü uygulama kullanır (`motor.hpp`), eklenti taklit eder. | Gerçek MCU'da da "motor" yoktur. Yön pini ve kablolama hataları simülasyonda görülür. Bedeli: her sürücü tipi eklentide ayrıca modellenir. | `hal.hpp`, `Motor.hh`, `Config.cc` |
| **Sürücü tipi şimdilik yalnızca PWM+DIR'dir** (`pwm_dir`): yön pini yüksekken ileri, PWM 0 iken fren. | En yaygın tiplerden biridir. UART ya da CAN'li sürücüler bu katmanı kullanamaz. | `Motor.hh`, `Config.cc`, `motor.hpp` |
| **Kanal ve pin numaraları mantıksaldır**, `PA8` gibi gerçek adlar yalnızca kartın HAL'inde durur. | Uygulama tek bir karta bağlanmaz. | `robot.h`, `halzebo.yaml` |
| **PWM yalnızca doluluk oranıdır, enkoder hazır sayaçtır**; dalga ve A/B kenarları üretilmez. | Fizik adımı (1 ms) ikisini de göremez. Gerçek kartta da ikisini zamanlayıcı donanımı yapar. | `hal.hpp` |
| **Uygulama `init` ve `step` sunar, `main` yazmaz.** | Gazebo adımı bekletilemez. Sabit aralıkla çağrılan bir işlev hem zamanlayıcı kesmesine hem fizik adımına oturur. Bedeli: içinde `while(1)` ya da `delay()` olan kod olduğu gibi çalışmaz. | Uygulama ve eklenti; bloklayan kod için ayrı iş parçacığı gerekir |
| **Uygulama ayrı bir `.so`'dur, eklenti onu `dlopen` ile yükler.** | Eklenti robotu bilmeden derlenir. MCU kodu değişince Gazebo eklentisi derlenmez. gdb, Gazebo sürecinde doğrudan `app.hpp`'de durur. Bedeli: MCU kodu çökerse Gazebo da çöker, ve aynı uygulama iki robotta birden çalışamaz (uygulama nesnesi `.so` içinde tektir; eklenti bunu hatayla reddeder). | `App.cc` |
| **Kartı giriş dosyası seçer**: Gazebo için `gazebo_main.cpp` içindeki `HALZEBO_APP(tamr::App, GazeboBoard)`, gerçek kart için onun kendi giriş dosyası. | Uygulama kodunda `#ifdef` ya da değiştirilecek satır kalmaz; karta geçerken geri çevirmeyi unutmak olanaksızdır. | `gazebo_hal.hpp`, giriş dosyaları |
| **Uygulama fizik ile aynı iş parçacığında, simülasyon saatiyle çalışır.** | Sonuç bilgisayarın hızına bağlı kalmaz; duraklatınca MCU da durur. `period_us` fizik adımının tam katı değilse eklenti çalışmayı reddeder, yoksa aralıklar düzensiz olurdu. | `System.cc` |
| **Edge bağlantısı sanal seri porttur** (pseudo-terminal), Gazebo ya da ROS konusu değil. | Edge kodu da değişmeden gerçek robota geçer: yalnızca `port` parametresi `/dev/ttyACM0` olur. Çerçeveleme ve bozuk bayt hataları simülasyonda da görülür. Hat hızı ve gecikme henüz taklit edilmiyor. | `SerialPort.cc`, `tamr_base` |
| **Motor, doğrusal hız-tork eğrisi ve tork sınırıdır.** | Üç sayı motor veri sayfasında bulunur ve en önemli iki sınırı verir: hızlandıkça düşen tork ve sürücünün akım sınırı. Sürtünme, ölü bölge, pil gerilimi düşüşü yok. | `Motor.hh` |
| **Yapılandırma YAML dosyasıdır, SDF yalnızca yolunu taşır.** Arduino projelerinde YAML'da yalnızca `app` ve `period_us` kalır, komponentler SDF'tedir (aşağıda). | Göreli yol model dosyasının klasörüne göredir, Gazebo'nun açıldığı yere bağlı kalmaz. Robot modeline dokunmadan değişir, hata iletisi satır numarası verir. Bilinmeyen alan hatadır: yazım yanlışı sessizce varsayılana düşmez. | `Config.cc` |
| **Yapılandırma hatasında Gazebo açık kalır, robot sürülmez.** | Eldeki eklemleri sayan ileti terminalde kalır. | `System::Configure` |
| **Hata veren uygulama durdurulur ama `.so`'su dünya kapanana ya da sıfırlanana dek bellekte kalır.** | Komponentin Gazebo'ya verdiği veri (LED'in `VisualCmd`'i gibi) `.so`'daki kodu kullanır; `.so` hemen kapatılınca Gazebo çöküyordu. | `System.cc` |

## Arduino (halzebo_arduino)

| Karar | Neden | Değiştirilirse |
|---|---|---|
| **Kullanıcının gördüğü HAL Arduino'dur.** `hal.hpp` ve `Esp32Hal`, `tamr` taşınana kadar durur, sonra silinecek. | Arduino zaten yaygın bir HAL'dir: aynı kod AVR, STM32 ve ESP32'de derlenir, gerçek kartı onun çekirdeği sürer. İkinci bir HAL öğretmenin karşılığı yok. Bedeli: enkoder sayacı, PWM frekansı gibi karta özel donanım standart işlevlerle kullanılamaz. | Bütün uygulamalar |
| **Sketch, Gazebo ile aynı iş parçacığında ama kendi yığınında (ucontext) çalışır.** Beklerken denetimi eklentiye bırakır. | `delay()` ve bekleyen döngüler Gazebo'yu dondurmaz, kilit gerekmez, sonuç yinelenebilir. Bedeli: Arduino işlevi çağırmadan dönen döngü hâlâ dondurur; kesmeler yalnızca beklerken geldiği için yarış koşulları görülmez. | `core.cpp` |
| **Saat ya da pin okumak ve `loop()`'un bir turu 10 us sürmüş sayılır.** | `while (millis() < t)` ilerler, `micros()` farkı adım içinde de sıfır kalmaz. Hesabın süresi yoktur. | `kCallUs` |
| **Enkoder tikleri A/B kenarlarına çevrilir ve sırayla kesme olarak verilir.** Kolun açılışta durduğu yer tik sayılmaz. | Kullanıcının enkoder kodu da denenmiş olur. Bir aralığın bütün kenarları aynı anda gelir. | `encoder.cpp`, `core.cpp` |
| **`Serial` baud hızında gönderir**, 64 baytlık tampon dolunca bekletir. | 9600 baud'da çok yazmanın `loop()`'u yavaşlatması sık bir hatadır, simülasyonda da görülmeli. Alma yönünde hız sınırı yoktur. | `core.cpp` |
| **Karşılığı olmayan işlev derlenmez.** | Boş bir `analogRead`, çalışıyormuş gibi görünürdü. | `core.cpp` |
| **Halzebo kartın donanımını sağlar, karta takılan çipi proje yazar.** Çip, `Wire`'ın ya da `SPI`'nin arkasında bayt düzeyinde konuşan bir komponenttir. | Kartın hatları sonlu, çipler sonsuzdur. Bayt düzeyi, çipin hazır kitaplığının da değişmeden çalışmasını ve ölçek, birim, eksen hatalarının görülmesini sağlar. Bedeli: kullanıcı veri sayfası okur. MPU6050 ve MCP3008 yalnızca örnektir, bir çip listesi tutulmayacak. | `i2c.hpp`, `spi.hpp`, `wire.cpp`, `spi.cpp` |
| **I2C ve SPI uçları, `board::Pin` gibi komponentin içine konan parçalardır**; komponent onlardan türemez. | Bütün komponentler aynı yoldan takılır, `update` hepsinde her fizik adımında çalışır. Bir çip hattın yanında kesme pini de taşıyabilir, iki adreste durabilir. İlk sürümde I2C çipi ayrı bir sınıftı, adresi C++'ta yazılırdı ve `period_us`'de bir güncellenirdi: `period_us: 10000` ile I2C motor hedefi 0,39 radyan aşıyordu. | `i2c.hpp`, `spi.hpp`, `registers.hpp` |
| **SPI komponenti CS pininden seçilir ve pin, kod dokunana kadar yüksektir.** Mod ve bit sırası denetlenir, SCK/MISO/MOSI denetlenmez. | Yanlış mod ve unutulan CS en sık SPI hatalarıdır, sessiz kalmamalı. Hat pinleri kartın kendisine aittir. | `spi.cpp` |
| **SPI'da bir konuşma, CS düştüğü andaki yazmaçları okur.** | Bayt bayt okuyan kod arada Gazebo'ya sıra verebilir; iki ölçümün baytları karışmasın. Gerçek çiplerin çoğu da böyle yapar. | `SpiRegisters` |
| **Pinle çalışan komponenti de proje yazar**: `halzebo::Component`. Kartın pinleri `halzebo::board`'dan, eklemler doğrudan `gz::sim`'den gelir; arada bir `halzebo::sim` yoktur. | L298N gibi her sürücü için eklentiyi değiştirmek gerekmez; kullanıcı Gazebo'nun sunduğu her şeyi kullanabilir. Bedeli: biraz Gazebo API'si bilmek gerekir. | `component.hpp`, `board.hpp`, `board.cpp` |
| **Komponent model dosyasında `<component type="...">` ile takılır ve alanlarını kendisi okur**, Gazebo eklentileri gibi. Halzebo yalnızca türü bulur, elemanı olduğu gibi verir. | YAML listeleri yalnızca Halzebo'nun bildiği komponentleri tanır; burada herkesinki aynı yolla bulunur. Pin değişince yeniden derlenmez. İlk sürümde kablolama C++ dosyasındaydı, bu yüzden değişti. Bedeli: Halzebo alanları bilmediği için, yanlış yazılmış isteğe bağlı bir alanı yakalayamaz; zorunlular `required` ile yakalanır. | `component.hpp`, `System.cc` |
| **Komponent ayrı bir `<plugin>` değildir**, sketch'le aynı `.so`'da derlenir. | Pin tablosu o `.so`'nun içindedir. Bedeli: komponent kaynak olarak paylaşılır, derlenmiş olarak değil. | `board.cpp`, `halzebo_add_sketch.cmake` |
| **Hazır motor, enkoder, anahtar, buton ve LED ayrı bir pakettedir** (`halzebo_components`) ve yalnızca `component.hpp` ile `board.hpp`'yi kullanır. | Kullanıcınınkinden ayrıcalıkları olmaz; bir eksik çıkınca araç herkes için gelişir (`required_joint`, `required_positive`). Eklentideki YAML listeleri `tamr` Arduino'ya taşınana kadar durur, `<component>` yalnızca Arduino koduyla çalışır. | `halzebo_components` |
| **Hazır komponentler `DEVICES ${HALZEBO_COMPONENTS}` ile seçilir**, kullanıcının dosyalarıyla aynı yoldan. | `halzebo_add_sketch`'e onları tanıyan bir satır girmez, başka bir paket de komponentlerini böyle dağıtabilir. Bedeli: kullanılmayanlar da derlenir. | `halzebo_components.cmake` |
| **Hazır türlerin adı `Halzebo` ile başlar** (`HalzeboMotor`). | Aynı adda iki tür hatadır; kullanıcı kendi komponentine `Motor` diyebilmelidir. | Bütün model dosyaları |
| **Komponentin `update`'i her fizik adımında, koddan önce çağrılır.** | Gazebo torku tek adım uygular; `period_us`'de bir verilseydi motor aradaki adımlarda boşta kalırdı. Tek sıra seçildi: sensör taze okunur, motor yeni PWM'i bir fizik adımı sonra uygular. | `System.cc`, `host.h` |
| **Pin değişikliği komponente anında haber verilir, komponentin yazdığı ise koda sırayla verilir.** Kesme işlevi pini kendi kenarının anındaki, `loop()` ise en son hâliyle okur. | Step darbeleri ve enkoder kenarları fizik adımından kısadır. Kesmeler kapalıyken kenarlar bekler, kaybolmaz. | `core.cpp`, `board.cpp` |
| **Pine yazan komponent ilk seviyeyi `configure` içinde vermelidir.** | Kart açılırken pin bellidir. Ayrı bir giriş/çıkış bildirimi gerekmeden, aynı pine yazan iki komponent açılışta yakalanır. | `board.cpp` |
| **I2C Uno'nunki gibidir**: 32 bayt, `setClock()` hızında. Kart hatların yalnızca denetleyicisidir. | Her kartta geçerli en dar sınır budur. | `Wire.h`, `SPI.h` |
| **`Print`, `Stream` ve `String`, Arduino'nun kendi [ArduinoCore-API](https://github.com/arduino/ArduinoCore-API)'sinden değiştirilmeden kopyalanır.** | Davranışları gerçek kartlarla aynı olsun. Lisansı LGPL 2.1'dir; Halzebo'nun lisansı seçilirken hesaba katılmalıdır. | `third_party/` |
| **Sketch bir `.ino` klasörü ya da yalnızca `.cpp` içeren bir klasördür.** `.ino` varsa Arduino IDE'nin, yoksa PlatformIO'nun `src/` kuralları geçerlidir. | Eldeki proje, dosyaları taşınmadan simülasyona bağlanır. | `halzebo_add_sketch.cmake` |
| **Çekirdek her sketch'le birlikte derlenir**, ortak kitaplık değildir. | Arduino'da her şey genel değişkendir; iki robotun durumu karışmaz. | `halzebo_add_sketch.cmake` |

## Küçük örnek (halzebo_example)

| Karar | Neden |
|---|---|
| **Kopyalanacak bütün bir pakettir**: model ve kablolaması, YAML, sketch, PlatformIO projesi ve test. | Yeni kullanıcı parçaları kendisi birleştirmesin; colcon testleri örneğin hep çalıştığını gösterir. |
| **Pinler Uno'da, ESP32-S3'te ve model dosyasında aynıdır.** | Kodda karta göre ayrılan satır kalmaz. 2 ve 3, Uno'nun kesme alabilen tek pinleridir. |
| **ROS ve launch dosyası yoktur**, `gz sim` ile açılır. | İlk denemede öğrenilecek şey azalır. |
| **Kol yatay döner.** | Yerçekimi yük bindirmez, tek satırlık oransal denetim yeter. |

## Deneme robotu (tamr)

| Karar | Neden |
|---|---|
| **Robot bu depodadır**, başka bir robotun reposuna bağlı değildir. | Halzebo'yu denemek için ikinci bir çalışma alanı gerekmez; başka bir robottaki değişiklik testleri bozamaz. |
| **Gerçek bir AMR'deki gibi paketlere bölünmüştür**; simülasyon (`tamr_gazebo`) en üsttedir, hiçbir paket ona bağlı değildir. | Gerçek robotun bilgisayarına Gazebo ve MCU kodu kurulmaz, `robot.launch.py` orada da aynıdır. |
| **Odometriyi MCU değil bilgisayar hesaplar.** MCU ham tik, tekerlek hızı ve IMU yollar; `base_driver` bunları yayınlar, `odometry` onlara abone olur. | Tekerlek ölçüsü ya da birleştirme yöntemi değişince MCU'ya yeniden yazılım atılmaz; ham veri bag'e kaydedilip odometri sonradan yeniden hesaplanabilir. |
| **Gazebo'nun DiffDrive, OdometryPublisher ve JointStatePublisher eklentileri yoktur.** | Simülasyon, robotun bilemeyeceği bir şeyi (kusursuz konum) yazılıma sızdırmasın. |
| **Yol tekerleklerden, dönüş jiroskoptan gelir**; jiroskobun sıfır kayması robot dururken öğrenilir. `use_imu: false` yalnızca tekerlekleri kullanır. | Dönerken tekerlek kayar ve tekerlek aralığı tam bilinmez. `robot_localization` (EKF) aynı konulara takılabilir; bu iki sensör için gerekmedi. |
| **Damgalar MCU'nun saatinden gelir**, ROS saatiyle farkı yavaşça süzülür (`mcu_state.hpp`). | İletinin geldiği an, seri hattın ve işletim sisteminin gecikme oynamalarını taşır; SLAM taramayı yanlış konuma yerleştirirdi. |
| **Protokol ayrı bir pakettir, sürüm numarası taşır.** Sürücü başka sürüm konuşan MCU'ya komut yollamaz. | MCU ve bilgisayar aynı dosyayı derler; biri güncellenip öbürü unutulursa sessizce yanlış anlamak yerine hata verir. |
| **ros2_control kullanılmaz.** | Tekerlek denetimi zaten MCU'dadır; bilgisayarda yalnızca ince bir sürücü kalır. |
| **nav2_bringup kullanılmaz**, dört Nav2 sunucusu doğrudan açılır. Yol izleyici Regulated Pure Pursuit, planlayıcı Smac 2D'dir. | Açılan her düğüm launch dosyasında görünür. Hız yumuşatıcıya gerek yoktur: ivmeyi MCU sınırlar. |
| **Acil durdurma MCU'dadır**: buton basılıyken PWM kesilir. | Bilgisayar ya da ROS takılsa da çalışır. |
| **MCU kodu 0.6 saniye komut almazsa durur.** | Bağlantı koparsa robot gitmeyi sürdürmemeli. |
| **Robotun gövdesi basittir**: kutu, iki tahrik tekeri, dört avare teker. Hazır 3B model yoktur. | Denenen robotun görünüşü değil yazılımıdır. |
| **Avare tekerler sürtünmesiz, sabit kürelerdir.** | Dönen çatal modellenmez. Bedeli: avare tekerin yön değiştirirken robotu itmesi simülasyonda görülmez. |
| **Tahrik tekerinin çarpışma şekli ince disktir**, görseli geniştir. | Geniş silindir yere iç kenarından basıyor, robot odometriden %10 fazla dönüyordu. |
| **Lidar ve kamera MCU'dan geçmez**, doğrudan ROS'a köprülenir. | Gerçek robotta da genellikle bilgisayara bağlıdırlar. |
| **Motor, sürücü ve enkoder değerleri varsayımdır.** | Ortada gerçek bir robot yok; değerler 7 kg'lık bir robota göre seçildi. |

## ESP32-S3 kartı

| Karar | Neden |
|---|---|
| **`Esp32Hal` Halzebo'dadır** (`halzebo/esp32`, bir ESP-IDF bileşeni); robot yalnızca pinlerini yazar. | Her robot aynı 150 satırı kopyalamasın. Bedeli: PWM frekansı (20 kHz) ve seri port (dahili USB) sabittir; başkası gerekirse sınıf değişir. |
| **Pinin yönü listede yazılır** (`output`, `input_pullup`...), ilk kullanıma bakılmaz. | Çıkışlar açılışta, uygulama başlamadan düşük olur; girişe yazmak hata iletisi verir. |
| **PlatformIO ve ESP-IDF kullanılır**, `esp32` klasörleri ayrı projelerdir; colcon onları derlemez. | ROS çalışma alanı ESP araçlarını istemez. Uygulama (`app.hpp`) ve protokol kopyalanmaz, yerinden derlenir. |
| **Seri port kartın dahili USB'sidir**, günlük iletileri UART0'a gider. | Ek çevirici gerekmez, protokolün arasına yazı karışmaz. Gerçek hız 115200 baud ile sınırlı değildir. |
| **Uygulama 1. çekirdekte, FreeRTOS göreviyle 10 ms'de bir çalışır.** | USB ve sistem işleri 0. çekirdekte kalır, adım zamanlamasını bozmaz. |
| **`step()` bir saniye takılırsa kart yeniden başlar.** | LEDC son PWM değerini sürdürürdü; takılan yazılım motoru döndürmeye devam etmemeli. |
| **Enkoder farkları her okumada toplanır**, donanım sayacının taşma kesmesi kullanılmaz. | PCNT 16 bittir. Kesme ile okuma arasındaki yarış ortadan kalkar; bedeli en az 100 ms'de bir okumaktır, uygulama 10 ms'de okur. |
| **Acil durdurma butonu normalde kapalıdır**, pin dahili dirençle yükselir. | Kopan kablo da robotu durdurur. |
| **`bench` programı motoru karttaki bir kesmeyle taklit eder**, sinyaller gerçek pinlerden geçer. | LEDC, PCNT, USB ve zamanlama, motor ve kablo olmadan denenir. Motorun elektriği, gürültü ve gerçek yük denenmez. |
| **Ölçümler yarım adım payla gönderilir.** | İlk kart denemesinde bulundu: gerçek saat birkaç mikrosaniye oynadığı için 20 ms'lik gönderim ara sıra 30 ms'ye kayıyordu. Gazebo'nun saati kusursuz olduğundan simülasyonda görülmedi. |

## Tekrarlanabilirlik

`test_simulation.py`, Gazebo'yu adım adım ilerletir ve komutları hep aynı simülasyon anında yollar:
iki çalıştırma bit düzeyinde aynıdır. `ros2 launch` ile açılan simülasyonda ise komutun MCU'ya
hangi adımda ulaştığı ROS'un ve işletim sisteminin zamanlamasına bağlıdır; sonuçlar çok yakın
çıkar ama aynı olması garanti değildir.

## Sıradaki adımlar

1. `tamr`'ı Arduino'ya taşımak: enkoder okuma kodu ve `Wire` üzerinden okunan bir IMU gerekir; simüle MPU6050 hazırdır. Sonra `hal.hpp` ve ESP32 kodu silinir.
2. Yük altında denemek: ileri besleme yüksüz robota göredir.
3. ESP32-S3'e gerçek motor sürücüsü, enkoder ve IMU bağlamak; kart şimdilik sanal tekerleklerle denendi.
4. Seri hattın hızını, gecikmesini ve bayt kaybını taklit etmek.
5. IMU'ya gürültü ve sıfır kayması eklemek: simülasyondaki jiroskop kusursuz, bu yüzden odometri
   gerçekte olacağından iyi görünüyor.
