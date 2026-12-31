# Tasarım

Halzebo'nun nasıl kurulduğu ve neden böyle kurulduğu. Gazebo eklentilerini, SDF'i, ROS 2'yi ve Arduino'yu bilen, ama
Halzebo'nun içini bilmeyen biri için yazıldı. Kullanmayı öğrenmek için [README](../README.md), temel anlatım için
[nasil-calisir.md](nasil-calisir.md) daha uygundur. `tamr` robotunun kararları
[src/tamr/tasarim.md](../src/tamr/tasarim.md)'dedir.

- [Mimari](#mimari): [neyi çözüyor](#neyi-çözüyor), [parçalar](#parçalar), [bir fizik adımı](#bir-fizik-adımı),
  [kod nasıl bekler](#kod-nasıl-bekler), [eklenti ile kod arasındaki sınır](#eklenti-ile-kod-arasındaki-sınır),
  [açılış, hata, sıfırlama](#açılış-hata-sıfırlama)
- [Kararlar](#kararlar): [eklenti](#eklenti), [zaman](#zaman), [pinler ve kesmeler](#pinler-ve-kesmeler),
  [komponentler](#komponentler), [I2C ve SPI](#i2c-ve-spi), [Arduino uyumu](#arduino-uyumu), [derleme](#derleme),
  [küçük örnek](#küçük-örnek)
- [CI](#ci), [sıradaki adımlar](#sıradaki-adımlar)

Üç kelime hep aynı anlamdadır:

- **Kod:** kullanıcının Arduino sketch'i. Gerçek kartta da simülasyonda da aynı dosyadır.
- **Kart:** kodu çalıştıran, pinleri olan devre. Simülasyonda yerini `halzebo_arduino`'daki **sanal kart** alır.
- **Komponent:** karta takılan her şey: motor, enkoder, sensör, LED, I2C çipi.

# Mimari

## Neyi çözüyor?

Gerçek robotta tekerleği bilgisayar değil, karttaki kod döndürür: hız denetimi, ivme sınırı, zaman aşımı ve acil durdurma
oradadır. Gazebo'nun alışılmış yolları bu kodu atlar:

| | Denetim nerede çalışır? | Ekleme ne gider? | Karttaki kod denenir mi? |
|---|---|---|---|
| `DiffDrive` eklentisi | Gazebo eklentisinde | İstenen hız | Hayır |
| `gz_ros2_control` | ROS 2 denetleyicisinde | Denetleyicinin komutu | Hayır |
| Halzebo | Arduino kodunun kendisinde | Pindeki PWM'den hesaplanan motor torku | Evet |

Denetim gerçek robotta da bilgisayardaysa doğru araç `gz_ros2_control`'dür. Halzebo, denetimin bir mikrodenetleyicide
olduğu robotlar içindir.

## Parçalar

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 420}}}%%
flowchart TB
    PC["Bilgisayardaki yazılım
örneğin bir ROS 2 düğümü"]
    subgraph GZ["Gazebo süreci"]
        direction TB
        SYS["halzebo-system (eklenti)
halzebo paketi"]
        subgraph SO["libmy_robot.so"]
            direction LR
            KOD["Kod
arm.ino"]
            KART["Sanal kart
halzebo_arduino"]
            KOMP["Komponentler
halzebo_components ve sizinkiler"]
            KOD <-->|"digitalWrite, Wire"| KART
            KART <-->|"pinler, I2C, SPI"| KOMP
        end
        ECM["Gazebo'nun ECM'i
eklemler, gövdeler"]
        SYS <-->|"host.h"| SO
        KOMP <-->|"gz::sim::Joint, Link..."| ECM
    end
    PC <-->|"sanal seri port"| SYS

    classDef kod fill:#fff3bf,stroke:#e67700,color:#212529
    classDef sim fill:#d0ebff,stroke:#1971c2,color:#212529
    classDef gz fill:#e9ecef,stroke:#495057,color:#212529
    style GZ fill:none,stroke:#495057
    style SO fill:none,stroke:#1971c2
    class KOD kod
    class SYS,KART,KOMP sim
    class PC,ECM gz
```

| Paket | İçinde ne var? | Neyi bilmez? |
|---|---|---|
| [`halzebo`](../src/halzebo/halzebo) | Gazebo eklentisi: `.so`'yu yükler, zamanı verir, seri portu açar | Pinleri, komponent türlerini, robotu |
| [`halzebo_arduino`](../src/halzebo/halzebo_arduino) | Sanal kart: Arduino işlevleri, pin tablosu, kesmeler, I2C ve SPI; komponent yazma arayüzü | Robotu, hazır komponentleri |
| [`halzebo_components`](../src/halzebo/halzebo_components) | Hazır komponentler | Robotu, eklentinin içini |

İki şey ilk bakışta şaşırtır:

- **Eklenti eklemlere dokunmaz.** Modeldeki eklemi bulan, torku veren, konumu okuyan komponenttir. Eklenti ona yalnızca
  ECM'i verir.
- **Komponentler ayrı eklentiler değildir**, kodla aynı `.so`'da derlenirler. Pin tablosu o `.so`'nun içindedir.

## Bir fizik adımı

Eklenti `ISystemConfigure` ve `ISystemPreUpdate` arayüzlerini kullanır; her şey `PreUpdate` içinde, fiziğin çalıştığı iş
parçacığında olur. Sıra her adımda aynıdır:

1. **Her komponentin `update()`'i çağrılır.** Sensör, ECM'den ölçtüğünü pine ya da yazmaca yazar. Motor pindeki PWM'e bakıp
   eklemin torkunu verir.
2. **`period_us` dolduysa kod çalışır.** Önce bekleyen kesmeler gelir, sonra kod kaldığı satırdan sürer.
3. **Gazebo fizik adımını atar** (`Update` aşaması): torkları uygular, yeni konumları hesaplar.

`period_us` 3000, fizik adımı 1 ms ise:

| Fizik adımı | 0. ms | 1. ms | 2. ms | 3. ms | 4. ms |
|---|---|---|---|---|---|
| Komponentler | ✔ | ✔ | ✔ | ✔ | ✔ |
| Kod | 0-3 ms'lik işini yapar | | | 3-6 ms'lik işini yapar | |
| Fizik | ✔ | ✔ | ✔ | ✔ | ✔ |

Bundan iki sonuç çıkar:

- **Sensör taze, motor bir adım geridedir.** Kod, komponentin aynı adımda yazdığı ölçümü okur. Kodun yazdığı PWM'i ise
  motor bir sonraki fizik adımında görür.
- **Kod kendi dilimini tek seferde, önden koşar.** 0. ms'de çağrılınca 3 ms'lik işini hemen bitirir. Bu sırada sensörler
  değişmez (HC-SR04'ün yankısı gibi zamanı belli darbeler dışında), motor da dilimin sonundaki PWM'i görür. `period_us`'yi fizik adımına eşit tutmak bu farkı en aza indirir;
  örnekler ve `tamr` 1000 kullanır.

## Kod nasıl bekler?

`delay(1000)` geri dönmez, `PreUpdate` ise dönmek zorundadır. Bu yüzden kod Gazebo ile aynı iş parçacığında, ama **kendi
yığınında** çalışır. İki yığın arasında Linux'un `ucontext` işlevleriyle geçilir: `swapcontext` bir işlevi ortasında bırakır,
sonra kaldığı yerden sürdürür. Python'daki coroutine'lere benzer, ama kodun bundan haberi yoktur.

Kartın bir saati vardır ve onu Arduino işlevleri ilerletir: `delay(5)` 5 ms, `digitalRead()` 10 µs harcar. Kod o dilimdeki
süresini bitirince denetim Gazebo'ya döner. `delay(1000)`, `period_us` 1000 iken bin kez gidip gelir.

Bedeli de buradan doğar: **içinde hiç Arduino işlevi çağrılmayan döngü saati ilerletmez** ve Gazebo'yu dondurur
(`while (!bayrak);`). Aradaki hesabın süresi de sayılmaz.

## Eklenti ile kod arasındaki sınır

Eklenti robotun `.so`'sunu `dlopen` ile yükler, içindeki tek bir C işlevini arar ve onunla iki işlev tablosu alıp verir
([`host.h`](../src/halzebo/halzebo/include/halzebo/host.h)):

| Yön | İşlevler |
|---|---|
| Eklenti → `.so` (`halzebo_host_t`) | `time_us`, `serial_read`, `serial_write` ve `period_us` değeri |
| `.so` → eklenti (`halzebo_app_t`) | `add_component`, `finish_components`, `update_components`, `init`, `step` |

- **İşlevin adında sürüm vardır** (`halzebo_bind_v5`). Tablolardan biri değişince sayı artar; eski `.so` çökmek yerine
  "halzebo_add_sketch ile yeniden derleyin" hatasıyla reddedilir.
- **Tablo C'dir, ama içinden C++ nesneleri geçer.** ECM'in ve `<component>`'in adresi `void*` olarak verilir, komponent onları
  geri çevirir. Bu yüzden eklenti ile `.so` aynı Gazebo sürümüyle derlenmelidir.
- **Bu sınırı kullanıcı görmez.** `.so` tarafını `halzebo_add_sketch` derlemeye kendisi ekler.

## Açılış, hata, sıfırlama

**Açılış.** `Configure` sırasında `<plugin>` okunur, seri port açılır, `.so` yüklenir, her `<component>` için bir komponent
kurulup `configure()`'u çağrılır. Bundan sonra pin takılamaz. `setup()` ilk `PreUpdate`'te, komponentlerin ilk `update()`'inden
sonra başlar. Kartın saati o anda sıfırdır.

**Hata.** Yanlış bir alan ya da olmayan bir eklem Gazebo'yu kapatmaz: nedeni terminale yazılır, robot sürülmez. Sonradan hata
veren komponentte de böyledir.

**Sıfırlama.** Eklenti `ISystemReset` kullanmaz. Dünya sıfırlanınca Gazebo eklentiyi baştan kurar; `.so` kapanıp yeniden
yüklenir, genel değişkenler ilk değerlerine döner. Gerçek kartın reset düğmesi gibidir.

# Kararlar

Hepsi değiştirilebilir. **Bedeli** kararın kaybettirdiğini, sondaki dosya adları değiştirmenin neye dokunduğunu söyler.

## Eklenti

**Kart kodu ayrı bir `.so`'dur, eklenti onu `dlopen` ile yükler.** Eklenti robotu bilmeden derlenir, kod değişince yeniden
derlenmez. gdb, Gazebo sürecinde doğrudan sketch'te durur.
*Bedeli:* kod çökerse Gazebo da çöker. Kod durumunu genel değişkenlerde tuttuğu için aynı `.so` iki modelde birden
çalışamaz; eklenti bunu hatayla reddeder. → `App.cc`

**Hangi kodun hangi aralıkla çalışacağı model dosyasındadır** (`<app>`, `<period_us>`), ayrı bir yapılandırma dosyası yoktur.
Ayarlar ve kablolama tek yerde durur. İlk sürümde ayrı bir `halzebo.yaml` vardı; çalışan Gazebo'ya sonradan eklenen modelin
dosya yolu bilinmediği için göreli yolu bulunamıyordu. → `System.cc`, `fields.hpp`, model dosyaları

**`<plugin>`'de bilinmeyen alan hatadır.** `<period>` gibi bir yazım yanlışı sessiz kalmaz. → `System.cc`

**Bilgisayarla bağlantı sanal seri porttur** (Linux'un sanal terminali), Gazebo ya da ROS konusu değil. Bilgisayardaki yazılım
da değişmeden gerçek robota geçer: yalnızca port `/tmp/...` yerine `/dev/ttyACM0` olur. Çerçeveleme ve bozuk bayt hataları
simülasyonda da görülür.
*Bedeli:* hattın kendisi taklit edilmez. Çok yazan kod baud hızında bekletilir ([zaman](#zaman)), ama baytlar bilgisayara
hemen ulaşır; bilgisayardan gelenlerde hız sınırı hiç yoktur. Karşıda okuyan yoksa tampon dolunca yazılanlar düşer.
→ `SerialPort.cc`

**Hata veren kod durdurulur, ama `.so`'su dünya kapanana ya da sıfırlanana dek bellekte kalır.** Komponentin Gazebo'ya verdiği
veri (LED'in `VisualCmd`'i gibi) `.so`'daki kodu kullanır; `.so` hemen kapatılınca Gazebo çöküyordu. → `System.cc`

## Zaman

**Kod, fizik ile aynı iş parçacığında ve simülasyon saatiyle çalışır.** Sonuç bilgisayarın hızına bağlı kalmaz, duraklatınca
kart da durur, kilit gerekmez. `period_us` fizik adımının tam katı değilse eklenti çalışmayı reddeder, yoksa aralıklar düzensiz
olurdu. → `System.cc`

**Kod kendi yığınında çalışır (`ucontext`), beklerken sırayı Gazebo'ya bırakır.** `delay()` ve bekleyen döngüler olduğu gibi
çalışır. Ayrı bir iş parçacığı da bunu sağlardı, ama kilit ister ve sonucun yinelenmesini zorlaştırırdı.
*Bedeli:* Arduino işlevi çağırmayan döngü Gazebo'yu dondurur. Kesmeler yalnızca kod bir Arduino işlevindeyken geldiği için
yarış koşulları görülmez. → `core.cpp`

**Saat ya da pin okumak ve `loop()`'un bir turu 10 µs sürmüş sayılır.** `while (millis() < t)` ilerler, `micros()` farkı bir
dilimin içinde de sıfır kalmaz. Hiçbir karta eşit değildir, Uno'ya yakındır.
*Bedeli:* hesabın süresi yoktur; ağır bir filtre simülasyonda bedavadır. → `core.cpp`, `kCallUs`

**`Serial` baud hızında gönderir**, 64 baytlık tampon dolunca kodu bekletir. 9600 baud'da çok yazmanın `loop()`'u yavaşlatması
sık bir hatadır, simülasyonda da görülmelidir. → `core.cpp`

**Zamanı belli pin değişikliği tam o anda olur**, dilimin sonunu beklemez (`write_at`, `tone`, `Servo`); kesmesi de o anda gelir.
HC-SR04'ün yankısında 1 ms'lik yuvarlama 17 cm demektir. `write()` ile yazılanlar (enkoder) ise dilimin başında topluca gelir,
çünkü fizik adımının içindeki anları bilinmez. → `core.cpp`, `board.cpp`

**`random()` tohum verilmezse her çalıştırmada aynı sayıları üretir**, Uno'daki gibi. Testler yinelenebilir kalır. → `core.cpp`

## Pinler ve kesmeler

**PWM dalga olarak üretilmez, yalnızca oranı taşınır.** Motor için önemli olan ortalamadır; dalga saniyede binlerce değişiklik
olurdu. `tone` ve `Servo` ise pinde **gerçek darbeler** üretir: servo açıyı darbenin eninden anlar ve bir servo saniyede yalnızca
100 değişikliktir. Yanlış darbe eni böylece simülasyonda da görülür. → `core.cpp`, `servo.cpp`

**Pin değişikliği komponente anında haber verilir.** Step motor darbeleri fizik adımından kısadır, `on_change` hepsini görür.
*Bedeli:* bu çağrı kodun yığınında olur, içinde ECM'e erişilemez; komponent gelenleri biriktirip `update()`'te kullanır.
→ `board.cpp`

**Komponentin yazdığı kenarlar koda sırayla, kesme olarak verilir.** Bir dilimde on kenar olduysa kesme işlevi on kez çalışır ve
pinleri o kenarın anındaki hâliyle okur; `loop()` ise en son hâli görür. `noInterrupts()` sırasında kenarlar bekler, kaybolmaz.
→ `core.cpp`, `board.cpp`

**Enkoder tikleri hazır sayı olarak değil, A/B kenarları olarak gelir.** Kullanıcının enkoder kodu da denenmiş olur, ters takılan
uç görülür. Kolun açılışta durduğu yer tik sayılmaz. → `encoder.cpp`

**Analog pine gerilim değil, tam ölçeğe oranı (0..1) yazılır.** `duty()` ile aynı birimdir, sanal kartın 3,3 V mu 5 V mu olduğunu
bilmek gerekmez.
*Bedeli:* volt veren sensörün komponenti kartın gerilimine kendisi böler; `analogReference` yoktur. → `board.hpp`, `core.cpp`

**`analogRead` 10 bittir, `A0` 14 numaralı pindir**, Uno'daki gibi; 100 µs sürer. Arduino'nun belgelediği varsayılan 10 bittir.
ESP32 12 bit okur; `analogReadResolution` ile eşitlenir. → `core.cpp`, `Arduino.h`

**Pine yazan komponent ilk seviyeyi `configure()` içinde vermelidir.** Kart açılırken pin bellidir ve aynı pine yazan iki komponent
açılışta yakalanır, ayrı bir giriş/çıkış bildirimi gerekmez. → `board.cpp`

**İç direnç taklit edilmez.** Pini bir komponent sürüyorsa direncin etkisi yoktur. Sürmüyorsa `INPUT_PULLUP` gerçek kartta HIGH,
burada LOW okunur; kod bunu isteyince uyarı yazılır. → `core.cpp`

**Seviyeye bağlı kesme (`LOW`, `HIGH`) yoktur**, yalnızca `CHANGE`, `RISING` ve `FALLING` vardır. Gerçek kartta pin o seviyede
kaldıkça yeniden gelir; öbürünü bağlayan kod uyarılır. → `core.cpp`

## Komponentler

**Komponent, kartın pinleri ile Gazebo'yu birleştiren tek bir C++ sınıfıdır** (`halzebo::Component`). Pinler `halzebo::board`'dan,
eklemler doğrudan `gz::sim`'den gelir; Gazebo'yu saran ayrı bir katman yoktur. Her sürücü için eklentiyi değiştirmek gerekmez ve
Gazebo'nun sunduğu her şey kullanılabilir.
*Bedeli:* yazan kişi biraz Gazebo API'si bilmelidir. → `component.hpp`, `board.hpp`

**Sensör ölçümü ECM'den okunur, Gazebo konusundan değil.** Konu başka bir iş parçacığından, belirsiz bir anda gelir; ECM aynı
adımın değerini verir ve sonuç yinelenebilir olur. MPU6050 bu yüzden Gazebo'nun IMU sensörünü değil, gövdenin hız ve ivmesini
kullanır.
*Bedeli:* ölçüm gürültüsüzdür. Kamera ve lidar gibi yalnızca konudan gelen veriler bu yola uymaz. → `component.hpp`,
`gazebo_imu.hpp`

**`update()` her fizik adımında, koddan önce çağrılır.** Gazebo torku tek adım uygular; `period_us`'de bir verilseydi motor aradaki
adımlarda boşta kalırdı. → `System.cc`

**Komponent model dosyasında `<component type="...">` ile takılır ve alanlarını kendisi okur**, Gazebo eklentileri gibi. Halzebo
türü bulur, elemanı olduğu gibi verir. Pin değişince yeniden derlenmez, kullanıcınınki ile hazır olan aynı yoldan bulunur. İlk
sürümlerde kablolama önce Halzebo'nun tanıdığı YAML listelerinde, sonra C++ dosyasındaydı.
*Bedeli:* Halzebo alanları bilmediği için yanlış yazılmış **isteğe bağlı** bir alanı yakalayamaz; zorunlular `required` ile
yakalanır. → `component.hpp`, `System.cc`

**Komponent ayrı bir `<plugin>` değildir**, kodla aynı `.so`'da derlenir. Pin tablosu oradadır.
*Bedeli:* komponent derlenmiş olarak değil, kaynak olarak paylaşılır. → `board.cpp`, `halzebo_add_sketch.cmake`

**Hazır komponentler ayrı bir pakettedir ve ayrıcalıkları yoktur**: kullanıcının kullandığı başlıklarla yazılırlar. Bir eksik çıkınca
araç herkes için gelişir (`required_joint`, `required_positive`). → `halzebo_components`

**Hazır türlerin adı `Halzebo` ile başlar** (`HalzeboMotor`). Aynı adda iki tür hatadır; kullanıcı kendi komponentine `Motor`
diyebilmelidir. → bütün model dosyaları

**L298N, MPU6050, MCP3008 ve AS5600 hazır komponenttir**, ayrı örnek paketleri yoktur. Her örnek aynı kol modelini ve proje
dosyalarını tekrarlıyordu, `mpu6050.cpp` `tamr`'da ikinci kez duruyordu. Kendi komponentini yazan da bu dosyalardan başlar.
*Bedeli:* bu çiplerin açılıp izlenecek kendi demosu yoktur, davranışlarını `test_components.cc` dener. → `halzebo_components`

**Motor, doğrusal hız-tork eğrisi ve tork sınırıdır.** Üç sayı da veri sayfasında bulunur ve en önemli iki sınırı verir: hızlandıkça
düşen tork, sürücünün akım sınırı.
*Bedeli:* sürtünme, ölü bölge ve pilin zayıflaması yoktur. L298N komponentinde akım sınırı da yoktur. → `motor.cpp`, `l298n.cpp`

**Mesafe sensörü fizik motorunun ışınlarıyla ölçer** (`RaycastData`), Gazebo'nun lidar sensörüyle değil. Ekran kartı istemez,
`update()` içinde okunur.
*Bedeli:* yalnızca `<collision>` görülür; yüzeyin eğimi ve sesi yutması hesaba katılmaz, 15 derecelik koni 9 ışındır. Gazebo 8.16'da
ışın isteme biçimi değişti, ikisi de desteklenir. Sonuç hiç gelmezse komponent "önü boş" demez, hata verir. → `ultrasonic.cpp`

## I2C ve SPI

**Çip bayt düzeyinde taklit edilir.** Kod `Wire` ve `SPI` ile gerçek çiple konuşur gibi konuşur, komponent yazmaçları doldurur.
Kartın hatları sonlu, çipler sonsuzdur: Halzebo hattı sağlar, çip bir komponenttir. Çipin hazır kitaplığı da değişmeden çalışır;
ölçek, birim ve eksen hataları görülür.
*Bedeli:* hazırı olmayan çip için kullanıcı veri sayfası okur. → `i2c.hpp`, `spi.hpp`, `wire.cpp`, `spi.cpp`

**I2C ve SPI uçları, `board::Pin` gibi komponentin içine konan parçalardır**; komponent onlardan türemez. Bir çip hattın yanında kesme
pini de taşıyabilir, iki adreste durabilir. İlk sürümde I2C çipi ayrı bir sınıftı ve `period_us`'de bir güncellenirdi:
`period_us` 10000 iken I2C'li motor hedefi 0,39 radyan aşıyordu. → `i2c.hpp`, `spi.hpp`, `registers.hpp`

**Hiç değer verilmemiş yazmaca dokunan kod uyarılır.** Komponentte unutulan bir özellik, 0 okuyup çalışıyormuş gibi görünmez.
→ `registers.hpp`

**SPI'da mod, bit sırası ve CS denetlenir; SCK, MISO ve MOSI denetlenmez.** Yanlış mod ve unutulan CS en sık SPI hatalarıdır, hat
pinleri ise kartın kendisine aittir. CS, kod dokunana kadar yüksektir. → `spi.cpp`

**SPI'da bir konuşma, CS düştüğü andaki yazmaçları okur.** Bayt bayt okuyan kod arada Gazebo'ya sıra verebilir; iki ölçümün baytları
karışmasın. Gerçek çiplerin çoğu da böyle yapar. → `SpiRegisters`

**I2C Uno'nunki gibidir**: 32 bayt, `setClock()` hızında; kart hatta yalnızca denetleyicidir. Her kartta geçerli en dar sınır budur.
→ `Wire.h`, `SPI.h`

## Arduino uyumu

**Kullanıcının gördüğü donanım katmanı Arduino'dur.** İlk sürümde kendi arayüzümüz (`hal.hpp`) vardı; kullanıcının kodunu ona göre
baştan yazması gerekiyordu. Aynı Arduino kodu ise AVR, STM32 ve ESP32'de zaten derlenir ve gerçek kartı kendi çekirdeği sürer.
*Bedeli:* enkoder sayacı, PWM frekansı gibi karta özel donanım standart işlevlerle kullanılamaz. → bütün kodlar

**Karşılığı olmayan işlev derlenmez.** Boş bir işlev, çalışıyormuş gibi görünürdü. Derlenmesi gereken ama işini yapamayanlar terminale
yazar: `INPUT_PULLUP`, `LOW` kesmesi, `Wire.onReceive` ve `onRequest`. (SerialTransfer gibi kitaplıklar son ikisini, kullanılmasalar
da derler.) → `core.cpp`, `wire.cpp`

**`Print`, `Stream` ve `String` Arduino'nun kendi [ArduinoCore-API](https://github.com/arduino/ArduinoCore-API)'sinden değiştirilmeden
kopyalanır.** Davranışları gerçek kartlarla aynı olsun.
*Bedeli:* lisansı LGPL 2.1'dir, Halzebo'nun lisansı seçilirken hesaba katılmalıdır. → `third_party/`

**`Servo.h` çekirdeğin içindedir**, Arduino'nun kitaplığı derlenmez: o kitaplık her kartın zamanlayıcısına ayrı yazılmıştır, Gazebo'yu
tanımaz. → `Servo.h`, `servo.cpp`

## Derleme

**Kod bir `.ino` klasörü ya da yalnızca `.cpp` içeren bir klasördür.** `.ino` varsa Arduino IDE'nin, yoksa PlatformIO'nun `src/`
kuralları geçerlidir. Eldeki proje, dosyaları taşınmadan simülasyona bağlanır. → `halzebo_add_sketch.cmake`

**Sanal kart her kodla birlikte yeniden derlenir**, ortak kitaplık değildir. Arduino'da her şey genel değişkendir (`Serial`, `Wire`);
ortak kitaplıkta iki robotun durumu karışırdı. → `halzebo_add_sketch.cmake`

**Kodlar `-fno-gnu-unique` ile derlenir.** GCC, Gazebo başlıklarındaki bazı `static` değişkenleri süreçte tek olacak biçimde
işaretler ve böyle bir simge taşıyan `.so`'yu `dlclose` kapatamaz. O zaman dünya sıfırlanınca kod baştan yüklenmez, eski
değişkenlerle sürerdi. → `halzebo_add_sketch.cmake`

**Hazır komponentler `DEVICES ${HALZEBO_COMPONENTS}` ile seçilir**, kullanıcının dosyalarıyla aynı yoldan. `halzebo_add_sketch`'te
onları tanıyan bir satır yoktur.
*Bedeli:* kullanılmayanlar da derlenir. → `halzebo_components.cmake`

**Başka bir komponent paketi `DEVICES`'a CMake hedefi olarak verilir** (`my_components::components`). Bu bir `INTERFACE` hedefidir:
kendisi derlenmez, kaynak dosyalarını ve onların istediği kitaplıkları kullanana taşır. Kullanan proje kitaplığı bilmez.
Unutulan `find_package` derlemede söylenir; boş kalan bir değişken ancak Gazebo açılınca belli olurdu. Kitaplığı olmayan
`${HALZEBO_COMPONENTS}` değişken olarak kaldı. → `halzebo_add_sketch.cmake`, [komponentler.md](komponentler.md), `ci.yml`

## Küçük örnek

- **`halzebo_example` kopyalanacak bütün bir pakettir**: model, kablolama, kod, PlatformIO projesi ve test. Yeni kullanıcı parçaları
  kendisi birleştirmesin; testler örneğin hep çalıştığını gösterir.
- **Pinler Uno'da, ESP32-S3'te ve model dosyasında aynıdır.** Kodda karta göre ayrılan satır kalmaz. 2 ve 3, Uno'nun kesme alabilen
  tek pinleridir.
- **ROS ve launch dosyası yoktur**, `gz sim` ile açılır. İlk denemede öğrenilecek şey azalır.
- **Kol yatay döner.** Yerçekimi yük bindirmez, tek satırlık oransal denetim yeter.

# CI

[`ci.yml`](../.github/workflows/ci.yml), `main`'e her push'ta README'deki kurulum adımlarını temiz bir `ros:jazzy` kabında uygular ve
bütün testleri çalıştırır; [komponentler.md](komponentler.md)'deki paket tarifini de dener. README'nin ilk derleme adımı temiz
bilgisayarda hata veriyordu; geliştirme bilgisayarında Gazebo zaten kurulu olduğu için görülmedi. Komutlar belgeden okunmaz, dosyaya
kopyalanmıştır: belge değişince o da elle değiştirilir. Gerçek kart için derleme (PlatformIO) denenmez.

# Sıradaki adımlar

1. Yük altında denemek: ileri besleme yüksüz robota göredir.
2. ESP32-S3'e gerçek motor sürücüsü, enkoder ve IMU bağlamak; kart şimdilik sanal tekerleklerle denendi.
3. Seri hattın gecikmesini ve bayt kaybını taklit etmek.
4. IMU'ya gürültü ve sıfır kayması eklemek: simülasyondaki jiroskop kusursuz, bu yüzden odometri gerçekte olacağından iyi görünüyor.
5. Lisans seçmek: lisanssız kodu başkası kullanamaz.
