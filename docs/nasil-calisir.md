# Halzebo nasıl çalışıyor?

Bu belge Halzebo'nun bugün izlediği yolu baştan sona anlatır. Kurulum için [README](../README.md), kararların tek
tek nedenleri için [tasarim.md](tasarim.md).

1. [Fikir](#1-fikir)
2. [Kim neyi yazar?](#2-kim-neyi-yazar)
3. [Bütün sistem, katman katman](#3-bütün-sistem-katman-katman)
4. [Tek dosya, iki derleme](#4-tek-dosya-iki-derleme)
5. [Bir komutun yolculuğu](#5-bir-komutun-yolculuğu)
6. [Zaman nasıl akar?](#6-zaman-nasıl-akar)
7. [Örnek: sınır anahtarına kadar git](#7-örnek-sınır-anahtarına-kadar-git)
8. [Karta takılan çipler: I2C](#8-karta-takılan-çipler-i2c)
9. [Yanlış yapınca ne olur?](#9-yanlış-yapınca-ne-olur)
10. [Simülasyonun göstermediği](#10-simülasyonun-göstermediği)
11. [Neden Arduino, bugün neredeyiz?](#11-neden-arduino-bugün-neredeyiz)

## 1. Fikir

**Robotun Arduino kodunu taklit etmiyoruz, kodun kendisini Gazebo'da çalıştırıyoruz.**

```mermaid
flowchart TB
    INO["arm.ino
robotun kodu, tek dosya"]
    API["Arduino işlevleri
analogWrite, digitalRead, delay, Serial, Wire"]
    INO --> API
    API -->|gerçek kart için derlenince| CORE["Kartın kendi Arduino çekirdeği"]
    API -->|simülasyon için derlenince| HALZEBO["Halzebo"]
    CORE --> REAL["Gerçek motor, enkoder, LED"]
    HALZEBO --> SIM["Gazebo'daki motor, enkoder, LED"]

    classDef kod fill:#fff3bf,stroke:#e67700,color:#212529
    classDef sim fill:#d0ebff,stroke:#1971c2,color:#212529
    classDef kart fill:#d3f9d8,stroke:#2f9e44,color:#212529
    class INO,API kod
    class HALZEBO,SIM sim
    class CORE,REAL kart
```

`arm.ino` motora hiç dokunmaz, yalnızca `analogWrite(9, 172)` der. 9 numaralı pinin arkasında ne olduğunu bilmez.
Gerçek kartta orada bir motor sürücüsü, simülasyonda Gazebo'daki bir eklem vardır. Kod aynı kaldığı için,
simülasyonda bulduğunuz hata robotta da olacak olan hatadır.

Donanımı koddan ayıran bu katmana HAL (donanım soyutlama katmanı) denir. Kendi HAL'imizi öğretmek yerine herkesin
bildiğini kullanıyoruz: **bizim HAL'imiz Arduino'dur.**

## 2. Kim neyi yazar?

```mermaid
flowchart LR
    subgraph SIZ["Sizin projeniz"]
        INO["arm.ino
robotun kodu"]
        YAML["halzebo.yaml
hangi pin neye bağlı"]
        SDF["arm.sdf
robotun modeli"]
        DEV["mpu6050.cpp
takılan çip, gerekiyorsa"]
    end
    subgraph HAL["Halzebo"]
        ARD["halzebo_arduino
Arduino işlevlerinin
simülasyondaki karşılığı"]
        PLUG["halzebo
Gazebo eklentisi: kodu çalıştırır,
pinleri eklemlere bağlar"]
    end
    GZ["Gazebo
fizik"]
    INO --> ARD
    DEV --> ARD
    ARD <--> PLUG
    YAML --> PLUG
    SDF --> GZ
    PLUG <--> GZ

    classDef kod fill:#fff3bf,stroke:#e67700,color:#212529
    classDef sim fill:#d0ebff,stroke:#1971c2,color:#212529
    classDef gz fill:#e9ecef,stroke:#495057,color:#212529
    style SIZ fill:none,stroke:#e67700
    style HAL fill:none,stroke:#1971c2
    class INO,YAML,SDF,DEV kod
    class ARD,PLUG sim
    class GZ gz
```

Sarı kutular sizin, mavi kutular Halzebo'nundur. Halzebo robotunuzu tanımaz: eklem adları, pinler ve motor değerleri
hep sizin dosyalarınızdan gelir. Gerçek karta yalnızca `arm.ino` ve kullandığı kitaplıklar gider.

Sarı kutuların en önemlisi kablolamadır. Gerçek robotta kabloyla yaptığınızı burada YAML ile yaparsınız:

```yaml
motors:
  - joint: arm_joint                            # modeldeki hangi eklemi döndürüyor
    driver: {type: pwm_dir, pwm: 9, dir: 8}     # sürücü kartın hangi pinlerinde
    stall_torque: 2.0     # Nm, dururken, tam gerilimde
    no_load_speed: 6.0    # rad/s, yüksüz, tam gerilimde
    max_torque: 1.5       # Nm, sürücünün akım sınırı
encoders:
  - {joint: arm_joint, ticks_per_rev: 4000, a: 2, b: 3}
outputs:
  - {pin: 13, visual: led}                      # pin yüksekken modeldeki "led" parlar
```

Yeni bir parça eklerken nereye yazacağınız şuna bağlıdır:

```mermaid
flowchart TD
    Q{"Ne ekliyorsunuz?"}
    Q -->|"Motor ya da enkoder"| M["halzebo.yaml
motors, encoders"]
    Q -->|"Buton ya da sınır anahtarı"| I["halzebo.yaml
inputs"]
    Q -->|"LED ya da röle"| O["halzebo.yaml
outputs"]
    Q -->|"I2C ile konuşan çip"| D["Küçük bir C++ sınıfı
bölüm 8"]
    Q -->|"Analog sensör, servo, SPI çipi"| N["Henüz yok"]

    classDef yaml fill:#fff3bf,stroke:#e67700,color:#212529
    classDef cpp fill:#d0ebff,stroke:#1971c2,color:#212529
    classDef yok fill:#ffe3e3,stroke:#c92a2a,color:#212529
    class M,I,O yaml
    class D cpp
    class N yok
```

## 3. Bütün sistem, katman katman

Büyük bir robotta MCU'nun üstünde bir de bilgisayar vardır: haritayı çıkarır, yolu planlar ve MCU'ya hız komutu yollar.
En üstteki yazılımdan en alttaki motora kadar bütün sistem şöyledir:

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 420}}}%%
flowchart TB
    PC["KATMAN 1: Bilgisayar (ROS 2)
Nav2 ve SLAM yolu bulur
base_driver hız komutunu yollar, ölçümleri alır"]
    APP["KATMAN 2: Robotun kodu
arm.ino ve hazır kitaplıklar
denetim, zaman aşımı, acil durdurma"]
    API["KATMAN 3: Arduino işlevleri
analogWrite, attachInterrupt, delay, Serial, Wire"]
    PC <-->|"seri port"| APP
    APP <--> API

    subgraph SIM["Simülasyonda"]
        direction TB
        S4["KATMAN 4: halzebo_arduino
işlevlerin simülasyon karşılığı
simüle I2C çipleri"]
        S5["KATMAN 5: halzebo eklentisi
motor sürücüsü, motor, enkoder
kablolama: halzebo.yaml"]
        S6["KATMAN 6: Gazebo
eklemler ve fizik"]
        S4 <--> S5
        S5 <--> S6
    end

    subgraph KART["Gerçek robotta"]
        direction TB
        K4["KATMAN 4: Arduino çekirdeği
işlevlerin o karttaki karşılığı"]
        K5["KATMAN 5: Kart ve kablolar
PWM, kesme, I2C
motor sürücüsü, enkoder, çipler"]
        K6["KATMAN 6: Robotun kendisi
motorlar ve mekanik"]
        K4 <--> K5
        K5 <--> K6
    end

    API <--> SIM
    API <--> KART

    classDef kod fill:#fff3bf,stroke:#e67700,color:#212529
    classDef sim fill:#d0ebff,stroke:#1971c2,color:#212529
    classDef kart fill:#d3f9d8,stroke:#2f9e44,color:#212529
    style SIM fill:none,stroke:#1971c2
    style KART fill:none,stroke:#2f9e44
    class PC,APP,API kod
    class S4,S5,S6 sim
    class K4,K5,K6 kart
```

**Komutlar aşağı, ölçümler yukarı gider.** İlk üç katman iki tarafta da aynıdır, değişen yalnızca alttaki üç katmandır.
Her katman yalnızca komşusunu tanır; altının değiştiğini üsttekiler bu yüzden fark etmez.

- **Seri port:** bilgisayar simülasyonda `/tmp/...` altındaki sanal portu, gerçek robotta `/dev/ttyACM0`'ı açar. ROS 2
  tarafında değişen yalnızca bu yoldur.
- **Lidar ve kamera** şemada yoktur, çünkü MCU'dan geçmezler. Simülasyonda Gazebo'dan, gerçek robotta kendi
  sürücülerinden doğrudan ROS 2'ye gelirler.
- **Küçük robotta 1. katman gerekmez.** Kol örneğinde bilgisayar yoktur, seri portu yalnızca siz okursunuz.
- **Altı katmanın hepsini kullanan tek örnek [`tamr`](../src/tamr)'dır.** Onun MCU kodu henüz Arduino'ya taşınmadı: 3. ve 4.
  katmanda şimdilik eski arayüz, `hal.hpp` durur.

## 4. Tek dosya, iki derleme

```mermaid
flowchart LR
    INO["arm.ino"]
    INO -->|"colcon build"| CPP["C++'a çevrilir,
Halzebo'nun Arduino
çekirdeğiyle derlenir"]
    CPP --> SO["libhalzebo_example.so"]
    SO --> GZ["Gazebo eklentisi yükler"]
    INO -->|"Arduino IDE ya da pio run"| AVR["Kartın Arduino
çekirdeğiyle derlenir"]
    AVR --> BIN["Karta yüklenen dosya"]
    BIN --> MCU["Uno, ESP32-S3"]

    classDef kod fill:#fff3bf,stroke:#e67700,color:#212529
    classDef sim fill:#d0ebff,stroke:#1971c2,color:#212529
    classDef kart fill:#d3f9d8,stroke:#2f9e44,color:#212529
    class INO kod
    class CPP,SO,GZ sim
    class AVR,BIN,MCU kart
```

Simülasyon tarafını projenizin `CMakeLists.txt` dosyasındaki tek satır kurar:

```cmake
halzebo_add_sketch(${PROJECT_NAME} arm)   # arm/ klasöründeki sketch'ten lib<proje adı>.so üretir
```

Aynı olan **kaynak dosyadır**, derlenmiş dosya değildir. Simülasyondaki `.so` bilgisayarınızın işlemcisi içindir; Uno'nun
ya da ESP32'nin işlemcisi taklit edilmez. [10. bölümdeki](#10-simülasyonun-göstermediği) sınırların çoğu buradan gelir.

## 5. Bir komutun yolculuğu

[`arm.ino`](../src/halzebo_example/arm/arm.ino) kolu 1 radyana götürürken şu halka döner:

```mermaid
flowchart LR
    A["arm.ino
hata = hedef - açı
analogWrite(9, ...)"]
    B["Motor sürücüsü
pin 9: ne kadar
pin 8: hangi yöne"]
    C["Motor
gerilim ve hızdan
tork hesaplar"]
    D["Gazebo fiziği
torkla kol hızlanır"]
    E["Enkoder
açıyı tike,
tiki pin 2 ve 3'te
kesmeye çevirir"]
    A --> B --> C --> D --> E --> A

    classDef kod fill:#fff3bf,stroke:#e67700,color:#212529
    classDef sim fill:#d0ebff,stroke:#1971c2,color:#212529
    classDef gz fill:#e9ecef,stroke:#495057,color:#212529
    class A kod
    class B,C,E sim
    class D gz
```

Motor modeli tek bir formüldür ([`Motor.hh`](../src/halzebo/src/Motor.hh)). `duty`, -1 (tam geri) ile 1 (tam ileri)
arasındaki gerilim oranıdır:

```
tork = stall_torque × (duty − hız / no_load_speed)      sonra ±max_torque ile sınırlanır
```

Aynı halkaya hareketin iki anında bakalım:

| | Başlangıç | 0,1 saniye sonra |
|---|---|---|
| Kolun açısı, hızı | 0 rad, 0 rad/s | 0,324 rad, 4,31 rad/s |
| Enkoderin saydığı | 0 tik | 206 tik |
| Kodun gördüğü hata | 1,0 | 0,676 |
| `analogWrite(9, ...)` | 255 | 172 |
| Formülün verdiği tork | 2,0 Nm | −0,09 Nm |
| Kola uygulanan | **1,5 Nm** (akım sınırı) | **−0,09 Nm** (hafif fren) |

İkinci sütunda kod hâlâ "ileri" diyor, ama motor hafifçe frenliyor. Kol o gerilimin karşılığı olan hızdan daha
hızlı döndüğü için motor üreteç gibi davranır. Hızı doğrudan ekleme yazan bir simülasyonda bunu göremezsiniz.

Kol böyle böyle hedefe yaklaşır ve 0,47 saniyede hedefin 0,02 radyan yakınına girer. LED o an yanar:

| Zaman (s) | 0 | 0,10 | 0,25 | 0,50 | 0,75 | 1,0 |
|---|---|---|---|---|---|---|
| Açı (rad) | 0 | 0,324 | 0,799 | 0,986 | 0,999 | 0,999 |

## 6. Zaman nasıl akar?

Arduino kodu beklemeyi sever: `delay(1000)`, `while (digitalRead(4) == LOW) {}`. Gazebo ise bekleyemez, her
milisaniyede bir fizik adımı atmak zorundadır. Bunu şöyle çözüyoruz: **kod beklerken sırayı Gazebo'ya bırakır, sonra
kaldığı satırdan sürer.**

```mermaid
sequenceDiagram
    participant G as Gazebo fiziği
    participant H as Halzebo eklentisi
    participant S as arm.ino

    G->>H: yeni adım (1 ms)
    H->>H: enkoder ve girişleri oku
    H->>S: kaldığın yerden sür
    S->>S: analogWrite(9, 0)
    S->>H: delay(1000), sırayı bırakıyorum
    H->>G: motorun torku
    loop 1000 ms dolana kadar, her adımda
        G->>H: yeni adım
        H->>S: biriken kesmeleri ver
        S->>H: süre dolmadı, sıra sende
        H->>G: motorun torku
    end
    H->>S: süre doldu
    S->>S: delay'den sonraki satır
```

Kodun saati, bilgisayarın değil simülasyonun saatidir. Gazebo'yu duraklatınca `millis()` de durur. Yavaş bilgisayarda
simülasyon yavaşlar ama sonuç değişmez: aynı komutlar aynı anda gelirse iki çalıştırma aynıdır.

Her işlevin ne kadar sürdüğünü biz belirleriz:

| Kodda | Simülasyonda süresi |
|---|---|
| `delay(5)` | 5 ms |
| `millis()`, `micros()`, `digitalRead()`, `yield()` | 10 µs |
| `loop()`'un bir turu | 10 µs, artı içindekiler |
| `digitalWrite()`, `analogWrite()`, hesaplar | 0 |
| `Serial.print()` | 64 baytlık tampon dolana kadar 0, sonra baud hızında bekletir |
| `Wire` | Hattın hızına göre: 100 kHz'de 14 bayt okumak yaklaşık 1,5 ms |

İki sonucu akılda tutun:

- **İçinde hiç Arduino işlevi olmayan bekleme Gazebo'yu dondurur**, çünkü sırayı bırakacak bir yer yoktur:

  ```cpp
  while (!bayrak);            // Gazebo donar
  while (!bayrak) yield();    // olur
  ```

- **Sensörler `period_us` aralıklarında tazelenir** (örneklerde 1 ms). Kod o sırada pini yüz kez okusa da aynı değeri
  görür. Enkoder kenarları kaybolmaz, bir sonraki adımın başında sırayla kesme olarak gelir.

## 7. Örnek: sınır anahtarına kadar git

Açılışta kolunun nerede olduğunu bilmeyen robotlar, kolu bir anahtara değene kadar sürüp orayı sıfır sayar. Bunu
sıfırdan kuralım. Önce README'deki [Kendi projeniz](../README.md#kendi-projeniz) komutlarıyla örneği `src/my_robot`
olarak kopyalayın, sonra iki dosyayı değiştirin.

**Kablolama.** `gazebo/halzebo.yaml`'ın sonuna ekleyin. Kol 0,80 radyanı geçince 4 numaralı pin yükselir:

```yaml
inputs:
  - {pin: 4, joint: arm_joint, above: 0.80}
```

**Kod.** `arm/arm.ino`'nun yeni içeriği:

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
colcon build --symlink-install && source install/setup.bash
gz sim -r src/my_robot/gazebo/arm.sdf
cat /tmp/halzebo-arm      # ikinci terminalde
```

```
anahtar 0.800  durdu 0.840
0.000
-0.496
-0.496
```

Çıktı, koda bakınca görünmeyen iki şey söylüyor:

- **Kol anahtara değdiği yerde durmuyor.** 0,800'de değiyor, 0,840'ta duruyor. Anahtarın hemen arkasında mekanik
  bir dayama olsaydı kol ona çarpardı. Çözüm anahtara daha yavaş yaklaşmaktır.
- **Hedef −0,5 iken kol −0,496'da kalıyor.** Hata küçülünce `fabs(duty) * 255` 1'in altına iner, `analogWrite` tam sayı
  aldığı için 0 olur ve motor durur.

Kopyayla gelen `test/test_arm.py` eski kolun hareketini bekler; `colcon test` için onu da yeni harekete uyarlayın.

## 8. Karta takılan çipler: I2C

Kartın hatları sayılıdır, takılabilecek çipler sayısız. Bu yüzden işi böldük: **hattı Halzebo sağlar, çipi proje
yazar.** Simüle çip gerçek çiple aynı dili, yani yazmaç adreslerini ve baytları konuşur. İnternetten indirdiğiniz
hazır kitaplık da farkı anlamaz.

[`halzebo_example_imu`](../src/halzebo_example_imu) örneğinde bir tabla saniyede 90 derece döner. Hızını, üstündeki
MPU6050'nin jiroskobundan öğrenir. Bir ölçümün yolu şöyledir:

```mermaid
sequenceDiagram
    participant S as turntable.ino
    participant L as MPU6050_light (hazır kitaplık)
    participant W as Wire (Halzebo)
    participant C as mpu6050.cpp (simüle çip)
    participant G as Gazebo

    C->>G: tabla ne hızla dönüyor?
    G-->>C: 1,571 rad/s (90 derece/s)
    C->>C: 90 × 65,5 = 5895, yazmaçlara 0x17 0x07
    S->>L: mpu.update()
    L->>W: 0x68'e yaz: 0x3B'den başla
    L->>W: 14 bayt iste
    W->>C: oku
    C-->>W: ... 0x17 0x07
    W-->>L: 14 bayt (hattın süresi kadar bekletir)
    L->>L: 5895 / 65,5 = 90
    S->>L: mpu.getGyroZ()
    L-->>S: 90 derece/s
```

Simüle çipin özü, Gazebo'dan aldığını veri sayfasındaki yazmaca koymaktır. Şu, hep 25 derece gösteren bir TMP102
sıcaklık sensörüdür:

```cpp
#include "halzebo/i2c_device.hpp"

class SimulatedTmp102 : public halzebo::I2cRegisters {
public:
    void update(gz::sim::EntityComponentManager&, const gz::sim::Model&) override
    {
        set_be16(0x00, 25.0 * 256);   // 0 numaralı yazmaç: sıcaklık, yüksek bayt önce
    }
};
static halzebo::I2cConnection<SimulatedTmp102> sensor{0x48};   // 0x48 adresine tak
```

Dosyayı `DEVICES` ile verirsiniz. Böylece yalnızca simülasyonda derlenir, gerçek karta gitmez:

```cmake
halzebo_add_sketch(${PROJECT_NAME} my_sketch
  LIBRARIES libraries/MPU6050_light   # iki tarafta da kullanılır
  DEVICES gazebo/tmp102.cpp)          # yalnızca simülasyonda
```

Neden kestirmeden "Gazebo'dan açısal hızı ver" diyen bir işlev yazmıyoruz? Çünkü o zaman ölçek, birim ve eksen
hataları görünmezdi, hazır kitaplık da hiç denenmemiş olurdu. Bedeli, çipin veri sayfasını okumanızdır.

## 9. Yanlış yapınca ne olur?

Kural şudur: **hiçbir şey çalışıyormuş gibi görünmez.** Aşağıdakiler örneği bilerek bozunca çıkan iletilerdir:

| Yaptığınız | Gördüğünüz |
|---|---|
| LED'i YAML'da 13 yerine 12'ye bağlamak | `Uygulama 13 numaralı çıkış pini ile çalışmak istedi, yapılandırmada öyle bir çıkış pini yok; 'outputs' listesine ekleyin.` |
| `stall_torque`'u yanlış yazmak | `halzebo.yaml: satır 9: bilinmeyen alan 'stal_torque'` |
| Modelde olmayan bir eklem yazmak | `'arm' modelinde 'kol' eklemi yok. Modeldeki eklemler: fix, arm_joint` |
| Henüz karşılığı olmayan `analogRead` | Derlenmez: `arm.ino:39: undefined reference to 'analogRead'` |

Pin uyarısında kod çalışmayı sürdürür. YAML hatalarında Gazebo açık kalır ama robot sürülmez; terminalde
`MCU uygulaması çalışmıyor` yazar.

## 10. Simülasyonun göstermediği

Halzebo kodunuzun **mantığını** ve robotla **ilişkisini** dener. Kartın kendisini denemez.

| Simülasyonda görülür | Yalnızca gerçek kartta görülür |
|---|---|
| Ters yön, yanlış pin numarası | Gevşek kablo, elektriksel gürültü |
| Yanlış kazanç, hedefi aşma, titreme | Motorun sürtünmesi, dişli boşluğu, pilin zayıflaması |
| Yavaş `Serial` ya da I2C'nin `loop()`'u geciktirmesi | Uzun hesabın süresi (simülasyonda 0) |
| Yanlış enkoder çözünürlüğü | Kesmenin hesabın ortasında gelmesi (yarış koşulu) |
| Çip ölçeği ve birim hatası | Uno'da 16 bitlik `int`'in taşması, belleğin yetmemesi |

Sol sütunun da bir koşulu var: **YAML gerçeği anlatmalı.** Motorun değerlerini ya da çipin yazmacını yanlış biliyorsanız
simülasyon da sizinle birlikte yanılır.

## 11. Neden Arduino, bugün neredeyiz?

İlk sürümde kendi HAL'imiz vardı: `hal.hpp`. Çalışıyordu, ama kullanıcının kodunu ona göre baştan yazması gerekiyordu.

| | Önceki yol: `hal.hpp` | Bugünkü yol: Arduino |
|---|---|---|
| Kullanıcı ne öğrenir? | Halzebo'nun işlevlerini ve C++ şablonlarını | Yeni bir şey değil, bildiği Arduino'yu |
| Elindeki kod | Yeniden yazılır | Standart işlevleri kullanıyorsa olduğu gibi derlenir |
| `delay()` ve bekleyen döngü | Kullanılamaz, Gazebo donar | Çalışır |
| Hazır kitaplıklar | Uyarlanmadan kullanılamaz | Standart işlevlerle yetinenler çalışır |
| Yeni kart desteği | Her kart için HAL sınıfı yazılır | Kartın Arduino çekirdeği zaten var |
| Bedeli | Kullanıcının emeği | ESP32'nin `ledc`'si, FreeRTOS gibi karta özel kod simülasyonda derlenmez |

Bugünkü durum:

| | |
|---|---|
| ✅ Çalışıyor | Motor, enkoder, buton, LED, `Serial`, I2C çipleri; hepsi Gazebo'da, otomatik testleriyle |
| 🟡 Yarım | Örnekler Uno ve ESP32-S3 için derlendi, ama gerçek motor ya da sensörle hiç denenmedi |
| 🟡 Taşınacak | Büyük örnek [`tamr`](../src/tamr) hâlâ `hal.hpp` kullanıyor; taşınınca `hal.hpp` silinecek |
| ❌ Yok | `analogRead`, `Servo`, SPI çipleri, PWM ve yön pinli olandan başka motor sürücüsü |

[rapor.md](rapor.md) Arduino'ya geçmeden önce yazıldı. Ölçümleri `hal.hpp`'li sürümündür; "var olan kod olduğu gibi
çalışmaz" gibi eleştirilerinin bir bölümü bugünkü yolla karşılandı.
