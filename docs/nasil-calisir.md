# Halzebo nasıl çalışıyor?

Bu belge şu soruyu yanıtlar: **kodum bir pine PWM veriyor, bu nasıl oluyor da Gazebo'daki motoru döndürüyor?**
Kurulum için [README](../README.md), hazır komponentler ve kendinizinkini yazmak için [komponentler.md](komponentler.md),
kararların nedenleri için [tasarim.md](tasarim.md).

1. [Dört kavram](#1-dört-kavram)
2. [Bir PWM'in yolculuğu](#2-bir-pwmin-yolculuğu)
3. [Dönüş yolu: enkoder](#3-dönüş-yolu-enkoder)
4. [Zaman nasıl akar?](#4-zaman-nasıl-akar)
5. [Kod yazarken bilinmesi gerekenler](#5-kod-yazarken-bilinmesi-gerekenler)
6. [Aynı kod gerçek karta nasıl gidiyor?](#6-aynı-kod-gerçek-karta-nasıl-gidiyor)
7. [Bütün sistem, katman katman](#7-bütün-sistem-katman-katman)
8. [Yanlış yapınca ne olur?](#8-yanlış-yapınca-ne-olur)
9. [Simülasyonun göstermediği](#9-simülasyonun-göstermediği)
10. [Neden Arduino, bugün neredeyiz?](#10-neden-arduino-bugün-neredeyiz)

## 1. Dört kavram

| Kavram | Ne demek? | Gerçekte | Simülasyonda |
|---|---|---|---|
| **Kod** | Sizin yazdığınız program | `arm.ino` | Aynı `arm.ino` |
| **Kart** | Kodu çalıştıran, pinleri olan devre | ESP32, Uno (AVR) | Halzebo'nun **sanal kartı** |
| **Komponent** | Karta takılan her şey | Motor ve sürücüsü, enkoder, buton, LED, MPU6050 | **Komponent modeli** ve Gazebo'daki parçası |
| **Kablolama** | Hangi komponent hangi pinde | Jumper kablolar | Model dosyasındaki (`.sdf`) `<component>` elemanları |

Bütün fikir şu iki satırdadır:

```mermaid
flowchart LR
    subgraph S["Simülasyonda"]
        direction LR
        A2["Kod
aynı arm.ino"] --> B2["Sanal kart
Halzebo"] -->|"arm.sdf"| C2["Komponent modeli
Gazebo'daki kolu döndürür"]
    end
    subgraph G["Gerçekte"]
        direction LR
        A1["Kod
arm.ino"] --> B1["Kart
ESP32, Uno"] -->|"kablo"| C1["Komponent
motor"]
    end

    classDef kod fill:#fff3bf,stroke:#e67700,color:#212529
    classDef sim fill:#d0ebff,stroke:#1971c2,color:#212529
    classDef kart fill:#d3f9d8,stroke:#2f9e44,color:#212529
    style G fill:none,stroke:#2f9e44
    style S fill:none,stroke:#1971c2
    class A1,A2 kod
    class B1,C1 kart
    class B2,C2 sim
```

Kod motora hiçbir zaman "dön" demez. Karta "9 numaralı pine şu kadar PWM ver" der, gerisini bilmez. Bu yüzden kartı ve
komponenti sahteleriyle değiştirince kodun haberi olmaz. "Donanım soyutlama" denen şey yalnızca budur.

Gazebo tarafında bilmeniz gereken tek kelime **eklem**dir: robotun dönen ya da kayan yeri. Gazebo motor, pin ya da PWM
bilmez. Bildiği "bu ekleme şu kadar tork uygula" ve "bu eklem şu an hangi açıda" gibi şeylerdir. **Halzebo'nun işi, pin
dilini eklem diline çevirmektir.**

> Kaynak kodda ve öbür belgelerde komponente yer yer "aygıt" (`DEVICES`) denir. Aynı şeydir.

## 2. Bir PWM'in yolculuğu

Örneğimiz tek motorlu kol: [`halzebo_example`](../src/halzebo/halzebo_example). Kod şunu çağırıyor olsun:

```cpp
digitalWrite(8, HIGH);   // yön: ileri
analogWrite(9, 172);     // hız: 255 üzerinden 172
```

### Önce bağlantı: kod ile kol birbirini nasıl buluyor?

Kod ile Gazebo'daki kol birbirini tanımaz. Onları iki ortak ad birbirine bağlar: **pin numarası** ve **eklem adı**.

```mermaid
flowchart LR
    INO["arm.ino
analogWrite(9, ...)"]
    COMP["arm.sdf, komponent
pwm: 9
joint: arm_joint"]
    JOINT["arm.sdf, robotun modeli
joint name = arm_joint"]
    INO ---|"ortak ad: pin 9"| COMP
    COMP ---|"ortak ad: arm_joint"| JOINT

    classDef kod fill:#fff3bf,stroke:#e67700,color:#212529
    class INO,COMP,JOINT kod
```

Ortadaki, model dosyasında Halzebo'nun `<plugin>`'inin içindeki `<component>`'tir. "9 numaralı pinin ucunda,
`arm_joint`'i döndüren bir motor var" der:

```xml
<component type="HalzeboMotor">
  <pwm>9</pwm>                         <!-- kartın hangi pinlerine takılı -->
  <dir>8</dir>
  <joint>arm_joint</joint>             <!-- Gazebo'da hangi eklemi döndürüyor -->
  <stall_torque>2.0</stall_torque>     <!-- Nm, dururken, tam gerilimde -->
  <no_load_speed>6.0</no_load_speed>   <!-- rad/s, yüksüz, tam gerilimde -->
  <max_torque>1.5</max_torque>         <!-- Nm, sürücünün akım sınırı -->
</component>
```

Gazebo açılırken Halzebo kodunuzu yükler ve her `<component>` için bir komponent kurar. Motor komponenti bu alanları
bir kez okur, `arm_joint`'i modelde bulur ve bağlantıyı aklında tutar.

### Sonra altı adım

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 420}}}%%
flowchart TB
    A["1. adım, KOD
analogWrite(9, 172)"]
    B["2. adım, SANAL KART
172 / 255 = 0,675"]
    C["3. adım, SANAL KART
pin tablosuna yazar: 9 numara = 0,675"]
    D["4. adım, KOMPONENT MODELİ
pin 9 ve pin 8'e bakar, tork hesaplar"]
    E["5. adım, KOMPONENTTEN GAZEBO'YA
arm_joint'e bu torku uygula"]
    F["6. adım, GAZEBO
kol hızlanır"]
    A --> B --> C --> D --> E --> F

    classDef kod fill:#fff3bf,stroke:#e67700,color:#212529
    classDef sim fill:#d0ebff,stroke:#1971c2,color:#212529
    classDef gz fill:#e9ecef,stroke:#495057,color:#212529
    class A kod
    class B,C,D,E sim
    class F gz
```

Her adımı yapan gerçek kod, sadeleştirilmiş olarak aşağıdadır.

**1. Kod `analogWrite`'ı çağırır.** Gerçek kartta bu işlevi ESP32'nin ya da Uno'nun Arduino paketi sağlar. Simülasyonda
aynı adlı işlevi Halzebo sağlar. İşin püf noktası budur: ad aynı, arkası farklı.

**2. Halzebo'nun `analogWrite`'ı sayıyı orana çevirir** ([`core.cpp`](../src/halzebo/halzebo_arduino/core/core.cpp)):

```cpp
void analogWrite(pin_size_t pin, int value)
{
    halzebo::board::set(pin, constrain(value, 0, 255) / 255.0);   // 172 / 255 = 0,675
}
```

Gerçek kartta 9 numaralı pin bu sırada saniyede yüzlerce kez açılıp kapanır. Simülasyonda bu dalga üretilmez, yalnızca
oranı taşınır; motor için önemli olan odur.

**3. Oran sanal kartın pin tablosuna yazılır** ([`board.cpp`](../src/halzebo/halzebo_arduino/core/board.cpp)):

```cpp
duties[9] = 0.675;   // "9 numaralı pinde şu an 0,675 var"
```

Kodun işi burada biter, motora henüz bir şey olmadı. Gerçekte de böyledir: kart pini sürer, motoru tanımaz.

**4. Komponent modeli pinlere bakar.** Halzebo her fizik adımında, yani simülasyonun her milisaniyesinde, her
komponentin `update()` işlevini çağırır. Motorunki şudur ([`motor.cpp`](../src/halzebo/halzebo_components/components/motor.cpp)):

```cpp
speed   = arm_joint'in şu anki hızı;                              // Gazebo'dan okunur
voltage = dir_.level() ? pwm_.duty() : -pwm_.duty();              // motor sürücüsünün yaptığı iş
torque  = stall_torque * (voltage - speed / no_load_speed);       // motorun yaptığı iş
torque  = clamp(torque, -max_torque, max_torque);                 // sürücünün akım sınırı
```

`pwm_` pin 9'a, `dir_` pin 8'e takılı uçlardır. Motor ne kadar hızlı dönüyorsa torku o kadar düşer; gerçek DC motor da
böyledir.

**5. Tork Gazebo'ya verilir:**

```cpp
joint_.SetForce(ecm, {torque});
```

Motorun simülasyona "değdiği" tek satır budur. `ecm`, Gazebo'nun içindeki her şeyin durduğu yerdir; eklemlere oradan ulaşılır.

**6. Gazebo fiziği hesaplar.** Kolun kütlesine ve bu torka bakıp yeni hızını ve açısını bulur, ekranda kol döner.

### Aynı yolculuk, gerçek sayılarla

Örnek kod kolu 1 radyana götürürken, hareketin iki anında:

| | Tam başlangıçta | 0,103 saniye sonra |
|---|---|---|
| Kod: `analogWrite(9, ...)` | 255 | 172 |
| Pin tablosu: pin 9 | 1,0 | 0,675 |
| Gazebo'dan okunan hız | 0 | 4,32 rad/s |
| Motorun torku | 2 × (1,0 − 0) = 2,0 Nm | 2 × (0,675 − 4,32 / 6) = −0,09 Nm |
| Gazebo'ya verilen | **1,5 Nm** (akım sınırı) | **−0,09 Nm** |

İkinci sütunda kod hâlâ "ileri" diyor ama tork eksi. Kol o PWM'in karşılığından hızlı döndüğü için motor hafifçe
frenliyor. Kod bunu bilmez, gerçekte de bilmezdi.

## 3. Dönüş yolu: enkoder

Motor yolu koddan Gazebo'ya gider, enkoder yolu tersine. Kablolaması da aynı yerdedir:

```xml
<component type="HalzeboEncoder">
  <a>2</a>
  <b>3</b>
  <joint>arm_joint</joint>
  <ticks_per_rev>4000</ticks_per_rev>
</component>
```

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 420}}}%%
flowchart LR
    F["GAZEBO
arm_joint 0,329 radyanda"]
    G["KOMPONENT MODELİ
0,329 / 2π × 4000 = 209 tik"]
    H["SANAL KART
yeni her tik için pin 2 ya da 3
değişir, kesme gelir"]
    I["KOD
onEncoderA() çalışır
ticks = ticks + 1"]
    F --> G --> H --> I

    classDef kod fill:#fff3bf,stroke:#e67700,color:#212529
    classDef sim fill:#d0ebff,stroke:#1971c2,color:#212529
    classDef gz fill:#e9ecef,stroke:#495057,color:#212529
    class F gz
    class G,H sim
    class I kod
```

Kodunuz açıyı Gazebo'dan hazır almaz, tikleri kendisi sayar. A ve B kablolarını ters takarsanız ya da
`ticks_per_rev`'i yanlış bilirseniz simülasyonda da yanlış sayar. Kolun açılışta durduğu yer tik üretmez: gerçek enkoder
gibi bu da konumu değil, yalnızca hareketi bildirir.

İki yolu birleştirince halka kapanır: kod tikleri okur, yeni PWM'i yazar, motor torku değiştirir, kol döner, yeni tikler
gelir. Kol böylece 0,47 saniyede hedefin 0,02 radyan yakınına girer.

## 4. Zaman nasıl akar?

Arduino kodu beklemeyi sever: `delay(1000)`, `while (digitalRead(4) == LOW) {}`. Gazebo ise bekleyemez, her milisaniyede
bir fizik adımı atmak zorundadır. Çözüm: **kod beklerken sırayı Gazebo'ya bırakır, sonra kaldığı satırdan sürer.**

```mermaid
sequenceDiagram
    participant G as Gazebo
    participant H as Halzebo
    participant K as Kod

    G->>H: yeni adım (1 ms)
    H->>G: komponentler: sensörü oku, motorun torkunu ver
    H->>K: kaldığın yerden sür
    K->>H: analogWrite(9, 172)
    H->>H: pin tablosuna yaz
    K->>H: delay(1000), sırayı bırakıyorum
    loop 1000 ms dolana kadar, her adımda
        G->>H: yeni adım
        H->>G: komponentler: sensörü oku, motorun torkunu ver
        H->>K: gelen kesmeler
        K->>H: süre dolmadı, sıra sende
    end
    H->>K: süre doldu, sonraki satır
```

Şemadaki döngüye dikkat edin: kod uyurken motor dönmeye devam eder, çünkü pin tablosunda hâlâ 0,675 yazar. Gerçek kartta
da `delay()` PWM'i kesmez. Komponentler koddan önce çalıştığı için motor, yeni yazılan PWM'i bir sonraki adımda, 1 ms
sonra uygular.

Kodun saati bilgisayarın değil simülasyonun saatidir. Gazebo'yu duraklatınca `millis()` de durur. Her işlevin ne kadar
sürdüğünü Halzebo belirler:

| Kodda | Simülasyonda süresi |
|---|---|
| `delay(5)` | 5 ms |
| `millis()`, `micros()`, `digitalRead()`, `yield()` | 10 µs |
| `analogRead()` | 100 µs |
| `pulseIn()` | Darbe bitene ya da süre dolana kadar; 1 µs'ye kadar doğru ölçer |
| `shiftIn()` | 80 µs |
| `loop()`'un bir turu | 10 µs, artı içindekiler |
| `digitalWrite()`, `analogWrite()`, `shiftOut()`, `tone()`, `servo.write()`, hesaplar | 0; ses ve servo darbeleri kod başka iş yaparken sürer |
| `Serial.print()` | 64 baytlık tampon dolana kadar 0, sonra baud hızında bekletir |
| `Wire`, `SPI` | Hattın hızına göre: 100 kHz I2C'de 14 bayt okumak yaklaşık 1,5 ms, 1 MHz SPI'da 0,1 ms |

İki sonucu akılda tutun:

- **İçinde hiç Arduino işlevi olmayan bekleme Gazebo'yu dondurur**, çünkü sırayı bırakacak yer yoktur:

  ```cpp
  while (!bayrak);            // Gazebo donar
  while (!bayrak) yield();    // olur
  ```

- **Kod, sensörlerin yeni değerini `period_us` aralıklarında görür** (örneklerde 1000, yani 1 ms). Arada pini yüz kez
  okusa da aynı değeri alır. Zamanı belli darbeler (HC-SR04'ün yankısı) bunun dışındadır, adımın içinde de değişir. Enkoder tikleri kaybolmaz, sonraki adımın başında sırayla gelir.

## 5. Kod yazarken bilinmesi gerekenler

- **Kesmeler `period_us` aralıklarında, topluca gelir.** O aralıktan kısa darbeler de kesme olur, ama
  `loop()` içindeki `digitalRead` onları göremez. Enkoderi kesmeyle okuyun, yoksa tik kaçırırsınız.
- **`int` 32 bittir,** Uno'da 16. Uno'daki taşma hatası simülasyonda görülmez.
- **`analogRead` 0 ile 1023 arasında okur,** Uno'daki gibi. ESP32'de ise 0 ile 4095 arasındadır; aynı kod orada da
  doğru okusun diye `setup()`'ta `analogReadResolution(10)` çağırın. Uno'da bu işlev yoktur, satırı `#ifndef __AVR__`
  ile ayırın.
- **`A0`, model dosyasında 14 numaralı pindir**, `A7` 21'e kadar sırayla gider. ESP32-S3'te `A0` 1 numaralı pindir; bu
  yüzden kodda numara değil `A0` yazın.
- **SPI hattı 11, 12 ve 13 numaralı pinleri kullanır** (Uno'da MOSI, MISO, SCK). SPI kullanıyorsanız oraya LED takmayın.
- **Karta özel kod derlenmez:** `PORTB` gibi yazmaçlar, ESP32'nin `ledc` işlevleri, FreeRTOS. Böyle satırları
  `#ifndef ARDUINO_ARCH_GAZEBO` ile ayırabilirsiniz.
- **`Servo.h` ESP32'de başka bir kitaplıktır.** Gazebo'da hazırdır, Uno'da Arduino'nun `Servo` kitaplığını kurarsınız.
  O kitaplığın denediğimiz sürümü (1.3.0) ESP32'nin yeni çekirdeğiyle derlenmedi; orada aynı işlevleri veren
  [ESP32Servo](https://github.com/madhephaestus/ESP32Servo) derleniyor:

  ```cpp
  #ifdef ARDUINO_ARCH_ESP32
  #include <ESP32Servo.h>
  #else
  #include <Servo.h>
  #endif
  ```

**Durdurup incelemek:** kod Gazebo sürecinin içinde çalışır. `gz sim -s -r` ile penceresiz açın,
`sudo gdb -p $(pgrep -f '^gz sim')` ile bağlanın, `break loop` ve `continue` yazın.

## 6. Aynı kod gerçek karta nasıl gidiyor?

`arm.ino` iki kez, iki farklı yolla derlenir:

```mermaid
flowchart LR
    INO["arm.ino"]
    INO -->|"colcon build"| CPP["Halzebo'nun
Arduino işlevleriyle
derlenir"]
    CPP --> GZ["Gazebo yükler"]
    INO -->|"Arduino IDE ya da pio run"| AVR["Kartın kendi
Arduino işlevleriyle
derlenir"]
    AVR --> MCU["ESP32-S3'e ya da
Uno'ya yüklenir"]

    classDef kod fill:#fff3bf,stroke:#e67700,color:#212529
    classDef sim fill:#d0ebff,stroke:#1971c2,color:#212529
    classDef kart fill:#d3f9d8,stroke:#2f9e44,color:#212529
    class INO kod
    class CPP,GZ sim
    class AVR,MCU kart
```

Gerçek karta yalnızca `arm.ino` ve kullandığı kitaplıklar gider. `arm.sdf` ve yazdığınız komponentler gitmez,
çünkü orada gerçek kablolar ve gerçek komponentler vardır.

Aynı olan **kaynak dosyadır**, derlenmiş dosya değildir. Simülasyonda kod bilgisayarınızın işlemcisinde çalışır, ESP32'nin
ya da AVR'nin işlemcisi taklit edilmez. [9. bölümdeki](#9-simülasyonun-göstermediği) sınırların çoğu buradan gelir.

## 7. Bütün sistem, katman katman

Büyük bir robotta kartın üstünde bir de bilgisayar vardır: haritayı çıkarır, yolu planlar ve karta hız komutu yollar.
En üstteki yazılımdan en alttaki motora kadar bütün sistem şöyledir:

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 420}}}%%
flowchart TB
    PC["KATMAN 1: Bilgisayar (ROS 2)
Nav2 ve SLAM yolu bulur
base_driver hız komutunu yollar, ölçümleri alır"]
    APP["KATMAN 2: Kod
arm.ino ve hazır kitaplıklar
denetim, zaman aşımı, acil durdurma"]
    API["KATMAN 3: Arduino işlevleri
analogWrite, attachInterrupt, delay, Serial, Wire, SPI"]
    PC <-->|"seri port"| APP
    APP <--> API

    subgraph SIM["Simülasyonda"]
        direction TB
        S4["KATMAN 4: Sanal kart
pin tablosu, kesmeler, saat, I2C ve SPI hatları"]
        S5["KATMAN 5: Komponent modelleri
motor, enkoder, anahtar, I2C ve SPI çipleri
kablolama: model dosyası"]
        S6["KATMAN 6: Gazebo
eklemler ve fizik"]
        S4 <--> S5
        S5 <--> S6
    end

    subgraph KART["Gerçek robotta"]
        direction TB
        K4["KATMAN 4: Kart
ESP32, Uno"]
        K5["KATMAN 5: Komponentler
motor, enkoder, anahtar, I2C ve SPI çipleri
kablolama: gerçek kablolar"]
        K6["KATMAN 6: Robotun gövdesi
kol, tekerlek, yer"]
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

- **Seri port:** bilgisayar simülasyonda `/tmp/...` altındaki sanal portu, gerçek robotta `/dev/ttyACM0`'ı açar. ROS 2
  tarafında karta ilişkin değişen yalnızca bu yoldur.
- **Lidar ve kamera** şemada yoktur, çünkü karta değil bilgisayara bağlıdırlar.
- **Küçük robotta 1. katman gerekmez.** Kol örneğinde seri portu yalnızca siz okursunuz.
- **Altı katmanın hepsini kullanan tek örnek [`tamr`](../src/tamr)'dır.**

Halzebo üç pakettir: [`halzebo`](../src/halzebo/halzebo) Gazebo eklentisini, [`halzebo_arduino`](../src/halzebo/halzebo_arduino) sanal
kartı, yani Arduino işlevlerinin simülasyondaki karşılığını, pin tablosunu, I2C ve SPI hatlarını,
[`halzebo_components`](../src/halzebo/halzebo_components) ise hazır komponentleri içerir.

## 8. Yanlış yapınca ne olur?

Kural şudur: **hiçbir şey çalışıyormuş gibi görünmez.** Aşağıdakiler örneği bilerek bozunca çıkan iletilerdir:

| Yaptığınız | Gördüğünüz |
|---|---|
| LED'i model dosyasında 13 yerine 12'ye takmak | `pin 13: kod kullanıyor, ama pine takılı bir komponent yok; model dosyasına <component> ekleyin.` |
| `<period_us>` yerine `<period>` yazmak | `<plugin> içinde bilinmeyen alan <period>. Olabilecekler: app, period_us, serial, component` |
| `stall_torque`'u yanlış yazmak | `HalzeboMotor: <stall_torque> eksik` |
| Modelde olmayan bir eklem yazmak | `HalzeboMotor: modelde 'kol' eklemi yok. Modeldeki eklemler: fix, arm_joint` |
| İki komponentin aynı pine yazması | `HalzeboButton: pin 2: iki komponent birden yazıyor` |
| `<component>`'te bir alanı unutmak ya da yanlış yazmak | `HalzeboL298n: <ena> eksik` |
| `<ena>7x</ena>` yazmak | `HalzeboL298n: <ena> okunamadı: '7x'` |
| `type`'ı yanlış yazmak | `'HalzeboL298' adında bir komponent türü yok. Tanımlı olanlar: HalzeboAs5600, HalzeboButton, ...` |
| Komponent paketinin `find_package` satırını unutmak | Derlenmez: `my_components::components yok; önce find_package(my_components REQUIRED) yazın` |
| `CMakeLists.txt`'te `${HALZEBO_COMPONENTS}`'i unutmak | `'HalzeboMotor' adında bir komponent türü yok. Tanımlı olanlar: yok` |
| I2C adresini yanlış yazmak | `I2C: 0x30 adresinde komponent yok (takılı olanlar: 0x31).` |
| SPI'da CS pinini LOW yapmayı unutmak | `SPI: seçili komponent yok, okunan her bayt 0xFF'tir. Kod önce CS pinini LOW yapmalı (takılı olanlar: CS pini 10).` |
| Komponentte tanımlanmamış bir yazmacı okumak | `I2C 0x68: kod 0x77 yazmacını okudu, ama komponentte bu yazmaç yok.` |
| Pini süren komponent yokken iç dirence güvenmek | `pin 5: kod INPUT_PULLUP istedi, ama iç direnç taklit edilmez ve pini süren bir komponent yok; LOW okunur.` |
| Kesmeyi `LOW` ile bağlamak | `pin 4: LOW seviyesine bağlanan kesme simülasyonda hiç gelmez; CHANGE, RISING ya da FALLING kullanın.` |
| Henüz karşılığı olmayan `analogReference` | Derlenmez: `arm.ino:39: undefined reference to 'analogReference'` |
| Komponentte `pin.write(0.3)` yazmak | Derlenmez; analog değer için `write_analog` vardır |

Pin, kesme, I2C ve SPI uyarılarında kod çalışmayı sürdürür. Model dosyasındaki `<plugin>` ve komponent hatalarında Gazebo açık kalır ama robot sürülmez; terminalde
`MCU uygulaması çalışmıyor` yazar.

## 9. Simülasyonun göstermediği

Halzebo kodunuzun **mantığını** ve komponentlerle **ilişkisini** dener. Kartın kendisini denemez.

| Simülasyonda görülür | Yalnızca gerçek robotta görülür |
|---|---|
| Ters yön, yanlış pin numarası | Gevşek kablo, elektriksel gürültü |
| Yanlış kazanç, hedefi aşma, titreme | Motorun sürtünmesi, dişli boşluğu, pilin zayıflaması |
| Yavaş `Serial` ya da I2C'nin `loop()`'u geciktirmesi | Uzun hesabın süresi (simülasyonda 0) |
| Yanlış enkoder çözünürlüğü | Kesmenin hesabın ortasında gelmesi (yarış koşulu) |
| Çip ölçeği ve birim hatası | Uno'da 16 bitlik `int`'in taşması, belleğin yetmemesi |

Sol sütunun da bir koşulu var: **komponenti doğru anlatmalısınız.** Motorun değerlerini ya da çipin yazmacını yanlış
biliyorsanız simülasyon da sizinle birlikte yanılır.

## 10. Neden Arduino, bugün neredeyiz?

Kod ile kart arasında ortak bir dil gerekiyordu. İlk sürümde bu dili kendimiz yazmıştık: `hal.hpp` (artık yok). Çalışıyordu, ama
kullanıcının kodunu ona göre baştan yazması gerekiyordu. Arduino zaten birçok kartın konuştuğu ortak dildir.

| | Önceki yol: `hal.hpp` | Bugünkü yol: Arduino |
|---|---|---|
| Kullanıcı ne öğrenir? | Halzebo'nun işlevlerini ve C++ şablonlarını | Yeni bir şey değil, bildiği Arduino'yu |
| Elindeki kod | Yeniden yazılır | Standart işlevleri kullanıyorsa olduğu gibi derlenir |
| `delay()` ve bekleyen döngü | Kullanılamaz, Gazebo donar | Çalışır |
| Hazır kitaplıklar | Uyarlanmadan kullanılamaz | Standart işlevlerle yetinenler çalışır |
| Yeni kart desteği | Her kart için ayrı sınıf yazılır | Kartın Arduino paketi zaten var |
| Bedeli | Kullanıcının emeği | ESP32'nin `ledc`'si, FreeRTOS gibi karta özel kod simülasyonda derlenmez |

Bugünkü durum:

| | |
|---|---|
| ✅ Çalışıyor | [Hazır komponentler](komponentler.md#1-hazır-komponentler), `analogRead`, `pulseIn`, `tone`, `Serial`, I2C ve SPI hatları; hepsi Gazebo'da, otomatik testleriyle |
| ✅ Çalışıyor | Pinle, I2C ya da SPI ile bağlanan [kendi komponentiniz](komponentler.md#2-kendi-komponentinizi-yazmak) |
| ✅ Çalışıyor | Bütün bir robot: [`tamr`](../src/tamr). Kart kodu Gazebo'da ROS 2 ile, gerçek ESP32-S3'te ise kartın taklit ettiği tekerleklerle denendi |
| 🟡 Yarım | Küçük örnek Uno ve ESP32-S3 için derlendi; hazır komponentlerin hiçbiri gerçek motor ya da çiple karşılaştırılmadı |
| ❌ Yok | `Serial1` ve CAN; step motor yazılabilir ama hazır örneği yok |

[arsiv/rapor.md](arsiv/rapor.md) Arduino'ya geçmeden önce yazıldı. Ölçümleri `hal.hpp`'li sürümündür; "var olan kod olduğu gibi
çalışmaz" gibi eleştirilerinin bir bölümü bugünkü yolla karşılandı.
