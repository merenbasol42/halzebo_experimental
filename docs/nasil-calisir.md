# Halzebo nasıl çalışıyor?

Bu belge şu soruyu yanıtlar: **kodum bir pine PWM veriyor, bu nasıl oluyor da Gazebo'daki motoru döndürüyor?**
Kurulum için [README](../README.md), kararların nedenleri için [tasarim.md](tasarim.md).

1. [Dört kavram](#1-dört-kavram)
2. [Bir PWM'in yolculuğu](#2-bir-pwmin-yolculuğu)
3. [Dönüş yolu: enkoder](#3-dönüş-yolu-enkoder)
4. [Zaman nasıl akar?](#4-zaman-nasıl-akar)
5. [Komponent eklemek](#5-komponent-eklemek)
6. [I2C ve SPI komponenti nasıl yazılır?](#6-i2c-ve-spi-komponenti-nasıl-yazılır)
7. [Baştan sona bir örnek: sınır anahtarı](#7-baştan-sona-bir-örnek-sınır-anahtarı)
8. [Aynı kod gerçek karta nasıl gidiyor?](#8-aynı-kod-gerçek-karta-nasıl-gidiyor)
9. [Bütün sistem, katman katman](#9-bütün-sistem-katman-katman)
10. [Yanlış yapınca ne olur?](#10-yanlış-yapınca-ne-olur)
11. [Simülasyonun göstermediği](#11-simülasyonun-göstermediği)
12. [Neden Arduino, bugün neredeyiz?](#12-neden-arduino-bugün-neredeyiz)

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

Örneğimiz tek motorlu kol: [`halzebo_example`](../src/halzebo_example). Kod şunu çağırıyor olsun:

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

**2. Halzebo'nun `analogWrite`'ı sayıyı orana çevirir** ([`core.cpp`](../src/halzebo_arduino/core/core.cpp)):

```cpp
void analogWrite(pin_size_t pin, int value)
{
    halzebo::board::set(pin, constrain(value, 0, 255) / 255.0);   // 172 / 255 = 0,675
}
```

Gerçek kartta 9 numaralı pin bu sırada saniyede yüzlerce kez açılıp kapanır. Simülasyonda bu dalga üretilmez, yalnızca
oranı taşınır; motor için önemli olan odur.

**3. Oran sanal kartın pin tablosuna yazılır** ([`board.cpp`](../src/halzebo_arduino/core/board.cpp)):

```cpp
duties[9] = 0.675;   // "9 numaralı pinde şu an 0,675 var"
```

Kodun işi burada biter, motora henüz bir şey olmadı. Gerçekte de böyledir: kart pini sürer, motoru tanımaz.

**4. Komponent modeli pinlere bakar.** Halzebo her fizik adımında, yani simülasyonun her milisaniyesinde, her
komponentin `update()` işlevini çağırır. Motorunki şudur ([`motor.cpp`](../src/halzebo_components/components/motor.cpp)):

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

## 5. Komponent eklemek

Yeni bir komponentin nereye yazılacağını, **karta nasıl bağlandığı** belirler:

```mermaid
flowchart TD
    Q{"Komponent karta
nasıl bağlanıyor?"}
    Q -->|"PWM ve yön pini"| M["Hazır
HalzeboMotor"]
    Q -->|"A ve B pinleri"| E["Hazır
HalzeboEncoder"]
    Q -->|"Tek giriş pini"| I["Hazır
HalzeboSwitch, HalzeboButton"]
    Q -->|"Analog pin"| A["Hazır
HalzeboPotentiometer"]
    Q -->|"Tek çıkış pini"| O["Hazır
HalzeboLed"]
    Q -->|"Başka biçimde pinlerle
L298N, step motor,
analog sensör..."| P["Sizin C++ sınıfınız
halzebo::Component"]
    Q -->|"I2C ya da SPI"| D["Sizin C++ sınıfınız
halzebo::Component"]
    Q -->|"CAN"| N["Henüz yok"]

    classDef hazir fill:#fff3bf,stroke:#e67700,color:#212529
    classDef cpp fill:#d0ebff,stroke:#1971c2,color:#212529
    classDef yok fill:#ffe3e3,stroke:#c92a2a,color:#212529
    class M,E,I,A,O hazir
    class D,P cpp
    class N yok
```

**Sık kullanılanlar hazırdır.** Siz yalnızca model dosyasına yazarsınız:

| `type` | Komponent | Alanları | Gazebo'da ne yapar? |
|---|---|---|---|
| `HalzeboMotor` | DC motor ve PWM/yön sürücüsü | `pwm`, `dir`, `joint`, `stall_torque`, `no_load_speed`, `max_torque` | Ekleme tork uygular |
| `HalzeboServo` | Hobi servosu | `pin`, `joint`, `min`, `max`, `stall_torque`, `no_load_speed` | Eklemi, darbenin eninin söylediği açıya götürür |
| `HalzeboEncoder` | A/B enkoder | `a`, `b`, `joint`, `ticks_per_rev` | Eklemin hareketini tike çevirir |
| `HalzeboSwitch` | Sınır anahtarı | `pin`, `joint`, `above` ya da `below` | Eklem eşiği geçince pini yükseltir |
| `HalzeboPotentiometer` | Ekleme bağlı potansiyometre | `pin`, `joint`, `min`, `max` | Eklemin konumunu analog gerilime çevirir |
| `HalzeboUltrasonic` | HC-SR04 mesafe sensörü | `trig`, `echo`, `link`, isteğe bağlı `pose` | Önündeki en yakın `<collision>`'a uzaklığı ölçer |
| `HalzeboButton` | Buton | `pin`, `topic` | Sizin Gazebo konusuna yolladığınız değeri pine verir |
| `HalzeboLed` | LED ya da röle | `pin`; `visual`, `topic` ya da ikisi | Pin yüksekken modeldeki parçayı parlatır, seviyesini konuda yayınlar |

```xml
<component type="HalzeboSwitch">
  <pin>4</pin>
  <joint>arm_joint</joint>
  <above>0.80</above>          <!-- kol 0,80 radyanı geçince pin 4 yükselir -->
</component>
<component type="HalzeboLed">
  <pin>13</pin>
  <visual>led</visual>         <!-- pin 13 yüksekken "led" görseli parlar -->
</component>
```

Bunların kaynağı [`halzebo_components`](../src/halzebo_components/components) paketindedir. `CMakeLists.txt`'te şu iki satır
onları sketch'inizle birlikte derler; hangisinin karta takılacağını yine model dosyası belirler:

```cmake
find_package(halzebo_components REQUIRED)
halzebo_add_sketch(${PROJECT_NAME} arm DEVICES ${HALZEBO_COMPONENTS})
```

**Öbürlerini siz yazarsınız.** Pinle bağlananlar hemen aşağıda, I2C ve SPI çipleri sonraki bölümdedir. Hazır olanların
ayrıcalığı yoktur, sizin kullanacağınız araçla yazılmışlardır. Birini biraz değiştirmek isterseniz dosyasını projenize
kopyalayıp sınıfın adını değiştirin.

**Henüz eklenemeyenler:** CAN ya da ikinci bir seri port kullananlar. Bunlar
kartın özellikleridir, önce sanal karta eklenmeleri gerekir.

### Kendi pin komponentiniz: L298N

L298N, hazır motordan farklıdır: bir PWM ve bir yön pini yerine üç pini vardır. Onu Halzebo'ya dokunmadan,
projenizde bir C++ sınıfı olarak yazarsınız. Sınıf iki yana bakar:

```mermaid
flowchart LR
    B["SANAL KART
halzebo::board
pin 5'te 0,675 PWM var"]
    L["KOMPONENT
sizin L298n sınıfınız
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

İş üç yere yazılır. **Sınıf**, bir Gazebo eklentisi gibi ayarlarını model dosyasından kendisi okur. Çalışan dosyanın
([`l298n.cpp`](../src/halzebo_example_l298n/gazebo/l298n.cpp)) kısaltılmış hâli:

```cpp
class L298n : public halzebo::Component {
public:
    // Açılışta bir kez: alanları oku, pinleri tak, eklemi bul
    void configure(const sdf::Element& sdf, const gz::sim::Model& model,
                   gz::sim::EntityComponentManager& ecm) override
    {
        ena_.connect(halzebo::required<int>(sdf, "ena"));
        in1_.connect(halzebo::required<int>(sdf, "in1"));
        in2_.connect(halzebo::required<int>(sdf, "in2"));
        stall_torque_ = halzebo::required<double>(sdf, "stall_torque");
        no_load_speed_ = halzebo::required<double>(sdf, "no_load_speed");

        const auto name = halzebo::required<std::string>(sdf, "joint");
        joint_ = gz::sim::Joint(model.JointByName(ecm, name));
        if (!joint_.Valid(ecm)) {
            throw std::runtime_error("modelde '" + name + "' eklemi yok");
        }
        joint_.EnableVelocityCheck(ecm);
    }

    // Her fizik adımında: pinlere bak, torku ver
    void update(gz::sim::EntityComponentManager& ecm) override
    {
        const auto velocity = joint_.Velocity(ecm);
        const double speed = velocity && !velocity->empty() ? (*velocity)[0] : 0.0;
        const double voltage = in1_.duty() - in2_.duty();
        const double torque = stall_torque_ * (voltage - speed / no_load_speed_);
        joint_.SetForce(ecm, {ena_.duty() * torque});
    }

private:
    halzebo::board::Pin ena_, in1_, in2_;
    // ...
};
HALZEBO_COMPONENT(L298n)   // model dosyasında type="L298n" yazılabilsin
```

**Kablolama**, model dosyasında Halzebo'nun `<plugin>`'inin içindedir
([`arm.sdf`](../src/halzebo_example_l298n/gazebo/arm.sdf)):

```xml
<plugin filename="halzebo-system" name="halzebo::System">
  <app>libhalzebo_example_l298n.so</app>   <!-- derlenmiş arm.ino -->
  <period_us>1000</period_us>
  <component type="L298n">
    <ena>7</ena>
    <in1>5</in1>
    <in2>6</in2>
    <joint>arm_joint</joint>
    <stall_torque>2.0</stall_torque>     <!-- Nm, dururken -->
    <no_load_speed>6.0</no_load_speed>   <!-- rad/s, yüksüz -->
  </component>
</plugin>
```

Halzebo her `<component>` için `type`'taki sınıftan bir nesne kurar ve elemanı `configure()`'a olduğu gibi verir. İkinci
motor, ikinci bir `<component>` demektir. Pin ya da motor değeri değişince yeniden derlemezsiniz, Gazebo'yu yeniden
açarsınız.

**Derleme**, `CMakeLists.txt`'te `DEVICES` iledir. Dosya yalnızca simülasyonda derlenir:

```cmake
halzebo_add_sketch(${PROJECT_NAME} arm DEVICES gazebo/l298n.cpp)
```

Hazır komponentleri de kullanıyorsanız ikisini yan yana yazın: `DEVICES ${HALZEBO_COMPONENTS} gazebo/l298n.cpp`.

Kod `analogWrite(5, 172)` dediğinde, kol dururken:

| Adım | Ne olur? |
|---|---|
| Sanal kart | Pin 5'in oranı 172 / 255 = 0,675 olur |
| `update()` pinleri okur | ENA 1, IN1 0,675, IN2 0 |
| `update()` torku hesaplar | 1 × 2,0 × (0,675 − 0 − 0 / 6) = 1,35 Nm |
| Gazebo | `arm_joint`'e 1,35 Nm uygular, kol hızlanır |

Formül L298'in veri sayfasındaki davranışı verir: ENA düşükken tork 0'dır, motor **serbest** kalır; ENA yüksek, IN1 ile
IN2 aynıyken motor **frenler**. Bu yüzden örnek kod PWM'i ENA'ya değil IN uçlarına verir.

```bash
gz sim -r src/halzebo_example_l298n/gazebo/arm.sdf
```

Aynı kod Uno ve ESP32-S3 için derlendi, ama gerçek L298N ve motorla hiç denenmedi.

### Komponenti başka projelerle paylaşmak

`gazebo/l298n.cpp` yalnızca kendi projesinde kullanılır. Başka projeler de kullanacaksa onu ayrı bir pakete koyarsınız.
Komponent başka bir kitaplık istiyorsa paket onu da taşır:

```mermaid
flowchart LR
    L["angles
açı hesabı kitaplığı"]
    P["KOMPONENT PAKETİ
as5600.cpp + angles"]
    R["KULLANAN PROJE
arm.ino + arm.sdf"]
    L --> P -->|"DEVICES my_components::components"| R

    classDef kod fill:#fff3bf,stroke:#e67700,color:#212529
    classDef sim fill:#d0ebff,stroke:#1971c2,color:#212529
    classDef gz fill:#e9ecef,stroke:#495057,color:#212529
    class R kod
    class P sim
    class L gz
```

`my_components::components` bir CMake **hedefidir**: kaynak dosyalarını ve onların kitaplıklarını tek ad altında toplar.
Pakette bir kez yazılır ([`components.cmake`](../src/halzebo_example_component/cmake/components.cmake)), kullanan proje
yalnızca adını söyler. Kopyalama adımları: [README](../README.md#komponentinizi-paylaşmak).

### Ayarları okumak

- **Zorunlu alan için `halzebo::required<int>(sdf, "ena")`.** Alan yoksa ya da okunamıyorsa hata verir. Gazebo'nun kendi
  `sdf.Get<int>("ena")` işlevi ise sessizce 0 döndürür ve sürücünüz pin 0'a takılırdı.
- **Sıfırdan büyük olması gereken sayı için `halzebo::required_positive(sdf, "stall_torque")`**, `<joint>`'te adı yazılı
  eklem için `halzebo::required_joint(sdf, model, ecm)`. Eklem yoksa ileti, modeldekileri sayar.
- **İsteğe bağlı alan için `sdf.Get<double>("max_torque", 1.5).first`.** Alan yazılmamışsa 1,5 olur. Hangi alanların
  olduğunu yalnızca sınıfınız bildiği için, isteğe bağlı bir alanın adını yanlış yazarsanız Halzebo uyaramaz.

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
kullanırsa kesme de tam o anda gelir. Bütünü [`ultrasonic.cpp`](../src/halzebo_components/components/ultrasonic.cpp)'dedir;
uzaklığı Gazebo'nun fizik motoru, sensörden çıkan ışınlarla ölçer.

`Servo` ve `tone` ters yöndedir: darbeyi kart üretir, komponent `on_change` ile ölçer
([`servo.cpp`](../src/halzebo_components/components/servo.cpp)).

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

Çalışan bir komponent için [`potentiometer.cpp`](../src/halzebo_components/components/potentiometer.cpp)'ye bakın.

- **`A0`, model dosyasında `<pin>14</pin>`'dir**, `A7` 21'e kadar sırayla gider. Uno'da da böyledir. ESP32-S3'te `A0` 1
  numaralı pindir; bu yüzden kodda numara değil `A0` yazın.
- **ESP32 başka sayı okur.** Orada en büyük değer 1023 değil 4095'tir. 1023'e göre yazılmış kod simülasyonda doğru, ESP32'de
  dört kat yanlış çalışır. `setup()`'ta `analogReadResolution(10)` çağırırsanız ikisi de 1023'e kadar okur. Uno'da bu işlev
  yoktur, satırı `#ifndef __AVR__` ile ayırın.
- **Ölçüm kusursuzdur.** Gürültü, ESP32'nin uçlara yakın gerilimleri eğri ölçmesi gibi kusurlar simülasyonda yoktur. Gürültüyü denemek
  isterseniz onu komponentte kendiniz ekleyin.
- **Kodun PWM verdiği pini `analogRead` ile okumak** ortalamayı vermez, o anki seviyeyi verir: ya 0 ya en büyük değer.

## 6. I2C ve SPI komponenti nasıl yazılır?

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

### Sensör örneği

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

Gazebo'dan gerçekten ölçen örnek [`mpu6050.cpp`](../src/halzebo_example_imu/gazebo/mpu6050.cpp)'dir. Saniyede 90 derece
dönen tablada bir ölçümün yolu şöyledir:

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

### Motor örneği

Bu kez PWM pini yok. Motor sürücüsü I2C'de `0x30` adresinde duruyor ve `0x00` yazmacına yazılan hızı (−127 ile 127
arası) uyguluyor. Bu çipi örnek için uydurdum; gerçeğinde adresi ve yazmaçları veri sayfasından alırsınız.

**Komponent, `gazebo/i2c_motor.cpp`:**

```cpp
#include <algorithm>
#include <gz/sim/Joint.hh>
#include "halzebo/component.hpp"
#include "halzebo/i2c.hpp"

class I2cMotor : public halzebo::Component {
public:
    void configure(const sdf::Element& sdf, const gz::sim::Model& model,
                   gz::sim::EntityComponentManager& ecm) override
    {
        registers_.connect(halzebo::required<int>(sdf, "address"));
        registers_.set(0x00, 0);   // hız yazmacı var ve açılışta 0
        joint_ = halzebo::required_joint(sdf, model, ecm);
        joint_.EnableVelocityCheck(ecm);
    }

    void update(gz::sim::EntityComponentManager& ecm) override
    {
        // 1. Kodun yazdığı hızı yazmaçtan al: -1 ile 1 arası
        const double duty = static_cast<std::int8_t>(registers_.get(0x00)) / 127.0;

        // 2. Eklemin hızını Gazebo'dan oku
        const auto velocity = joint_.Velocity(ecm);
        const double speed = velocity && !velocity->empty() ? (*velocity)[0] : 0.0;

        // 3. Torku hesapla, Gazebo'ya ver
        const double torque = 2.0 * (duty - speed / 6.0);
        joint_.SetForce(ecm, {std::clamp(torque, -1.5, 1.5)});
    }

private:
    halzebo::board::I2cRegisters registers_;
    gz::sim::Joint joint_;
};
HALZEBO_COMPONENT(I2cMotor)
```

**Kod, `arm.ino` içindeki `drive`.** `#include <Wire.h>` ve `setup()` içinde `Wire.begin()` de gerekir:

```cpp
void drive(float duty) {
  Wire.beginTransmission(0x30);                             // bu adresteki çipe
  Wire.write(0x00);                                         // 0 numaralı yazmaca
  Wire.write((byte)(int8_t)(constrain(duty, -1, 1) * 127)); // bu hızı yaz
  Wire.endTransmission();
}
```

**`CMakeLists.txt`.** `DEVICES` ile verilen dosya yalnızca simülasyonda derlenir, gerçek karta gitmez:

```cmake
halzebo_add_sketch(${PROJECT_NAME} arm DEVICES ${HALZEBO_COMPONENTS} gazebo/i2c_motor.cpp)
```

**`arm.sdf`.** `HalzeboMotor`'un yerine bunu yazın; motor artık bir pinde değil. Enkoder ve LED kalır:

```xml
<component type="I2cMotor">
  <address>0x30</address>
  <joint>arm_joint</joint>
</component>
```

Bunu kol örneğinde çalıştırdığımda kol 1 radyanlık hedefte 0,996'ya gitti; PWM'li motorla 0,999'a gidiyordu.

### İki motor yan yana

[2. bölümdeki](#2-bir-pwmin-yolculuğu) altı adım burada da vardır, yalnızca yapan değişir:

| Adım | PWM motor | I2C motor |
|---|---|---|
| Kod ne der? | `analogWrite(9, 172)` | `Wire.write(...)` ile yazmaca 85 |
| Değer nerede bekler? | Pin tablosunda | Komponentin yazmacında |
| Eklemi kim söyler? | `arm.sdf`'teki `<component>` | O da |
| Torku kim hesaplar? | Hazır motor komponentinin `update()` işlevi | Sizin `update()` işleviniz |
| Gazebo'ya kim verir? | O da `SetForce(...)` ile | `joint.SetForce(...)` |

Motor formülünü kendiniz yazarsınız, çünkü hazır motor pinlere bağlıdır. Formülünü
[`motor.cpp`](../src/halzebo_components/components/motor.cpp)'den kopyalayabilirsiniz.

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
  Örneği [`mcp3008.cpp`](../src/halzebo_example_spi/gazebo/mcp3008.cpp)'dir: sekiz kanallı bir analog çevirici, kod ona üç
  bayt yollar ve üç bayt alır. Örnekteki kol, açısını enkoderden değil bu çevirideki potansiyometreden bilir.
- **Kesme ucu olan çipte** aynı sınıfa bir de `halzebo::board::Pin` koyun, ölçüm hazır olunca `write(...)` edin.
- Bu işlevler kod çalışırken çağrılır, içlerinde Gazebo'ya erişemezsiniz. Gazebo işini `update()`'e bırakın.

## 7. Baştan sona bir örnek: sınır anahtarı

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

## 8. Aynı kod gerçek karta nasıl gidiyor?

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
ya da AVR'nin işlemcisi taklit edilmez. [11. bölümdeki](#11-simülasyonun-göstermediği) sınırların çoğu buradan gelir.

## 9. Bütün sistem, katman katman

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

Halzebo üç pakettir: [`halzebo`](../src/halzebo) Gazebo eklentisini, [`halzebo_arduino`](../src/halzebo_arduino) sanal
kartı, yani Arduino işlevlerinin simülasyondaki karşılığını, pin tablosunu, I2C ve SPI hatlarını,
[`halzebo_components`](../src/halzebo_components) ise hazır komponentleri içerir.

## 10. Yanlış yapınca ne olur?

Kural şudur: **hiçbir şey çalışıyormuş gibi görünmez.** Aşağıdakiler örneği bilerek bozunca çıkan iletilerdir:

| Yaptığınız | Gördüğünüz |
|---|---|
| LED'i model dosyasında 13 yerine 12'ye takmak | `pin 13: kod kullanıyor, ama pine takılı bir komponent yok; model dosyasına <component> ekleyin.` |
| `<period_us>` yerine `<period>` yazmak | `<plugin> içinde bilinmeyen alan <period>. Olabilecekler: app, period_us, serial, component` |
| `stall_torque`'u yanlış yazmak | `HalzeboMotor: <stall_torque> eksik` |
| Modelde olmayan bir eklem yazmak | `HalzeboMotor: modelde 'kol' eklemi yok. Modeldeki eklemler: fix, arm_joint` |
| İki komponentin aynı pine yazması | `HalzeboButton: pin 2: iki komponent birden yazıyor` |
| `<component>`'te bir alanı unutmak ya da yanlış yazmak | `L298n: <ena> eksik` |
| `<ena>7x</ena>` yazmak | `L298n: <ena> okunamadı: '7x'` |
| `type`'ı yanlış yazmak | `'L298' adında bir komponent türü yok. Tanımlı olanlar: L298n` |
| Komponent paketinin `find_package` satırını unutmak | Derlenmez: `my_components::components yok; önce find_package(my_components REQUIRED) yazın` |
| `CMakeLists.txt`'te `${HALZEBO_COMPONENTS}`'i unutmak | `'HalzeboMotor' adında bir komponent türü yok. Tanımlı olanlar: yok` |
| I2C adresini yanlış yazmak | `I2C: 0x30 adresinde komponent yok (takılı olanlar: 0x31).` |
| SPI'da CS pinini LOW yapmayı unutmak | `SPI: seçili komponent yok, okunan her bayt 0xFF'tir. Kod önce CS pinini LOW yapmalı (takılı olanlar: CS pini 10).` |
| Komponentte tanımlanmamış bir yazmacı okumak | `I2C 0x68: kod 0x77 yazmacını okudu, ama komponentte bu yazmaç yok.` |
| Henüz karşılığı olmayan `analogReference` | Derlenmez: `arm.ino:39: undefined reference to 'analogReference'` |
| Komponentte `pin.write(0.3)` yazmak | Derlenmez; analog değer için `write_analog` vardır |

Pin, I2C ve SPI uyarılarında kod çalışmayı sürdürür. Model dosyasındaki `<plugin>` ve komponent hatalarında Gazebo açık kalır ama robot sürülmez; terminalde
`MCU uygulaması çalışmıyor` yazar.

## 11. Simülasyonun göstermediği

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

## 12. Neden Arduino, bugün neredeyiz?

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
| ✅ Çalışıyor | Motor, servo, enkoder, mesafe sensörü, buton, LED, `analogRead`, `pulseIn`, `tone`, `Serial`, I2C ve SPI hatları; hepsi Gazebo'da, otomatik testleriyle |
| ✅ Çalışıyor | Pinle bağlanan kendi komponentiniz ([5. bölüm](#5-komponent-eklemek)); örneği L298N, Gazebo'da otomatik testli |
| ✅ Çalışıyor | I2C ve SPI ile bağlanan kendi komponentiniz ([6. bölüm](#6-i2c-ve-spi-komponenti-nasıl-yazılır)); örnekleri MPU6050 ve MCP3008, Gazebo'da otomatik testli |
| ✅ Çalışıyor | Bütün bir robot: [`tamr`](../src/tamr). Kart kodu Gazebo'da ROS 2 ile, gerçek ESP32-S3'te ise kartın taklit ettiği tekerleklerle denendi |
| 🟡 Yarım | Örnekler Uno ve ESP32-S3 için derlendi, ama gerçek motor ya da sensörle hiç denenmedi |
| ❌ Yok | `Serial1` ve CAN; step motor yazılabilir ama hazır örneği yok |

[rapor.md](rapor.md) Arduino'ya geçmeden önce yazıldı. Ölçümleri `hal.hpp`'li sürümündür; "var olan kod olduğu gibi
çalışmaz" gibi eleştirilerinin bir bölümü bugünkü yolla karşılandı.
