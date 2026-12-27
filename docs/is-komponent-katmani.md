# İş: komponentleri kullanıcının yazabileceği hâle getirmek

Bu yazı, işi devralan agent içindir. 27 Aralık 2026'da kullanıcıyla yapılan tasarım konuşmasının sonucudur; o konuşmayı
görmeden başlayabilmen için yazıldı.

> **Durum:** [İlk adım](#ilk-adım-şimdi-yapılacak-iş) bitti: `board.hpp`, `component.hpp` ve
> [`halzebo_example_l298n`](../src/halzebo_example_l298n). Kararları [`tasarim.md`](tasarim.md)'de, anlatımı
> [`nasil-calisir.md`](nasil-calisir.md)'nin 5. bölümündedir. [Sonraki adımların](#sonraki-adımlar) 1. ve 3. maddesi de
> bitti: hazır komponentler [`halzebo_components`](../src/halzebo_components)'te, `halzebo_example` ve `halzebo_example_imu`
> SDF'e geçti. 2. madde (I2C) kullanıcının onayını bekliyor. Aşağısı işin yapılmadan önceki tarifidir.
>
> **Sonradan değişen karar:** kablolama artık C++ dosyasında değil, model dosyasındaki `<component type="...">`
> elemanındadır; komponent alanlarını `configure()` içinde kendisi okur. Aşağıda C++ kablolama yazan yerler (3. sonraki
> adım dahil) böyle okunmalı.

## Ne isteniyor?

Bugün pinle çalışan komponentler (motor, enkoder, anahtar, LED) Halzebo eklentisinin içine gömülü. L298N gibi yeni bir
sürücü için Halzebo'yu değiştirmek gerekiyor. İstenen: **kullanıcı istediği komponenti kendi projesinde, Halzebo'ya
dokunmadan yazabilsin.** Halzebo ona hazır komponent listesi değil, komponent yazma aracı versin.

Üç katman olacak:

| Katman | İşi | Kim sağlar? |
|---|---|---|
| Sanal kart, `halzebo::board` | Arduino işlevlerini karşılar, pinlerin durumunu tutar: "pin 9'da 0,47 PWM var" | Halzebo |
| Komponent, `halzebo::Component` | Pine bakar, simülasyona ne yapacağına karar verir; sensörse tersi | Kullanıcı |
| Simülasyon, `gz::sim` | Ekleme tork verir, hızını ve açısını söyler | Gazebo'nun kendi API'si |

`board` Gazebo'yu bilmez, `gz::sim` pinleri bilmez. İkisini yalnızca komponent birleştirir.

## Kararlar

**Kullanıcının söyledikleri:**

- Halzebo'nun hazır komponentleri ile kullanıcınınkiler arasında ayrıcalık olmayacak: aynı araçla, aynı biçimde yazılacaklar.
  Çoğu kullanıcının isteyeceği komponentleri biz yazıp örnek olarak koyacağız.
- Komponent, pinin durumunu okumanın yanında pin değişince haber de alabilecek.
- Komponent, Gazebo ne sunuyorsa yapabilecek; yalnızca torkla sınırlı değil.
- Kart ile simülasyon ayrı kütüphaneler gibi görünecek. İkisi de `halzebo::` altında karışık durmayacak.
- Gazebo tarafını doğrudan `gz::sim`'e bırakma fikri de kullanıcınındır. Bu yüzden bir `halzebo::sim` katmanı **yazma**.
- Terimler: ESP32 ve AVR "kart", motor ve sensör "komponent". "Donanım soyutlama" sözü kullanıcının kafasını karıştırıyor.

- Kablolama YAML'da değil, projenin bir C++ dosyasında yapılacak. Neden: `halzebo.yaml`'daki `motors:` ve `encoders:`
  yalnızca Halzebo'nun komponentlerini tanıyor, bu da bir ayrıcalık. I2C komponentleri zaten böyle takılıyor. Bedeli, pin
  değişince yeniden derlemek. Kullanıcı bunu açıkça onayladı.

**Önerilen, kullanıcının ayrıca yorum yapmadığı:**

- Tekrar eden `gz::sim` satırları için baştan yardımcı yazılmayacak. Birkaç hazır komponentte aynı satırlar yinelenirse
  Gazebo'nun kendi tiplerini kullanan küçük işlevler eklenebilir.

## İlk adım: şimdi yapılacak iş

1. `board` kütüphanesi: pinin seviyesi, PWM oranı, değişince haber alma, pine yazma.
2. `Component` taban sınıfı: açılışta bir kez `configure`, sonra **her fizik adımında** `update`.
3. Örnek bir L298N komponenti. Kablolaması C++ dosyasında, kendi modeli ve Arduino koduyla Gazebo'da çalışacak.
4. Testleri ve kullanıcıya dönük kısa anlatımı.

Bu adımda **değişmeyecekler:** mevcut YAML yolu, `halzebo_example`, `halzebo_example_imu`, I2C komponentleri ve `tamr`.
Hepsi aynen çalışmalı ve mevcut testler geçmeli.

Hedeflenen kullanım. Bu bir taslaktır, derlenmedi; adlar ve imzalar gerekirse değişebilir:

```cpp
class L298n : public halzebo::Component {
public:
    L298n(int ena, int in1, int in2, std::string joint);

    void configure(gz::sim::EntityComponentManager& ecm, const gz::sim::Model& model) override
    {
        joint_ = gz::sim::Joint(model.JointByName(ecm, joint_name_));
        if (!joint_.Valid(ecm)) {
            throw std::runtime_error("'" + joint_name_ + "' eklemi yok");
        }
        joint_.EnableVelocityCheck(ecm);
    }

    void update(gz::sim::EntityComponentManager& ecm) override
    {
        const auto v = joint_.Velocity(ecm);
        const double speed = v && !v->empty() ? (*v)[0] : 0.0;   // ilk adımda boş gelebilir
        const double duty = (in1_.duty() - in2_.duty()) * ena_.duty();
        joint_.SetForce(ecm, {2.0 * (duty - speed / 6.0)});
    }

private:
    halzebo::board::Pin ena_, in1_, in2_;
    std::string joint_name_;
    gz::sim::Joint joint_;
};

static L298n motor{5, 7, 6, "arm_joint"};   // kablolama
```

Tek bir `board::Pin` tipi önerildi; `InputPin` ve `OutputPin` ayrımı yok, çünkü kartın çıkışı komponentin girişidir ve
"input" kelimesi kafa karıştırır. `digitalWrite(HIGH)` yapılmış pinin oranı 1'dir.

## Bugünkü kodda bilmen gerekenler

- **Akış:** [`System.cc`](../src/halzebo/src/System.cc) `PreUpdate` içinde her `period_us`'de bir sensörleri okur, kodu
  sürdürür (`app_->step()`), çıkışları gösterir. Motor torkunu ise her fizik adımında hesaplar.
- **Pin durumu bugün iki yerdedir:** eklentide `pwm_` ve `outputs_`,
  [`core.cpp`](../src/halzebo_arduino/core/core.cpp) içinde `levels`. Komponentler sketch'le aynı `.so`'da derlendiği için
  `core.cpp` tarafı onlara daha yakındır.
- **Tanınmayan pin uyarı verir.** YAML'da olmayan pine yazan kod için eklenti "listesine ekleyin" der. Bir komponentin
  kullandığı pin bağlı sayılmalı, yoksa her L298N pini boşuna uyarır. Hiçbir yere bağlı olmayan pinin uyarısı kalmalı.
- **Eklenti ile `.so` arasındaki sözleşme** [`host.h`](../src/halzebo/include/halzebo/host.h)'dedir. Bugünkü `update`
  yalnızca `period_us`'de bir çağrılır, her fizik adımı için yeni bir çağrı gerekir. Yapı değişirse `HALZEBO_BIND`
  sayısını artır; `HALZEBO_APP` ([`gazebo_hal.hpp`](../src/halzebo/include/halzebo/gazebo_hal.hpp), `tamr` kullanır) ve
  testlerdeki [`fake_plugin.hpp`](../src/halzebo_arduino/test/fake_plugin.hpp) da aynı tabloyu doldurur.
- **Örnek alınacak kalıp I2C'dir:** [`i2c_device.hpp`](../src/halzebo_arduino/core/halzebo/i2c_device.hpp) ve
  [`i2c_bus.hpp`](../src/halzebo_arduino/core/halzebo/i2c_bus.hpp). Komponent genel nesnedir, kendini açılışta kaydeder;
  hatalı kayıt sonradan, anlaşılır bir iletiyle bildirilir. Gazebo'ya bağımlı kısım ayrı dosyadadır.
- **Derleme:** komponent dosyaları `halzebo_add_sketch(... DEVICES dosya.cpp)` ile yalnızca simülasyonda derlenir.

## Dikkat edilecek yerler

- **Tork her fizik adımında yeniden verilmeli.** I2C motoru `update()` içinden sürerek denedim: `period_us` 1000 iken kol
  hedefe 0,996 radyanla vardı. 10000 iken, fizik adımı 1 ms'de kalınca, hedefi 0,39 radyan aştı. Yeni araç bu hatayı
  olanaksız kılmalı; bunu `period_us: 10000` ile sına.
- **Bir adımda birçok pin değişikliği olabilir.** Step motorun STEP darbeleri 1 ms'den kısadır; yalnızca son duruma bakan
  komponent onları kaçırır. Haber verme her değişikliği, sırasıyla ve mikrosaniye zamanıyla iletmeli. Kod çalışırken
  `ecm` elde değildir, yani haber alan işlev Gazebo'ya dokunamaz; biriktirip `update`'te kullanır.
- **Komponent pine yazınca kesme doğru anda gelmeli.** Enkoder bir adımda birkaç kenar üretir ve kesme işlevi A ile B'yi o
  kenarın anındaki hâliyle okumalıdır. Bugün bunu `core.cpp`'deki `deliver_interrupts` tek tek sayarak yapıyor.
  Komponentin yazdıkları da sıraya konup birer birer verilmeli, `noInterrupts()` sırasında kaybolmamalı.
- **Aynı pin iki yere bağlanamaz:** hem YAML'da hem komponentte olan pin, ya da iki komponentin yazdığı pin açılışta
  hatadır. İki komponentin aynı pini okuması sorun değildir.
- **L298N'in serbest bırakma ve fren davranışını veri sayfasından doğrula.** Yukarıdaki formül `duty` 0 iken motoru
  frenler. ENA düşükken L298N motoru serbest bırakır, yani o durumda tork 0 olmalıdır; taslak bunu ayırmıyor.
- **`update`'in koddan önce mi sonra mı çalışacağı açık bir karardır.** Sensör için önce, motor için sonra çalışması daha
  doğrudur. Tek bir sıra seçilirse ötekinde bir adım gecikme olur; I2C motorda bu gecikme sorun çıkarmadı.

## Sonraki adımlar

İlk adım bitince kullanıcıya göster, bunlara kendiliğinden geçme:

1. Hazır motor, enkoder, anahtar ve LED'i aynı araçla ayrı bir pakete taşımak; Halzebo'nun içini kullanmamalılar.
2. I2C komponentlerini de `Component` ve `board` altına almak.
3. Örnekleri C++ kablolamaya geçirmek. Eski YAML listeleri ancak `tamr` da Arduino'ya taşınınca silinebilir.

`analogRead`, `Servo` ve SPI bu işin parçası değildir. Onlar komponent değil kart özelliğidir, sanal karta ayrıca eklenmeleri gerekir.

## Nasıl denenir?

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash
colcon test && colcon test-result --verbose
```

Yeni örneğin testi için [`test_arm.py`](../src/halzebo_example/test/test_arm.py) kalıptır: Gazebo'yu penceresiz, adım adım
çalıştırır. Kullanıcının elinde yalnızca bir ESP32-S3 kartı var; motor, sürücü, enkoder ve IMU yok. L298N örneği kart için
derlenebilir ama gerçek motorla denenemez, belgede de öyle yazılmalı.

İşin bittiği yer:

- L298N ile sürülen eklem Gazebo'da iki yöne de dönüyor, hedefe gidiyor; otomatik testi var.
- L298N komponenti `src/halzebo` ve `src/halzebo_arduino` içinde özel bir satır istemiyor.
- Bir adım içindeki kısa darbelerin hepsi komponente ulaşıyor; bunun testi var.
- `period_us: 10000` ile de motor her fizik adımında sürülüyor.
- Eski testlerin tamamı geçiyor.

## Reponun durumu

- Bugünkü yapıyı kavramak için önce [`nasil-calisir.md`](nasil-calisir.md)'nin 1, 2, 5 ve 6. bölümlerini oku; çalışan I2C
  motorun tam kodu 6. bölümdedir.
- Yeni araç bitince o belgenin 5. ve 6. bölümleri ile [`tasarim.md`](tasarim.md) güncellenmeli.
- Commit ve GitHub kuralları [`CLAUDE.md`](../CLAUDE.md)'dedir. Kullanıcı istemeden commit ya da push yapma.
- Belgeler, yorumlar ve hata iletileri Türkçedir, kod adları İngilizcedir. Kullanıcıya sade bir dille ve somut örnekle anlat.
