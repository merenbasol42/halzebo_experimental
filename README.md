# Halzebo Experimental

Bu repo, Halzebo'nun geliştirilmesi ve denenmesi için oluşturulmuş bir çalışma alanıdır. **Halzebo'nun kendi reposu değildir.** Buradaki kodlar deneme amaçlıdır.

## Çalışma alanı

Repo kökü doğrudan bir colcon çalışma alanıdır (ROS 2 Jazzy, Gazebo Harmonic).

| Paket | Görevi |
|---|---|
| `src/halzebo` | Halzebo'nun Gazebo eklentisi. Robottan habersizdir. |
| `src/amr_description` | Deneme robotu: diferansiyel sürüşlü, lidarlı bir AMR |
| `src/amr_simulate` | Gazebo dünyası, ROS köprüsü ve launch dosyası |

`amr_*` paketleri `halzebo`'yu kullanabilir, tersi olmaz. Halzebo olgunlaştığında kendi reposuna böyle taşınabilecek.

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash

ros2 launch amr_simulate sim.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # başka bir terminalde
```

| Launch argümanı | Varsayılan | Açıklama |
|---|---|---|
| `drive` | `gz` | Tekerlekleri kim sürüyor: `gz` (Gazebo'nun hazır DiffDrive eklentisi) veya `halzebo` |
| `world` | `room.sdf` | `src/amr_simulate/worlds` altındaki dünya dosyası |
| `headless` | `false` | `true` ise Gazebo arayüzü açılmaz |
| `rviz` | `true` | `false` ise RViz açılmaz |
| `nvidia` | `false` | `true` ise Gazebo ve RViz NVIDIA kartında çizilir (çift ekran kartlı bilgisayarlar için) |

> `drive:=halzebo` şimdilik yalnızca eklentiyi yükler. Eklenti henüz bir iskelet olduğu için robot hareket etmez, `odom` da yayınlanmaz.

## Halzebo nedir?

**MCU kodunuzu, robotunuz daha ortada yokken Gazebo'da test edin.**

Halzebo, mikrodenetleyici (MCU) yazılımını Gazebo simülasyonuna bağlamayı amaçlayan bir projedir. Adı HAL (donanım soyutlama katmanı) ve Gazebo kelimelerinin birleşiminden gelir.

> **Durum:** Proje tasarım aşamasındadır. Aşağıda anlatılanlar hedeflerdir, henüz kullanılabilir bir sürüm yoktur.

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