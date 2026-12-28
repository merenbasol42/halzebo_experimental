# tamr: tasarım kararları

Halzebo'nun kendi kararları [docs/tasarim.md](../../docs/tasarim.md)'dedir.

## Robot

| Karar | Neden |
|---|---|
| **Robot bu depodadır**, başka bir robotun reposuna bağlı değildir. | Halzebo'yu denemek için ikinci bir çalışma alanı gerekmez; başka bir robottaki değişiklik testleri bozamaz. |
| **Gerçek bir AMR'deki gibi paketlere bölünmüştür**; simülasyon (`tamr_gazebo`) en üsttedir, hiçbir paket ona bağlı değildir. | Gerçek robotun bilgisayarına Gazebo ve MCU kodu kurulmaz, `robot.launch.py` orada da aynıdır. |
| **Odometriyi MCU değil bilgisayar hesaplar.** MCU ham tik, tekerlek hızı ve IMU yollar; `base_driver` bunları yayınlar, `odometry` onlara abone olur. | Tekerlek ölçüsü ya da birleştirme yöntemi değişince MCU'ya yeniden yazılım atılmaz; ham veri bag'e kaydedilip odometri sonradan yeniden hesaplanabilir. |
| **Gazebo'nun DiffDrive, OdometryPublisher ve JointStatePublisher eklentileri yoktur.** | Simülasyon, robotun bilemeyeceği bir şeyi (kusursuz konum) yazılıma sızdırmasın. |
| **Yol tekerleklerden, dönüş jiroskoptan gelir**; jiroskobun sıfır kayması robot dururken öğrenilir. `use_imu: false` yalnızca tekerlekleri kullanır. | Dönerken tekerlek kayar ve tekerlek aralığı tam bilinmez. `robot_localization` (EKF) aynı konulara takılabilir; bu iki sensör için gerekmedi. |
| **Damgalar MCU'nun saatinden gelir**, ROS saatiyle farkı yavaşça süzülür (`mcu_state.hpp`). | İletinin geldiği an, seri hattın ve işletim sisteminin gecikme oynamalarını taşır; SLAM taramayı yanlış konuma yerleştirirdi. |
| **Protokol ayrı bir pakettir, sürüm numarası taşır.** Sürücü başka sürüm konuşan MCU'ya komut yollamaz. | MCU ve bilgisayar aynı dosyayı derler; biri güncellenip öbürü unutulursa sessizce yanlış anlamak yerine hata verir. |
| **IMU okunamazsa kart bunu bir durum bitiyle bildirir**, `base_driver` da `imu/data_raw`'ı yayınlamaz. | Sıfır ölçüm yayınlansaydı odometri robotu dönmüyor sanır, sessizce yanılırdı. |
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
| **Kartın donanımını kendi Arduino çekirdeği sürer**, Halzebo'nun ESP32 kodu yoktur. Çekirdekte olmayan üç şey sketch'tedir: PCNT sayacı (`encoder.cpp`), 20 kHz PWM ve takılma koruması (`setup()`). | Aynı sketch Gazebo'da ve kartta derlenir. Bedeli: bu satırlar `#ifdef ARDUINO_ARCH_ESP32` içindedir ve simülasyonda denenmez, `bench` ile gerçek kartta denenir. |
| **Enkoderi kartta donanım sayacı, simülasyonda kesmeler sayar.** | En yüksek hızda saniyede 190 bin kenar gelir; her birini kesmeyle saymak koda süre bırakmaz. Simülasyondaki kesmeler yine A/B pinlerinden beslenir, ters takılan uç görülür. |
| **Pin numaraları kartta ve model dosyasında aynıdır** (`robot.h`, `gazebo.xacro`). | Arada mantıksal numara kalmaz. Kablolama iki yerde yazılıdır; ayrışırsa `test_simulation.py` başarısız olur. |
| **Karta PlatformIO yükler**, aynı klasörü colcon Gazebo için derler. | ROS çalışma alanı ESP araçlarını istemez. Protokol kopyalanmaz: `library.json` onu PlatformIO kitaplığı da yapar. |
| **Seri port kartın dahili USB'sidir**, günlük iletileri UART0'a gider. | Ek çevirici gerekmez, protokolün arasına yazı karışmaz. Gerçek hız 115200 baud ile sınırlı değildir. |
| **`loop()` bir saniye takılırsa kart yeniden başlar.** | LEDC son PWM değerini sürdürürdü; takılan yazılım motoru döndürmeye devam etmemeli. |
| **Enkoder farkları her okumada toplanır**, donanım sayacının taşma kesmesi kullanılmaz. | PCNT 16 bittir. Kesme ile okuma arasındaki yarış ortadan kalkar; bedeli en az 100 ms'de bir okumaktır, uygulama 10 ms'de okur. |
| **Acil durdurma butonu normalde kapalıdır**, pin dahili dirençle yükselir. | Kopan kablo da robotu durdurur. |
| **`bench` programı motoru karttaki bir kesmeyle taklit eder**, sinyaller gerçek pinlerden geçer. | LEDC, PCNT, USB ve zamanlama, motor ve kablo olmadan denenir. Motorun elektriği, gürültü ve gerçek yük denenmez. |

## Tekrarlanabilirlik

`test_simulation.py`, Gazebo'yu adım adım ilerletir ve komutları hep aynı simülasyon anında yollar:
iki çalıştırma bit düzeyinde aynıdır. `ros2 launch` ile açılan simülasyonda ise komutun MCU'ya
hangi adımda ulaştığı ROS'un ve işletim sisteminin zamanlamasına bağlıdır; sonuçlar çok yakın
çıkar ama aynı olması garanti değildir.
