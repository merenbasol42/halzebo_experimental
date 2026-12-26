# Tasarım kararları

Halzebo'nun ilk çalışan diliminde verilen kararlar ve nedenleri. Hepsi deneme amaçlıdır;
beğenilmeyen değiştirilebilir, son sütun değiştirmenin neye dokunduğunu söyler.

```
 ROS 2                 seri port              Gazebo süreci
┌─────────────┐   ┌──────────────────┐   ┌─────────────────────────────────────┐
│ edge_bridge │◄─►│ /tmp/kasva-mcu-* │◄─►│ halzebo-system ──hal.h── app.c       │
│ cmd_vel,odom│   │ (sanal terminal) │   │   │ motor modeli, enkoder  (MCU kodu)│
└─────────────┘   └──────────────────┘   │   └─► eklemler                       │
                                         └─────────────────────────────────────┘
```

| Karar | Neden | Değiştirilirse |
|---|---|---|
| **HAL, beş işlevlik sade C başlığıdır** (`hal.h`): motor, enkoder, saat, seri okuma, seri yazma. | Her MCU araç zinciri derleyebilir. Yalnızca sürüşün gerektirdiği var; lift ve IMU gelince büyüyecek. | Bütün uygulamalar |
| **Uygulama `app_init` ve `app_step` sunar, `main` yazmaz.** | Gazebo adımı bekletilemez. Sabit aralıkla çağrılan bir işlev hem zamanlayıcı kesmesine hem fizik adımına oturur. Bedeli: içinde `while(1)` ya da `delay()` olan kod olduğu gibi çalışmaz. | Uygulama ve eklenti; bloklayan kod için ayrı iş parçacığı gerekir |
| **Uygulama ayrı bir `.so`'dur, eklenti onu `dlopen` ile yükler.** | Eklenti robotu bilmeden derlenir. MCU kodu değişince Gazebo eklentisi derlenmez. gdb, Gazebo sürecinde doğrudan `app.c`'de durur. Bedeli: MCU kodu çökerse Gazebo da çöker, ve aynı uygulama iki robotta birden çalışamaz (genel değişkenler paylaşılırdı; eklenti bunu hatayla reddeder). | `App.cc` |
| **HAL'in simülasyon karşılığı uygulamanın içine derlenir** (`halzebo_add_app`). | HAL'de olmayan bir işlev çağrılırsa hata çalışırken değil derlerken çıkar. | `cmake/` |
| **Uygulama fizik ile aynı iş parçacığında, simülasyon saatiyle çalışır.** | Sonuç bilgisayarın hızına bağlı kalmaz; duraklatınca MCU da durur. `period_us` fizik adımının tam katı değilse eklenti çalışmayı reddeder, yoksa aralıklar düzensiz olurdu. | `System.cc` |
| **Edge bağlantısı sanal seri porttur** (pseudo-terminal), Gazebo ya da ROS konusu değil. | Edge kodu da değişmeden gerçek robota geçer: yalnızca `port` parametresi `/dev/ttyACM0` olur. Çerçeveleme ve bozuk bayt hataları simülasyonda da görülür. Hat hızı ve gecikme henüz taklit edilmiyor. | `SerialPort.cc`, `edge_bridge.cpp` |
| **Motor, doğrusal hız-tork eğrisi ve tork sınırıdır.** | Üç sayı motor veri sayfasında bulunur ve en önemli iki sınırı verir: hızlandıkça düşen tork ve sürücünün akım sınırı. Sürtünme, ölü bölge, pil gerilimi düşüşü yok. | `Motor.hh` |
| **Yapılandırma YAML dosyasıdır, SDF yalnızca yolunu taşır.** | Robot modeline dokunmadan değişir, hata iletisi satır numarası verir. Bilinmeyen alan hatadır: yazım yanlışı sessizce varsayılana düşmez. | `Config.cc` |
| **Yapılandırma hatasında Gazebo açık kalır, robot sürülmez.** | Eldeki eklemleri sayan ileti terminalde kalır. | `System::Configure` |

## Kasva tarafı

| Karar | Neden |
|---|---|
| **Kasva'nın dosyaları kopyalanmaz**, bu çalışma alanı `kasva_ws`'nin üstüne kurulur. | Robot tek yerde yaşar. |
| **DiffDrive, `kasva_urdf.py` içinde URDF'ten çıkarılır.** Eklenti beklenen sayıda değilse açılış hatayla durur. | `kasva_ws`'ye dokunmadan çözer. Bedeli: `gazebo.launch.py`, Kasva'nınkindeki düğümleri yineler ve `kasva_bringup` (Nav2, görevler) Halzebo ile açılamaz. Öbür yol, Kasva'nın URDF'ine ve launch dosyasına sürüş eklentisini seçen bir argüman eklemektir. |
| **Protokol tek dosyadır** (`firmware/protocol.h`), MCU ve `edge_bridge` aynısını derler. | İki tarafın ayrışması olanaksız olur. |
| **MCU kodu 0.6 saniye komut almazsa durur.** | Bağlantı koparsa robot gitmeyi sürdürmemeli. DiffDrive'da bu yoktur, son komutla sonsuza dek gider. |
| **Motor ve enkoder değerleri varsayımdır.** | Kasva'nın gerçek motoru bu projede bilinmiyor. |

## Tekrarlanabilirlik

`test_kasva.py`, Gazebo'yu adım adım ilerletir ve komutları hep aynı simülasyon anında yollar:
iki çalıştırma bit düzeyinde aynıdır. `ros2 launch` ile açılan simülasyonda ise komutun MCU'ya
hangi adımda ulaştığı ROS'un ve işletim sisteminin zamanlamasına bağlıdır; sonuçlar çok yakın
çıkar ama aynı olması garanti değildir.

## Sıradaki adımlar

1. Gerçek motor, sürücü ve enkoder değerlerini `halzebo.yaml` ve `robot.h` içine yazmak.
2. Yük altında denemek: ileri besleme yüksüz robota göredir, raf taşırken ölçülmedi.
3. `hal.h`'yi gerçek bir kartta karşılamak: "aynı kod, iki ortam"ın asıl kanıtı.
4. Lift'i ve sınır anahtarlarını HAL'e eklemek, ardından IMU.
5. Seri hattın hızını, gecikmesini ve bayt kaybını taklit etmek; MCU saatini ROS saatiyle eşlemek
   (`odom` şimdi iletinin geldiği anın damgasını taşıyor).
