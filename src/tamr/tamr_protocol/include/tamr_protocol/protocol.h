/// @file protocol.h
/// @brief tamr'ın MCU'su ile bilgisayarı arasındaki seri port protokolü. İki taraf da bu
///        dosyayı derler.
///
/// Hat: 115200 baud, 8N1. Çerçeve:
///
///     0xA5 | tür (1) | uzunluk (1) | yük (0..48) | CRC16 (2, küçük bayt önce)
///
/// CRC-16/CCITT-FALSE'tur; tür, uzunluk ve yük üzerinden hesaplanır. Yük, aşağıdaki yapıların
/// bellekteki hâlidir: iki taraf da little-endian ve IEEE 754 float kullanmalıdır (ARM
/// Cortex-M, ESP32, x86, arm64 öyledir).
///
/// | Tür  | İleti            | Yön              | Sıklık                      |
/// |------|------------------|------------------|-----------------------------|
/// | 0x01 | velocity_message | bilgisayar → MCU | cmd_vel geldikçe            |
/// | 0x10 | state_message    | MCU → bilgisayar | 50 Hz                       |
/// | 0x11 | status_message   | MCU → bilgisayar | 5 Hz                        |
///
/// MCU ham ölçüm yollar, konum hesaplamaz: odometri bilgisayarda hesaplanır (tamr_base).

#ifndef TAMR_PROTOCOL_PROTOCOL_H
#define TAMR_PROTOCOL_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/// İletilerden biri değişince artırılır; MCU status_message içinde bildirir.
#define PROTOCOL_VERSION 2u

enum {
    MESSAGE_VELOCITY = 0x01,
    MESSAGE_STATE = 0x10,
    MESSAGE_STATUS = 0x11,
};

typedef struct {
    float linear;   ///< m/s
    float angular;  ///< rad/s, sola pozitif
} velocity_message_t;

/// Tekerlek dizilerinin sırası: sol, sağ. IMU eksenleri: x ileri, y sol, z yukarı.
typedef struct {
    uint32_t time_us;           ///< MCU'nun açılışından beri; 71 dakikada bir başa sarar
    int32_t ticks[2];           ///< Enkoderlerin toplam tiki; int32 sınırında başa sarar
    float wheel_speed[2];       ///< rad/s
    float angular_velocity[3];  ///< rad/s
    float acceleration[3];      ///< m/s², yerçekimi dahil
} state_message_t;

/// status_message_t.flags
enum {
    STATUS_ESTOP = 1 << 0,            ///< Acil durdurma butonu basılı, motorlar durduruldu
    STATUS_COMMAND_TIMEOUT = 1 << 1,  ///< Bir süredir hız komutu gelmiyor, robot duruyor
    STATUS_IMU_MISSING = 1 << 2,      ///< IMU okunamıyor, state_message'daki ölçümleri sıfırdır
};

typedef struct {
    uint8_t protocol_version;  ///< PROTOCOL_VERSION
    uint8_t flags;
    uint16_t bad_frames;  ///< MCU'nun aldığı bozuk çerçeveler; başa sarar
} status_message_t;

#define FRAME_MAX_PAYLOAD 48u
#define FRAME_OVERHEAD 5u
#define FRAME_MAX_SIZE (FRAME_MAX_PAYLOAD + FRAME_OVERHEAD)

/// Çerçeveyi `frame` içine (en az size + FRAME_OVERHEAD bayt) yazar, boyunu döndürür.
/// Yük FRAME_MAX_PAYLOAD'dan uzunsa 0.
size_t frame_encode(uint8_t type, const void* payload, uint8_t size, uint8_t* frame);

/// Bayt bayt çözücü. Sıfırlanmış (= {0}) başlar.
typedef struct {
    uint8_t buffer[FRAME_MAX_SIZE];
    size_t count;
    uint16_t bad_frames;  ///< Atılan bozuk çerçeveler; başa sarar
} frame_parser_t;

/// Bir baytı işler. Sağlam bir çerçeve tamamlandıysa true döner; ileti, sonraki çağrıya
/// kadar frame_read ile okunabilir. Bozuk çerçeveler atılır ve sayılır.
bool frame_push(frame_parser_t* parser, uint8_t byte);

/// Tamamlanan çerçeve bu tür ve boydaysa yükünü kopyalar ve true döner.
bool frame_read(const frame_parser_t* parser, uint8_t type, void* payload, uint8_t size);

#ifdef __cplusplus
}
#endif

#endif  // TAMR_PROTOCOL_PROTOCOL_H
