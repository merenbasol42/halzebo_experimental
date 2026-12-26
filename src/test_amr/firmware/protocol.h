/// @file protocol.h
/// @brief MCU ile Edge arasındaki seri port iletileri. İki taraf da bu dosyayı derler.
///
/// Çerçeve: 0xA5 | tür | uzunluk | yük | CRC16 (tür, uzunluk ve yük üzerinden)
/// Yük, aşağıdaki yapıların bellekteki hâlidir: iki taraf da little-endian ve IEEE 754
/// float kullanmalıdır (ARM Cortex-M, ESP32, x86, arm64 öyledir).

#ifndef TEST_AMR_PROTOCOL_H
#define TEST_AMR_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    MESSAGE_VELOCITY = 1,  ///< Edge -> MCU
    MESSAGE_ODOMETRY = 2,  ///< MCU -> Edge
};

typedef struct {
    float linear;   ///< m/s
    float angular;  ///< rad/s, sola pozitif
} velocity_message_t;

typedef struct {
    uint32_t time_us;  ///< MCU saati
    float x;           ///< m, açılıştaki yere göre
    float y;
    float yaw;  ///< rad, -pi..pi
    float linear;
    float angular;
} odometry_message_t;

#define FRAME_MAX_PAYLOAD 32u
#define FRAME_OVERHEAD 5u
#define FRAME_MAX_SIZE (FRAME_MAX_PAYLOAD + FRAME_OVERHEAD)

/// Çerçeveyi `frame` içine (en az size + FRAME_OVERHEAD bayt) yazar, boyunu döndürür.
/// Yük FRAME_MAX_PAYLOAD'dan uzunsa 0.
size_t frame_encode(uint8_t type, const void* payload, uint8_t size, uint8_t* frame);

/// Bayt bayt çözücü. Sıfırlanmış (= {0}) başlar.
typedef struct {
    uint8_t buffer[FRAME_MAX_SIZE];
    size_t count;
} frame_parser_t;

/// Bir baytı işler. Sağlam bir çerçeve tamamlandıysa true döner; ileti, sonraki çağrıya
/// kadar frame_read ile okunabilir. Bozuk çerçeveler sessizce atılır.
bool frame_push(frame_parser_t* parser, uint8_t byte);

/// Tamamlanan çerçeve bu tür ve boydaysa yükünü kopyalar ve true döner.
bool frame_read(const frame_parser_t* parser, uint8_t type, void* payload, uint8_t size);

#ifdef __cplusplus
}
#endif

#endif  // TEST_AMR_PROTOCOL_H
