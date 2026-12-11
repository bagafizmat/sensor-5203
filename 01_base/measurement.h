#ifndef MEASUREMENT_H
#define MEASUREMENT_H
#include <stdint.h>
/* CRC-8 Dallas/Maxim: полином в обратной записи — 0x8C, начальное значение — 0. */
static uint8_t crc8(const uint8_t *data, uint8_t length) {
    uint8_t crc = 0;
    while (length--) {
        uint8_t byte = *data++;
        for (uint8_t bit = 0; bit < 8; ++bit) {
            uint8_t mix = (crc ^ byte) & 1;
            crc >>= 1;
            if (mix) crc ^= 0x8C;
            byte >>= 1;
        }
    }
    return crc;
}
#endif
