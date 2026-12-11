#ifndef MEASUREMENT_H
#define MEASUREMENT_H
#include <stdint.h>
/* Dallas/Maxim CRC-8: reflected polynomial 0x8C, initial value 0. */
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
