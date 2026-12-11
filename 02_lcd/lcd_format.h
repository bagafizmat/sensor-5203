#ifndef LCD_FORMAT_H
#define LCD_FORMAT_H
#include <stdint.h>
/* Строка для дисплея: 16 символов и завершающий ноль. На вход подаётся проверенное значение с DS18B20. */
static void format_temperature_line(char line[17], int16_t raw) {
    for (uint8_t i = 0; i < 16; ++i) line[i] = ' ';
    line[16] = '\0';
    const char prefix[] = "TEMP: ";
    uint8_t pos = 0;
    while (prefix[pos]) { line[pos] = prefix[pos]; ++pos; }
    uint16_t magnitude = raw < 0 ? (uint16_t)(-raw) : (uint16_t)raw;
    if (raw < 0) line[pos++] = '-';
    uint16_t whole = magnitude / 16;
    if (whole >= 100) line[pos++] = (char)('0' + whole / 100);
    if (whole >= 10) line[pos++] = (char)('0' + whole / 10 % 10);
    line[pos++] = (char)('0' + whole % 10);
    line[pos++] = '.';
    uint16_t fraction = (magnitude % 16) * 625;
    line[pos++] = (char)('0' + fraction / 1000);
    line[pos++] = (char)('0' + fraction / 100 % 10);
    line[pos++] = (char)('0' + fraction / 10 % 10);
    line[pos++] = (char)('0' + fraction % 10);
    line[pos++] = ' ';
    line[pos] = 'C';
}
#endif
