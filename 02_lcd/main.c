/* Учебный контроллер датчика 5203: ATmega328P, 8 МГц, один DS18B20 и дисплей LM016L.
 * Сборка: avr-gcc -mmcu=atmega328p -DF_CPU=8000000UL -Os -Wall
 * -Wextra -Werror -std=gnu11 main.c -o sensor5203.elf
 */
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include <stdint.h>
#include "measurement.h"
#include "lcd_format.h"

#define DQ PD2
#define LED_ERROR PD5
#define LED_OK PD6
#define LCD_RS PC0
#define LCD_E PC1
#define LCD_DATA_MASK 0x3C /* Линии дисплея D4–D7 подключены к выводам PC2–PC5. */

typedef enum { GOOD, NO_SENSOR, BUS_LOW, TIMEOUT, BAD_CRC, BAD_DATA } Status;

static void delay_ms(uint16_t n) { while (n--) _delay_ms(1); }

/* Обмен с дисплеем идёт по четырём линиям данных. Вывод RW соединён с землёй. */
static void lcd_nibble(uint8_t value) {
    PORTC = (PORTC & (uint8_t)~LCD_DATA_MASK) | ((value & 0x0F) << 2);
    _delay_us(1);
    PORTC |= _BV(LCD_E);
    _delay_us(1);
    PORTC &= (uint8_t)~_BV(LCD_E);
    _delay_us(1);
}
static void lcd_send(uint8_t value, uint8_t is_data) {
    if (is_data) PORTC |= _BV(LCD_RS);
    else PORTC &= (uint8_t)~_BV(LCD_RS);
    lcd_nibble(value >> 4);
    lcd_nibble(value);
    if (!is_data && (value == 0x01 || value == 0x02)) delay_ms(2);
    else _delay_us(50);
}
static void lcd_line(uint8_t row, const char *text) {
    lcd_send(row ? 0xC0 : 0x80, 0);
    for (uint8_t col = 0; col < 16; ++col) {
        /* Дополняем строку пробелами, чтобы стереть остаток предыдущей надписи. */
        lcd_send(*text ? (uint8_t)*text++ : ' ', 1);
    }
}
static void lcd_init(void) {
    PORTC &= (uint8_t)~0x3F;
    DDRC |= 0x3F;
    delay_ms(40);
    lcd_nibble(3); delay_ms(5);
    lcd_nibble(3); _delay_us(150);
    lcd_nibble(3); _delay_us(150);
    lcd_nibble(2); _delay_us(150);
    lcd_send(0x28, 0); /* Включаем 4-битный режим: две строки, символы размером 5×8 точек. */
    lcd_send(0x08, 0); /* На время настройки выключаем экран. */
    lcd_send(0x01, 0); /* Очищаем экран. */
    lcd_send(0x06, 0); /* После записи символа переходим к следующей позиции. Содержимое экрана не сдвигается. */
    lcd_send(0x0C, 0); /* Включаем экран. Курсор скрыт, мигание отключено. */
    lcd_line(0, "5203 + DS18B20");
    lcd_line(1, "STARTING...");
}
static void lcd_good(int16_t raw) {
    char line[17];
    format_temperature_line(line, raw);
    lcd_line(0, line);
    lcd_line(1, "LINK: OK");
}
static void lcd_error(Status s) {
    lcd_line(0, "TEMP: --");
    switch (s) {
        case NO_SENSOR: lcd_line(1, "LINK: NO SENSOR"); break;
        case BUS_LOW: lcd_line(1, "LINK: BUS LOW"); break;
        case TIMEOUT: lcd_line(1, "LINK: TIMEOUT"); break;
        case BAD_CRC: lcd_line(1, "LINK: CRC ERROR"); break;
        default: lcd_line(1, "LINK: DATA ERROR"); break;
    }
}
static void uart_char(char c) {
    while (!(UCSR0A & _BV(UDRE0))) {}
    UDR0 = (uint8_t)c;
}
static void uart_text(const char *s) { while (*s) uart_char(*s++); }
static void uart_uint(uint32_t n) {
    char digits[10]; uint8_t i = 0;
    do { digits[i++] = (char)('0' + n % 10); n /= 10; } while (n);
    while (i) uart_char(digits[--i]);
}
/* Контроллер может только притянуть линию к земле. Когда он её отпускает, резистор R1 подтягивает её к питанию. */
static void dq_low(void) { DDRD |= _BV(DQ); }
static void dq_release(void) { DDRD &= (uint8_t)~_BV(DQ); }
static uint8_t dq_high(void) { return (PIND & _BV(DQ)) != 0; }

static Status ow_reset(void) {
    dq_release(); _delay_us(10);
    if (!dq_high()) return BUS_LOW;
    dq_low(); _delay_us(480);
    dq_release(); _delay_us(70);
    uint8_t present = !dq_high();
    _delay_us(410);
    if (!dq_high()) return BUS_LOW;
    return present ? GOOD : NO_SENSOR;
}
static void ow_write_bit(uint8_t bit) {
    dq_low();
    if (bit) {
        _delay_us(6); dq_release(); _delay_us(64);
    } else {
        _delay_us(60); dq_release(); _delay_us(10);
    }
}
static uint8_t ow_read_bit(void) {
    dq_low(); _delay_us(3);
    dq_release(); _delay_us(9);
    uint8_t bit = dq_high();
    _delay_us(58);
    return bit;
}
static void ow_write(uint8_t value) {
    for (uint8_t i = 0; i < 8; ++i) { ow_write_bit(value & 1); value >>= 1; }
}
static uint8_t ow_read(void) {
    uint8_t value = 0;
    for (uint8_t i = 0; i < 8; ++i) value |= (uint8_t)(ow_read_bit() << i);
    return value;
}

static Status measure(int16_t *raw) {
    Status s = ow_reset();
    if (s != GOOD) return s;
    ow_write(0xCC); /* На шине один датчик, поэтому пропускаем выбор по адресу. */
    ow_write(0x4E); /* Записываем настройки во временную память датчика. После отключения питания они сбросятся. */
    ow_write(75); ow_write(70); ow_write(0x7F); /* Задаём верхний и нижний пороги температуры и разрешение 12 бит. */
    s = ow_reset();
    if (s != GOOD) return s;
    ow_write(0xCC); ow_write(0x44); /* Запускаем измерение температуры. Датчик получает питание через вывод VDD. */
    uint16_t elapsed;
    for (elapsed = 0; elapsed < 800; ++elapsed) {
        delay_ms(1);
        if (ow_read_bit()) break;
    }
    if (elapsed == 800) return TIMEOUT;
    s = ow_reset();
    if (s != GOOD) return s;
    ow_write(0xCC); ow_write(0xBE);
    uint8_t data[9];
    uint8_t any = 0;
    for (uint8_t i = 0; i < 9; ++i) { data[i] = ow_read(); any |= data[i]; }
    if (!any) return BAD_DATA;
    if (crc8(data, 8) != data[8]) return BAD_CRC;
    *raw = (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
    if (*raw < -55 * 16 || *raw > 125 * 16) return BAD_DATA;
    return GOOD;
}
static const char *status_text(Status s) {
    switch (s) {
        case NO_SENSOR: return "NO_SENSOR";
        case BUS_LOW: return "BUS_LOW";
        case TIMEOUT: return "TIMEOUT";
        case BAD_CRC: return "CRC_ERROR";
        case BAD_DATA: return "DATA_ERROR";
        default: return "OK";
    }
}

int main(void) {
    cli();
    MCUSR = 0;
    wdt_disable();
    CLKPR = _BV(CLKPCE); CLKPR = 0; /* Отключаем деление частоты. Контроллер работает на 8 МГц. */
    PORTD = 0;
    DDRD = _BV(LED_OK) | _BV(LED_ERROR);
    UCSR0A = 0;
    UBRR0H = 0; UBRR0L = 51; /* Делитель для 9600 бод: 8 000 000 / (16 × 9600) − 1. */
    UCSR0B = _BV(TXEN0);
    UCSR0C = _BV(UCSZ01) | _BV(UCSZ00); /* 8 бит данных, без проверки чётности, 1 стоповый бит. */
    delay_ms(100);
    lcd_init();
    uart_text("5203 LCD ready | 8MHz | 9600 8N1\r\n");
    uint32_t sample = 0;
    uint32_t errors = 0;
    for (;;) {
        Status s = NO_SENSOR;
        int16_t raw = 0;
        uint8_t attempt;
        for (attempt = 1; attempt <= 3; ++attempt) {
            s = measure(&raw);
            if (s == GOOD) break;
            if (attempt < 3) delay_ms(50);
        }
        uart_text("N="); uart_uint(++sample);
        if (s == GOOD) {
            PORTD &= (uint8_t)~_BV(LED_ERROR);
            PORTD |= _BV(LED_OK);
            lcd_good(raw);
            uart_text(" | T=");
            if (raw < 0) uart_char('-');
            uint16_t magnitude = raw < 0 ? (uint16_t)(-raw) : (uint16_t)raw;
            uart_uint(magnitude / 16);
            uart_char('.');
            uint16_t fraction = (magnitude % 16) * 625;
            uart_char((char)('0' + fraction / 1000));
            uart_char((char)('0' + fraction / 100 % 10));
            uart_char((char)('0' + fraction / 10 % 10));
            uart_char((char)('0' + fraction % 10));
            uart_text(" C | CRC=OK | attempt="); uart_uint(attempt);
        } else {
            ++errors;
            PORTD &= (uint8_t)~_BV(LED_OK);
            PORTD |= _BV(LED_ERROR);
            lcd_error(s);
            uart_text(" | ERROR="); uart_text(status_text(s));
            uart_text(" | attempts=3");
        }
        uart_text(" | failed_samples="); uart_uint(errors);
        uart_text("\r\n");
        delay_ms(250);
    }
}
