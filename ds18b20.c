#include "ds18b20.h"
#include "OnBoard.h"
#include "hal_mcu.h"

#define DS18B20_SKIP_ROM 0xCC
#define DS18B20_CONVERT_T 0x44
#define DS18B20_READ_SCRATCHPAD 0xBE
#define DS18B20_WRITE_SCRATCHPAD 0x4E

// Device resolution
#define DS18B20_TEMP_9_BIT 0x1F  //  9 bit
#define DS18B20_TEMP_10_BIT 0x3F // 10 bit
#define DS18B20_TEMP_11_BIT 0x5F // 11 bit
#define DS18B20_TEMP_12_BIT 0x7F // 12 bit

#ifndef DS18B20_RESOLUTION
#define DS18B20_RESOLUTION DS18B20_TEMP_10_BIT
#endif

// 750ms is the 12-bit maximum, plus some overhead
#define DS18B20_CONVERSION_TIMEOUT_MS 900
#define DS18B20_POLL_INTERVAL_MS 10

#define DS18B20_SCRATCHPAD_SIZE 9
#define DS18B20_POWER_ON_VALUE 0x0550 // 85.0 degC, scratchpad content after power-up

static void _delay_us(uint16);
static void _delay_ms(uint16);
static void ds18b20_send(uint8);
static uint8 ds18b20_read(void);
static void ds18b20_send_byte(uint8);
static uint8 ds18b20_read_byte(void);
static uint8 ds18b20_Reset(void);
static void ds18b20_GroudPins(void);
static void ds18b20_setResolution(uint8 resolution);
static uint8 ds18b20_crc8(const uint8 *data, uint8 len);
static int16 ds18b20_convertTemperature(const uint8 *scratchpad);
static int16 ds18b20_measure(void);

static void _delay_us(uint16 microSecs) {
    while (microSecs--) {
        asm("NOP");
        asm("NOP");
        asm("NOP");
        asm("NOP");
        asm("NOP");
        asm("NOP");
        asm("NOP");
        asm("NOP");
    }
}

static void _delay_ms(uint16 milliSecs) {
    while (milliSecs--) {
        _delay_us(1000);
    }
}

/*
 * 1-Wire time slots are only tens of microseconds long. An interrupt (radio,
 * sleep timer, ...) inside a slot stretches it and corrupts the bit, so every
 * slot runs with interrupts disabled. The longest critical section is ~90us.
 */

// Sends one bit to bus
static void ds18b20_send(uint8 bit) {
    halIntState_t intState;
    HAL_ENTER_CRITICAL_SECTION(intState);
    TSENS_SBIT = 1;
    TSENS_DIR |= TSENS_BV; // output
    TSENS_SBIT = 0;
    if (bit != 0)
        _delay_us(8);
    else
        _delay_us(80);
    TSENS_SBIT = 1;
    HAL_EXIT_CRITICAL_SECTION(intState);
    if (bit != 0)
        _delay_us(80);
    else
        _delay_us(2);
}

// Reads one bit from bus
static uint8 ds18b20_read(void) {
    halIntState_t intState;
    HAL_ENTER_CRITICAL_SECTION(intState);
    TSENS_SBIT = 1;
    TSENS_DIR |= TSENS_BV; // output
    TSENS_SBIT = 0;
    _delay_us(2);
    TSENS_DIR &= ~TSENS_BV; // input
    _delay_us(5);
    uint8 i = TSENS_SBIT;
    HAL_EXIT_CRITICAL_SECTION(intState);
    _delay_us(60);
    return i;
}

// Sends one byte to bus
static void ds18b20_send_byte(uint8 data) {
    uint8 i;
    for (i = 0; i < 8; i++) {
        ds18b20_send((data >> i) & 0x01);
    }
}

// Reads one byte from bus
static uint8 ds18b20_read_byte(void) {
    uint8 i;
    uint8 data = 0;
    for (i = 0; i < 8; i++) {
        if (ds18b20_read())
            data |= 0x01 << i;
    }
    return (data);
}

// Sends reset pulse, returns 0 if a device answered with a presence pulse
static uint8 ds18b20_Reset(void) {
    halIntState_t intState;
    TSENS_DIR |= TSENS_BV; // output
    TSENS_SBIT = 0;
    _delay_us(500);
    HAL_ENTER_CRITICAL_SECTION(intState);
    TSENS_DIR &= ~TSENS_BV; // input
    _delay_us(70);
    uint8 i = TSENS_SBIT;
    HAL_EXIT_CRITICAL_SECTION(intState);
    _delay_us(200);
    TSENS_SBIT = 1;
    TSENS_DIR |= TSENS_BV; // output
    _delay_us(500);
    return i;
}

static void ds18b20_GroudPins(void) {
    TSENS_DIR &= ~TSENS_BV; // input
}

static void ds18b20_setResolution(uint8 resolution) {
    ds18b20_Reset();
    ds18b20_send_byte(DS18B20_SKIP_ROM);
    ds18b20_send_byte(DS18B20_WRITE_SCRATCHPAD);
    // two dummy values for LOW & HIGH ALARM
    ds18b20_send_byte(0);
    ds18b20_send_byte(100);
    ds18b20_send_byte(resolution);
    ds18b20_Reset();
}

// Dallas/Maxim CRC-8 (polynomial x^8 + x^5 + x^4 + 1, reflected 0x8C)
static uint8 ds18b20_crc8(const uint8 *data, uint8 len) {
    uint8 crc = 0;
    while (len--) {
        uint8 inbyte = *data++;
        uint8 i;
        for (i = 8; i; i--) {
            uint8 mix = (crc ^ inbyte) & 0x01;
            crc >>= 1;
            if (mix) {
                crc ^= 0x8C;
            }
            inbyte >>= 1;
        }
    }
    return crc;
}

/*
 * Scratchpad bytes 0/1 hold the temperature as a signed 16-bit value in
 * 1/16 degC. In 9/10/11-bit mode the lowest 3/2/1 bits are undefined and
 * must be cleared. The resolution actually used is read back from the
 * configuration register (byte 4).
 */
static int16 ds18b20_convertTemperature(const uint8 *scratchpad) {
    uint8 resolution = (scratchpad[4] >> 5) & 0x03; // 0 = 9 bit ... 3 = 12 bit
    uint8 undefinedBits = (uint8)(0x07 >> resolution);
    int16 raw = (int16)(((uint16)scratchpad[1] << 8) | (uint8)(scratchpad[0] & ~undefinedBits));
    // 1/16 degC -> 1/100 degC
    return (int16)(((int32)raw * 100) / 16);
}

static int16 ds18b20_measure(void) {
    uint8 scratchpad[DS18B20_SCRATCHPAD_SIZE];
    uint16 waited = 0;
    uint8 i;

    ds18b20_setResolution(DS18B20_RESOLUTION);
    if (ds18b20_Reset() != 0) {
        // no presence pulse, no sensor
        return DS18B20_INVALID_TEMPERATURE;
    }
    ds18b20_send_byte(DS18B20_SKIP_ROM);
    ds18b20_send_byte(DS18B20_CONVERT_T);

    // The sensor answers read slots with 0 while converting and 1 when done.
    do {
        _delay_ms(DS18B20_POLL_INTERVAL_MS);
        waited += DS18B20_POLL_INTERVAL_MS;
        if (ds18b20_read()) {
            break;
        }
    } while (waited < DS18B20_CONVERSION_TIMEOUT_MS);
    if (waited >= DS18B20_CONVERSION_TIMEOUT_MS) {
        return DS18B20_INVALID_TEMPERATURE;
    }

    ds18b20_Reset();
    ds18b20_send_byte(DS18B20_SKIP_ROM);
    ds18b20_send_byte(DS18B20_READ_SCRATCHPAD);
    for (i = 0; i < DS18B20_SCRATCHPAD_SIZE; i++) {
        scratchpad[i] = ds18b20_read_byte();
    }
    ds18b20_Reset();

    // The 5 low bits of the configuration register always read as 1.
    // This also rejects an all-zero scratchpad (bus stuck low), which has a valid CRC.
    if ((scratchpad[4] & 0x1F) != 0x1F) {
        return DS18B20_INVALID_TEMPERATURE;
    }
    if (ds18b20_crc8(scratchpad, DS18B20_SCRATCHPAD_SIZE - 1) != scratchpad[DS18B20_SCRATCHPAD_SIZE - 1]) {
        return DS18B20_INVALID_TEMPERATURE;
    }
    if ((((uint16)scratchpad[1] << 8) | scratchpad[0]) == DS18B20_POWER_ON_VALUE) {
        // Most likely the power-up value, the conversion did not run
        return DS18B20_INVALID_TEMPERATURE;
    }
    return ds18b20_convertTemperature(scratchpad);
}

int16 readTemperature(void) {
    int16 temperature = ds18b20_measure();
    if (temperature == DS18B20_INVALID_TEMPERATURE) {
        // one retry, e.g. after a CRC error or the power-up value
        temperature = ds18b20_measure();
    }
    ds18b20_GroudPins();
    return temperature;
}
