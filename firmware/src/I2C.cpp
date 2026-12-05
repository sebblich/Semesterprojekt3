#include "i2c.h"
#include <avr/io.h>

/* Initialise I2C communication at 100 kHz */
void i2c_init(void) {
    TWSR0 = 0;
    TWBR0 = 72;
}

/* Start I2C communication */
void i2c_start(void) {
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    while (!(TWCR & (1 << TWINT)));
}

/* Stop I2C communication */
void i2c_stop(void) {
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
    while (TWCR & (1 << TWSTO));
}

/* Write one byte */
void i2c_write(uint8_t data) {
    TWDR = data;
    TWCR = (1 << TWINT) | (1 << TWEN);
    while (!(TWCR & (1 << TWINT)));
}

/* Read one byte */
uint8_t i2c_read(uint8_t ack) {
    TWCR = (1 << TWINT) | (1 << TWEN) |
            (ack ? (1 << TWEA) : 0);

    while (!(TWCR & (1 << TWINT)));

    return TWDR;
}

/* Write to a sensor register */
void reg_write(uint8_t addr, uint8_t reg, uint8_t val) {
    i2c_start();
    i2c_write(addr << 1);
    i2c_write(reg);
    i2c_write(val);
    i2c_stop();
}

/* Read from a sensor register */
uint8_t reg_read(uint8_t addr, uint8_t reg) {
    i2c_start();
    i2c_write(addr << 1);
    i2c_write(reg);

    i2c_start();
    i2c_write((addr << 1) | 1);

    uint8_t value = i2c_read(0);

    i2c_stop();
    return v;
}

/* Write a 16-bit value */
void reg_write16(uint8_t addr, uint8_t reg, uint16_t val) {
    i2c_start();
    i2c_write(addr << 1);
    i2c_write(reg);
    i2c_write(val >> 8);
    i2c_write(val & 0xFF);
    i2c_stop();
}

/* Write multiple bytes */
void write_multiple_bytes(uint8_t addr, uint8_t reg,
                 const uint8_t *data_to_send, uint8_t n) {

    if (n == 0) return;

    i2c_start();
    i2c_write(addr << 1);
    i2c_write(reg);

    for (uint8_t i = 0; i < n; i++) {
        i2c_write(data_to_send[i]);
    }

    i2c_stop();
}

/* Read multiple bytes */
void read_multiple_bytes(uint8_t addr, uint8_t reg,
                uint8_t *received_data, uint8_t n) {

    if (n == 0) return;

    i2c_start();
    i2c_write(addr << 1);
    i2c_write(reg);

    i2c_start();
    i2c_write((addr << 1) | 1);

    for (uint8_t i = 0; i < n; i++) {
        received_data[i] = i2c_read(i < n - 1);
    }

    i2c_stop();
}

