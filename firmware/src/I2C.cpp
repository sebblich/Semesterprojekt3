#include "i2c.h"
#include <avr/io.h>

void i2c_setup(void) {

    TWSR1 = 0;
    TWBR1 = ((F_CPU / 100000UL) - 16) / 2;
    TWCR1 = (1 << TWEN1);
}

// Start I2C communication
void i2c_start(void) {

    TWCR1 = (1 << TWINT1) |
            (1 << TWSTA1) |
            (1 << TWEN1);

    while (!(TWCR1 & (1 << TWINT1)));
}

// Stop I2C communication
void i2c_stop(void) {

    TWCR1 = (1 << TWINT1) |
            (1 << TWSTO1) |
            (1 << TWEN1);

    while (TWCR1 & (1 << TWSTO1));
}

// Send one byte
void i2c_write(uint8_t data) {

    TWDR1 = data;

    TWCR1 = (1 << TWINT1) |
            (1 << TWEN1);

    while (!(TWCR1 & (1 << TWINT1)));
}

// Receive one byte
uint8_t i2c_read(uint8_t ack) {

    TWCR1 = (1 << TWINT1) |
            (1 << TWEN1) |
            (ack ? (1 << TWEA1) : 0);

    while (!(TWCR1 & (1 << TWINT1)));

    return TWDR1;
}

//Write to a sensor register
void reg_write(uint8_t addr, uint8_t reg, uint8_t val) {
    i2c_start();
    i2c_write(addr << 1);
    i2c_write(reg);
    i2c_write(val);
    i2c_stop();
}

// Read one byte from a register
uint8_t reg_read(uint8_t addr, uint8_t reg) {

    // Select the register
    i2c_start();
    i2c_write(addr << 1);
    i2c_write(reg);

    // Request data from the device
    i2c_start();
    i2c_write((addr << 1) | 1);

    // Read the value
    uint8_t received_value = i2c_read(0);

    i2c_stop();

    return received_value;
}

// Write a 16-bit value
void reg_write16(uint8_t addr, uint8_t reg, uint16_t val) {
    i2c_start();
    i2c_write(addr << 1);
    i2c_write(reg);
    i2c_write(val >> 8);
    i2c_write(val & 0xFF);
    i2c_stop();
}

// Write multiple bytes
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

// Read multiple bytes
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
