#ifndef I2C_H
#define I2C_H

#ifndef F_CPU
<<<<<<< Updated upstream
#define F_CPU 16000000UL
=======
#define F_CPU 8000000UL   // ATmega328PB on our PCB: 8 MHz
>>>>>>> Stashed changes
#endif

#include <stdint.h>

/* Basic I2C communication */
void i2c_setup(void);
void i2c_start(void);
void i2c_stop(void);
void i2c_write(uint8_t data);
uint8_t i2c_read(uint8_t ack);

/* Register communication */
void reg_write(uint8_t addr, uint8_t reg, uint8_t val);
uint8_t reg_read(uint8_t addr, uint8_t reg);

/* Additional helper functions */
void reg_write16(uint8_t addr, uint8_t reg, uint16_t val);

void write_multiple_bytes(uint8_t addr, uint8_t reg,
                 const uint8_t *data_to_send, uint8_t n);

void read_multiple_bytes(uint8_t addr, uint8_t reg,
                uint8_t *received_data, uint8_t n);

#endif