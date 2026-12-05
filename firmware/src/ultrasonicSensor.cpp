#ifndef F_CPU
#define F_CPU 
// #define F_CPU 8000000UL   // ATmega328PB on our PCB: 8 MHz 

#endif

#include <util/delay.h>
#include "i2c.h"
#include "multiplexer.h"
#include "ultrasonicSensor.h"

// Measure the distance to an object
float measure_distance_cm(void) {

    // Select the ultrasonic sensor
    select_channel(ULTRASONIC_SENSOR_CHANNEL);

    // Send command to start a measurement
    i2c_start();
    i2c_write(ULTRASONIC_ADDRESS << 1);
    i2c_write(0x01);
    i2c_stop();

    // Wait for the measurement to finish
    _delay_ms(120);

    // Request the measured distance
    i2c_start();
    i2c_write((ULTRASONIC_ADDRESS << 1) | 1);

    // Read the three distance bytes
    uint8_t high = i2c_read(1);
    uint8_t middle = i2c_read(1);
    uint8_t low = i2c_read(0);

    i2c_stop();

    close_channels();

    // Combine the three bytes into one distance value
    uint32_t raw_distance = ((uint32_t)high << 16) |
                            ((uint32_t)middle << 8) |
                            low;

    // Convert micrometres to centimetres
    return raw_distance / 10000.0f;
}