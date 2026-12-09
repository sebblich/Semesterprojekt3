#ifndef F_CPU
#define F_CPU 8000000UL
#endif

#include <util/delay.h>
#include "I2C.h"
#include "multiplexer.h"
#include "ultrasonicSensor2.h"


// Measure distance inside the container

float measure_distance2_cm(void) {

    // Select the SECOND ultrasonic sensor

    select_channel(ULTRASONIC2_SENSOR_CHANNEL);


    // Start measurement

    i2c_start();

    i2c_write(ULTRASONIC_ADDRESS << 1);

    i2c_write(0x01);

    i2c_stop();


    // Wait for measurement

    _delay_ms(120);


    // Request measured distance

    i2c_start();

    i2c_write((ULTRASONIC_ADDRESS << 1) | 1);


    // Read three bytes

    uint8_t high = i2c_read(1);

    uint8_t middle = i2c_read(1);

    uint8_t low = i2c_read(0);


    i2c_stop();

    close_channels();


    // Combine the three bytes

    uint32_t raw_distance =

        ((uint32_t)high << 16) |

        ((uint32_t)middle << 8) |

        low;


    // Convert to centimetres

    return raw_distance / 10000.0f;
}
