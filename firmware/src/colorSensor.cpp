#ifndef F_CPU
#define F_CPU 16000000UL
// #define F_CPU 8000000UL   // ATmega328PB on our PCB: 8 MHz the only change
#endif

#include <util/delay.h>
#include "i2c.h"
#include "multiplexer.h"
#include "colorSensor.h"

// Set up the colour sensor before taking measurements
void colorSensor_setup(void) {

    select_channel(COLOR_SENSOR_CHANNEL);

    // Set the measurement time to 50.4 ms
    reg_write(COLORSENSOR_ADDRESS, 0x81, 0xEB);

    // Set the gain to 4x
    reg_write(COLORSENSOR_ADDRESS, 0x8F, 0x01);

    // Turn on the sensor
    reg_write(COLORSENSOR_ADDRESS, 0x80, 0x01);
    _delay_ms(3);

    // Enable colour measurements
    reg_write(COLORSENSOR_ADDRESS, 0x80, 0x03);

    // Wait for the first measurement
    _delay_ms(60);

    close_channels();
}


// Read the light intensity values from the sensor
void read_color_data(uint16_t color_values[4]) {

    select_channel(COLOR_SENSOR_CHANNEL);

    uint8_t data[8];

    // Read eight bytes containing the colour data
    read_multiple_bytes(COLORSENSOR_ADDRESS, 0xB4, data, 8);

    // Combine every two bytes into one 16-bit value
    for (uint8_t i = 0; i < 4; i++) {

        color_values[i] = ((uint16_t)data[2*i+1] << 8)
                         | data[2*i];
    }

    close_channels();
}


// Identify the colour by comparing the measured values
Color detect_color(void) {

    uint16_t color_values[4];

    read_color_data(color_values);

    uint16_t red = color_values[1];
    uint16_t green = color_values[2];
    uint16_t blue = color_values[3];

    // Detect red if it is clearly stronger than green and blue
    if (red > green * 1.5f && red > blue * 1.5f) {
        return RED;
    }

    // Detect green if it is clearly stronger than red and blue
    if (green > red * 1.3f && green > blue * 1.3f) {
        return GREEN;
    }

    // Detect blue if it is clearly stronger than red and green
    if (blue > red * 1.3f && blue > green * 1.3f) {
        return BLUE;
    }

    // No recognised colour detected
    return UNKNOWN;
}