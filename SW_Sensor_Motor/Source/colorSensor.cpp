#ifndef F_CPU
#define F_CPU 16000000UL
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
static void read_color_data(uint16_t color_values[4]) {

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

    // Get the colour measurements
    read_color_data(color_values);

    // Separate the clear, red, green and blue values
    uint16_t clear = color_values[0];
    uint16_t red = color_values[1];
    uint16_t green = color_values[2];
    uint16_t blue = color_values[3];

    // Check if red is the strongest colour
    if (red > green + 80 && red > blue + 80) {
        return RED;
    }

    // Check if green is the strongest colour
    if (green > red && green > blue + 40) {
        return GREEN;
    }

    // Check if blue is the strongest colour
    if (blue > red && blue > green) {
        return BLUE;
    }

    // No recognised colour was detected
    return UNKNOWN;
}
