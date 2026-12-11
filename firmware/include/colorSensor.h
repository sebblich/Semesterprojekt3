#ifndef COLORSENSOR_H
#define COLORSENSOR_H

#include <stdint.h>

// I2C address of the colour sensor
#define COLORSENSOR_ADDRESS 0x29

// Colours that the sensor can identify
enum Color {
    UNKNOWN,
    BLUE,
    GREEN,
    RED
};

// Prepare/ setup the colour sensor
void colorSensor_setup(void);
<<<<<<< Updated upstream

=======
// read the colour data from the sensor
void read_color_data(uint16_t color_values[4]);
>>>>>>> Stashed changes
// Identify the measured colour
Color detect_color(void);

#endif