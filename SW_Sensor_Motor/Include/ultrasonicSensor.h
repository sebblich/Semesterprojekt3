#ifndef ULTRASONICSENSOR_H
#define ULTRASONICSENSOR_H

#include <stdint.h>

// I2C address of the ultrasonic sensor
#define ULTRASONIC_ADDRESS 0x57

// Measures the distance in centimetres
float measure_distance_cm(void);

#endif