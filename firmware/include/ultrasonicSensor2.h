#ifndef ULTRASONICSENSOR2_H
#define ULTRASONICSENSOR2_H

#include <stdint.h>

// I2C address of the ultrasonic sensor
#define ULTRASONIC_ADDRESS 0x57
#define FULL_THRESHOLD_CM 5

// Measures the distance in centimetres
float measure_distance2_cm(void);

#endif