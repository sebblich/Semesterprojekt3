#ifndef DISTANCESENSOR_H
#define DISTANCESENSOR_H

#include <stdint.h>

// I2C address of the distance sensor
#define VL53_ADDR 0x29

// Distance limit for detecting a full container
#define FULL_THRESHOLD_MM 100

// Prepare the distance sensor
int8_t distanceSensor_setup(void);


// Check if the waste container is full
int8_t container_status(void);

#endif