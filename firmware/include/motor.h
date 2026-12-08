#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>
#include "encoder.h"     // read_encoder() - communication.cpp looks for it here

// Motor numbers
#define MOTOR_LEFT       0
#define MOTOR_RIGHT      1
#define MOTOR_ARM        2
#define MOTOR_CONTAINER  3

// Set up the 4 motors (call once at the start of main)
void motor_setup(void);

// Give one motor a power: -100 (full backwards) .. 0 (stop) .. 100 (full forwards)
void motor_power(uint8_t motor, int8_t power);

// Stop all 4 motors (communication.cpp calls this when Stop is pressed on the website)
void stop_all_motors(void);

#endif
