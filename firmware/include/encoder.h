#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

// Set up the 2 wheel encoders (call once at the start of main)
void encoder_setup(void);

// Wheel rotation count: wheel 0 = left (MOTOR_LEFT), 1 = right (MOTOR_RIGHT)
int32_t read_encoder(uint8_t wheel);

#endif
