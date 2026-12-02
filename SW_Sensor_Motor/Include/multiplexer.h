#ifndef MULTIPLEXER_H
#define MULTIPLEXER_H

#include <stdint.h>

// I2C address of the multiplexer
#define Multiplexer_address 0x70

// Channels connected to each sensor
#define ULTRASONIC_SENSOR_CHANNEL  0
#define COLOR_SENSOR_CHANNEL       1
#define DISTANCE_SENSOR_CHANNEL    2

// Select a channel to communicate with a sensor
void select_channel(uint8_t channel);

// Close all multiplexer channels
void close_channels(void);

#endif
