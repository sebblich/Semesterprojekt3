#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

// Motor numbers
#define MOTOR_LEFT       0
#define MOTOR_RIGHT      1
#define MOTOR_ARM        2
#define MOTOR_CONTAINER  3

// Set up the motors
void motor_setup(void);

// Set and update motor power
void set_target_power(uint8_t motor, int8_t power);
void update_motor_power(void);

// Vehicle movement
void drive_vehicle(int8_t left, int8_t right);
void drive_forward(int8_t power);
void drive_backward(int8_t power);

// Turning
void turn_left(int8_t power);
void turn_right(int8_t power);
void steer_vehicle(int8_t power, int8_t steering);

// Stop the motors
void drive_decelerate(void);
void stop_vehicle(void);
void stop_motor(uint8_t motor);
void stop_all_motors(void);

// Gripper control
void gripper_open(uint8_t power);
void gripper_close(uint8_t power);

// Container control
void container_raise(uint8_t power);
void container_lower(uint8_t power);

// Wheel rotation
int32_t read_encoder(uint8_t wheel);
void reset_encoders(void);

#endif