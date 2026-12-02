#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

#define MOTOR_LEFT       0
#define MOTOR_RIGHT      1
#define MOTOR_ARM        2
#define MOTOR_CONTAINER  3

/* Initialisation */
void motor_init(void);

/* Individual motor control */
void motor_set(uint8_t motor, int8_t speed);
void motor_go(uint8_t motor, int8_t speed);
void motor_update(void);

/* Vehicle movement */
void drive(int8_t left, int8_t right);
void drive_forward(int8_t speed);
void drive_backward(int8_t speed);
void turn_left(int8_t speed);
void turn_right(int8_t speed);

/* Stop and braking */
void motor_stop(uint8_t motor);
void motor_stop_all(void);

/* Gripper control */
void gripper_open(uint8_t speed);
void gripper_close(uint8_t speed);

/* Container control */
void container_raise(uint8_t speed);
void container_lower(uint8_t speed);

/* Encoder feedback */
int32_t encoder_get(uint8_t wheel);
void encoder_reset(void);

#endif