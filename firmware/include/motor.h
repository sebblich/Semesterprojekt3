#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>
#include "encoder.h"     

// Motor numbers
#define MOTOR_LEFT       0
#define MOTOR_RIGHT      1
#define MOTOR_ARM        2
#define MOTOR_CONTAINER  3

// Set up the 4 motors
void motor_setup(void);

// Give one motor a power where(-100 backwards), (0 stop), (100 forwards)
void motor_power(uint8_t motor, int8_t power);

// Stop all 4 motors 
void stop_all_motors(void);

<<<<<<< Updated upstream
#endif
=======
#endif



>>>>>>> Stashed changes
