#ifndef COMMUNICATION_H
#define COMMUNICATION_H

#include <stdint.h>

// Start the link to the Pi (UART + 10 ms timer + interrupts). Call once at the start of main().
void comm_init(void);

// For the group's driving loop: what should the car be doing right now?
uint8_t comm_get_state(void);                 // 0 Standby, 1 to pickup, 2 pickup, 3 to dropoff, 4 dropoff

// Hooks for the group's code (one line each in their functions):
uint8_t comm_motors_blocked(void);            // returns 1 = Stop or Pause active (force speed 0), 0 = motors allowed
void    comm_gripper_activated(void);         // call in gripper_close()
void    comm_dropoff_activated(void);         // call in the dropoff function
void    comm_container_reading(int8_t result); // call in container_status(): 1 = full, 0 = not full, -1 = sensor error

#endif