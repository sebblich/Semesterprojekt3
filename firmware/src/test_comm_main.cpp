// test_lights_main.cpp - PCB test: Start on the website = front light on, Stop = off

#include <avr/io.h>          // LIBRARY: DDRD, PORTD, PD7
#include "motor.h"           // GROUP: the names of the functions we fake, since originally the motor code but now we use it for light
#include "communication.h"  

int32_t read_encoder(uint8_t wheel) { return 0; }   // no wheels in this test
void stop_all_motors(void) {}                       // no motors in this test

int main(void)
{
    DDRD |= (1 << PD7);      // CHIP: PD7 (front light) = output

    comm_init();             // OURS: UART + 10 ms timer + interrupts

    while (1) {
        if (comm_motors_blocked()) {
            PORTD &= ~(1 << PD7);   // Stop -> light off
        } else {
            PORTD |=  (1 << PD7);   // Start -> light on
        }
    }
}