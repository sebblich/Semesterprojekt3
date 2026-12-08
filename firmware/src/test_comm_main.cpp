// test_lights_main.cpp - PCB test: Start on the website = front light on, Stop = off
//
// Works with the code in the repo: it uses the REAL motor.cpp and encoder.cpp
// (no fake functions any more), so it can be built together with them.
// Only drive_loop.cpp must be left out of this build (it has its own main()).

#include <avr/io.h>          // LIBRARY: DDRD, PORTD, PD7
#include "motor.h"           // GROUP: motor_setup(), stop_all_motors()
#include "encoder.h"         // encoder_setup()
#include "communication.h"   // OURS

int main(void)
{
    motor_setup();           // all 4 motors off (Stop on the website calls stop_all_motors())
    encoder_setup();         // real wheel counts: push the car by hand and watch the website

    DDRD  |=  (1 << PD7);    // CHIP: PD7 (front light) = output
    PORTD &= ~(1 << PD7);    // light off at the start

    comm_init();             // OURS: UART + 10 ms timer + interrupts

    while (1) {
        if (comm_motors_blocked()) {
            PORTD &= ~(1 << PD7);   // Stop -> light off
        } else {
            PORTD |=  (1 << PD7);   // Start -> light on
        }
    }
}
