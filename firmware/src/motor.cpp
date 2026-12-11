#include <avr/io.h>
<<<<<<< Updated upstream
=======
#include <avr/interrupt.h>
#include "motor.h"
#include "communication.h"


// Set up all four motors

void motor_setup(void) {
/*
    // Set outputs LOW
    PORTC &= ~0x0F;
    PORTB &= ~((1 << PB1) | (1 << PB2));
    PORTD &= ~((1 << PD5) | (1 << PD3));
    */

    // Direction pins
    DDRC |= (1 << PC0) | (1 << PC1) |
            (1 << PC2) | (1 << PC3);

    // PWM pins
    DDRB |= (1 << PB1) | (1 << PB2);
    DDRD |= (1 << PD5) | (1 << PD3);

    // Timer1: left and right motors
    TCCR1A = (1 << WGM10);
    TCCR1B = (1 << WGM12) | (1 << CS11);

    // Timer0: gripper motor
    TCCR0A = (1 << WGM01) | (1 << WGM00);
    TCCR0B = (1 << CS01);

    // Timer2: container motor
    TCCR2A = (1 << WGM21) | (1 << WGM20);
    TCCR2B = (1 << CS21);

    stop_all_motors();
}


// Control motor power and direction

void motor_power(uint8_t motor, int8_t power) {

    // Check motor number
    if (motor > 3)
        return;

    // Limit motor power
    if (power > 100)
        power = 100;

    if (power < -100)
        power = -100;

    // Protect website Stop command
    uint8_t old_status = SREG;
    cli();

    if (comm_motors_blocked())
        power = 0;

    // Forward direction
    if (power > 0) {
        PORTC |= (1 << motor);
    }

    // Backward direction
    if (power < 0) {
        PORTC &= ~(1 << motor);
        power = -power;
    }

    // Convert percentage into PWM
    uint8_t speed = (uint16_t)power * 255 / 100;


    /*
    // Left motor
    if (motor == MOTOR_LEFT) {

        OCR1A = speed;

        if (speed == 0) {
            TCCR1A &= ~(1 << COM1A1);
            PORTB &= ~(1 << PB1);
        } else {
            TCCR1A |= (1 << COM1A1);
        }
    }


    // Right motor
    if (motor == MOTOR_RIGHT) {

        OCR1B = speed;

        if (speed == 0) {
            TCCR1A &= ~(1 << COM1B1);
            PORTB &= ~(1 << PB2);
        } else {
            TCCR1A |= (1 << COM1B1);
        }
    }


    // Gripper motor
    if (motor == MOTOR_ARM) {

        OCR0B = speed;

        if (speed == 0) {
            TCCR0A &= ~(1 << COM0B1);
            PORTD &= ~(1 << PD5);
        } else {
            TCCR0A |= (1 << COM0B1);
        }
    }


    // Container motor
    if (motor == MOTOR_CONTAINER) {

        OCR2B = speed;

        if (speed == 0) {
            TCCR2A &= ~(1 << COM2B1);
            PORTD &= ~(1 << PD3);
        } else {
            TCCR2A |= (1 << COM2B1);
        }
*/

// Give the speed to the motor's timer
    if (motor == MOTOR_LEFT)
        OCR1A = speed;

    if (motor == MOTOR_RIGHT)
        OCR1B = speed;

    if (motor == MOTOR_ARM)
        OCR0B = speed;

    if (motor == MOTOR_CONTAINER)
        OCR2B = speed;


    // Restore interrupt status
    SREG = old_status;
}


// Stop all four motors

void stop_all_motors(void) {

    for (uint8_t motor = 0; motor < 4; motor++) {
        motor_power(motor, 0);
    }
}


/*
#include <avr/io.h>
>>>>>>> Stashed changes
#include "motor.h"

// Set up the motors
void motor_setup(void) {

    // Direction pins as outputs
    DDRC |= (1 << PC0) | (1 << PC1) | (1 << PC2) | (1 << PC3);

    // PWM pins as outputs
    DDRB |= (1 << PB1) | (1 << PB2);
    DDRD |= (1 << PD5) | (1 << PD3);

    // Timer1: fast PWM on PB1 (left) and PB2 (right), about 3.9 kHz (8 MHz / 8 / 256)
    TCCR1A = (1 << COM1A1) | (1 << COM1B1) | (1 << WGM10);
    TCCR1B = (1 << WGM12) | (1 << CS11);

    // Timer0: fast PWM on PD5 (arm)
    TCCR0A = (1 << COM0B1) | (1 << WGM01) | (1 << WGM00);
    TCCR0B = (1 << CS01);

    // Timer2: fast PWM on PD3 (container)
    TCCR2A = (1 << COM2B1) | (1 << WGM21) | (1 << WGM20);
    TCCR2B = (1 << CS21);

    // All motors stopped
    stop_all_motors();
}


// Give a motor a power: -100 (full backwards) .. 0 (stop) .. 100 (full forwards)
void motor_power(uint8_t motor, int8_t power) {

    if (motor > 3)
        return;

    // Keep the power between -100 and 100
    if (power > 100)
        power = 100;

    if (power < -100)
        power = -100;

    // Set the direction (the DIR pins are PC0..PC3, the same numbers as the motors)
    if (power > 0) {
        PORTC |= (1 << motor);
    }

    if (power < 0) {
        PORTC &= ~(1 << motor);
        power = -power;
    }

    // Convert the power (0..100) into a speed (0..255)
    uint8_t speed = (uint16_t)power * 255 / 100;

    // Give the speed to the motor's timer
    if (motor == MOTOR_LEFT)
        OCR1A = speed;

    if (motor == MOTOR_RIGHT)
        OCR1B = speed;

    if (motor == MOTOR_ARM)
        OCR0B = speed;

    if (motor == MOTOR_CONTAINER)
        OCR2B = speed;
}


// Stop all four motors
void stop_all_motors(void) {

    for (uint8_t motor = 0; motor < 4; motor++) {

        motor_power(motor, 0);
    }
}
