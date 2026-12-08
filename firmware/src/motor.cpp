#include <avr/io.h>
#include "motor.h"

// 4 NXT motors on 2 TB6612FNG motor drivers (ATmega328PB on our PCB, 8 MHz)
//
// Each motor has two wires from the chip:
//   DIR pin: goes to IN1 of the driver, and through the 74HC04 inverter to IN2,
//            so IN1 and IN2 are always opposite -> HIGH = forwards, LOW = backwards
//   PWM pin: goes to PWM of the driver -> the speed (0 = stopped, 255 = full speed)
//
//   Motor        DIR pin   PWM pin   Timer
//   left         PC0       PB1       Timer1 (OCR1A)
//   right        PC1       PB2       Timer1 (OCR1B)
//   arm          PC2       PD5       Timer0 (OCR0B)
//   container    PC3       PD3       Timer2 (OCR2B)
//   (Timer3 is used by communication.cpp)
//
// If a motor turns the wrong way: swap its two motor wires.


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
