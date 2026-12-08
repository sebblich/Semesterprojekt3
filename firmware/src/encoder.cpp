#include <avr/io.h>
#include <avr/interrupt.h>
#include "encoder.h"

// 2 wheel encoders (NXT motors), each has two signals A and B
//
//   Wheel     A     B
//   left      PC4   PC5
//   right     PD2   PB0
//
// Every time A or B changes, an interrupt compares the old and new signals
// and counts one step forwards (+1) or backwards (-1).
// Both wheels must count UP when the car drives forward (the Pi needs that):
// if one counts down, swap its A and B wires.


// Wheel rotation counts (left, right)
static volatile int32_t rotation_count[2] = {0};

// Last signals of each wheel
static volatile uint8_t previous_left;
static volatile uint8_t previous_right;

// Old signals + new signals -> one step forwards (1), backwards (-1) or none (0)
static const int8_t encoder_table[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};


// Read A and B of each wheel as one number (0..3)
static uint8_t read_left_signals(void) {

    return (((PINC >> PC4) & 1) << 1) | ((PINC >> PC5) & 1);
}

static uint8_t read_right_signals(void) {

    return (((PIND >> PD2) & 1) << 1) | ((PINB >> PB0) & 1);
}


// Set up the wheel encoders
void encoder_setup(void) {

    // Encoder pins as inputs with pull-ups
    DDRC &= ~((1 << PC4) | (1 << PC5));
    DDRD &= ~(1 << PD2);
    DDRB &= ~(1 << PB0);

    PORTC |= (1 << PC4) | (1 << PC5);
    PORTD |= (1 << PD2);
    PORTB |= (1 << PB0);

    // Remember the signals the wheels have right now
    previous_left = read_left_signals();
    previous_right = read_right_signals();

    // Interrupt every time an encoder pin changes
    PCMSK1 |= (1 << PCINT12) | (1 << PCINT13);   // PC4, PC5
    PCMSK2 |= (1 << PCINT18);                    // PD2
    PCMSK0 |= (1 << PCINT0);                     // PB0
    PCICR |= (1 << PCIE0) | (1 << PCIE1) | (1 << PCIE2);

    sei();
}


// Runs every time an encoder pin changes and counts the wheel steps
ISR(PCINT0_vect) {

    uint8_t left = read_left_signals();
    uint8_t right = read_right_signals();

    rotation_count[0] += encoder_table[(previous_left << 2) | left];
    rotation_count[1] += encoder_table[(previous_right << 2) | right];

    previous_left = left;
    previous_right = right;
}

// The encoder pins are on three ports, so all three pin interrupts run the same code
ISR(PCINT1_vect, ISR_ALIASOF(PCINT0_vect));
ISR(PCINT2_vect, ISR_ALIASOF(PCINT0_vect));


// Read the rotation count of a wheel
int32_t read_encoder(uint8_t wheel) {

    if (wheel > 1)
        return 0;

    // Pause interrupts so the count cannot change while we read it
    uint8_t interrupt_state = SREG;
    cli();

    int32_t value = rotation_count[wheel];

    SREG = interrupt_state;

    return value;
}
