/*
#include "motor.h"
#include <avr/io.h>
#include <avr/interrupt.h>

/* Direction GPIOs - confirm PCB connections */
#define DIR_DDR   DDRD
#define DIR_PORT  PORTD

#define DIR1_BIT  PD4
#define DIR2_BIT  PD5
#define DIR3_BIT  PD6
#define DIR4_BIT  PD7

/* Encoder GPIOs - confirm PCB connections */
#define ENC_DDR   DDRC
#define ENC_PIN   PINC

#define ENC1A_BIT PC0
#define ENC1B_BIT PC1
#define ENC2A_BIT PC2
#define ENC2B_BIT PC3

/* Acceleration/deceleration step */
#define RAMP_STEP 10

static const uint8_t dir_bit[4] = {
    DIR1_BIT,
    DIR2_BIT,
    DIR3_BIT,
    DIR4_BIT
};

/* Adjust after testing motor orientation */
static const int8_t motor_polarity[4] = {
    1, 1, 1, 1
};

static int8_t motor_now[4] = {0};
static int8_t motor_goal[4] = {0};

/* Encoder variables */
static volatile int32_t enc_count[2] = {0};

static volatile uint8_t enc_prev1;
static volatile uint8_t enc_prev2;

/* Quadrature decoder lookup table */
static const int8_t qdec[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

/* Limit speed to -100 ... +100 */
static int8_t limit_speed(int16_t speed) {
    if (speed > 100) return 100;
    if (speed < -100) return -100;
    return (int8_t)speed;
}

/* Output PWM to the selected motor */
static void motor_pwm(uint8_t motor, uint8_t duty) {

    /*
     * Disconnect PWM at zero duty so the
     * pin is guaranteed to stay LOW.
     */

    switch (motor) {

        case MOTOR_LEFT:
            OCR1A = duty;

            if (duty == 0) {
                TCCR1A &= ~(1 << COM1A1);
                PORTB &= ~(1 << PB1);
            } else {
                TCCR1A |= (1 << COM1A1);
            }
            break;

        case MOTOR_RIGHT:
            OCR1B = duty;

            if (duty == 0) {
                TCCR1A &= ~(1 << COM1B1);
                PORTB &= ~(1 << PB2);
            } else {
                TCCR1A |= (1 << COM1B1);
            }
            break;

        case MOTOR_ARM:
            OCR2A = duty;

            if (duty == 0) {
                TCCR2A &= ~(1 << COM2A1);
                PORTB &= ~(1 << PB3);
            } else {
                TCCR2A |= (1 << COM2A1);
            }
            break;

        case MOTOR_CONTAINER:
            OCR3A = duty;

            if (duty == 0) {
                TCCR3A &= ~(1 << COM3A1);
                PORTD &= ~(1 << PD0);
            } else {
                TCCR3A |= (1 << COM3A1);
            }
            break;
    }
}

/* Set motor speed immediately */
void motor_set(uint8_t motor, int8_t speed) {

    if (motor > 3) return;

    speed = limit_speed(speed);

    int8_t actual = speed * motor_polarity[motor];

    /* Brake before changing direction */
    if ((motor_now[motor] > 0 && speed < 0) ||
        (motor_now[motor] < 0 && speed > 0)) {

        motor_pwm(motor, 0);
        motor_now[motor] = 0;
        return;
    }

    /* Stop motor */
    if (speed == 0) {
        motor_pwm(motor, 0);
        motor_now[motor] = 0;
        return;
    }

    /* Motor direction */
    if (actual > 0) {
        DIR_PORT |= (1 << dir_bit[motor]);
    } else {
        DIR_PORT &= ~(1 << dir_bit[motor]);
    }

    /* Convert percentage to 8-bit PWM */
    uint8_t magnitude =
        (actual < 0) ? -actual : actual;

    uint8_t duty =
        ((uint16_t)magnitude * 255) / 100;

    motor_pwm(motor, duty);

    motor_now[motor] = speed;
}

/* Set desired speed */
void motor_go(uint8_t motor, int8_t speed) {

    if (motor > 3) return;

    motor_goal[motor] = limit_speed(speed);
}

/* Gradual acceleration and deceleration */
void motor_update(void) {

    for (uint8_t m = 0; m < 4; m++) {

        int8_t target = motor_goal[m];

        /* Ramp down to zero before reversing */
        if ((motor_now[m] > 0 && target < 0) ||
            (motor_now[m] < 0 && target > 0)) {

            target = 0;
        }

        int16_t diff = target - motor_now[m];

        if (diff > RAMP_STEP)
            diff = RAMP_STEP;

        if (diff < -RAMP_STEP)
            diff = -RAMP_STEP;

        if (diff != 0)
            motor_set(m, motor_now[m] + diff);
    }
}

/* Control both driving motors */
void drive(int8_t left, int8_t right) {

    motor_go(MOTOR_LEFT, left);
    motor_go(MOTOR_RIGHT, right);
}

/* Drive forward */
void drive_forward(int8_t speed) {

    speed = limit_speed(speed);

    if (speed < 0) speed = -speed;

    drive(speed, speed);
}

/* Drive backward */
void drive_backward(int8_t speed) {

    speed = limit_speed(speed);

    if (speed < 0) speed = -speed;

    drive(-speed, -speed);
}

/* Turn left */
void turn_left(int8_t speed) {

    speed = limit_speed(speed);

    if (speed < 0) speed = -speed;

    drive(speed / 2, speed);
}

/* Turn right */
void turn_right(int8_t speed) {

    speed = limit_speed(speed);

    if (speed < 0) speed = -speed;

    drive(speed, speed / 2);
}

/* Stop one motor */
void motor_stop(uint8_t motor) {

    if (motor > 3) return;

    motor_goal[motor] = 0;
    motor_set(motor, 0);
}

/* Stop all motors immediately */
void motor_stop_all(void) {

    for (uint8_t m = 0; m < 4; m++) {
        motor_stop(m);
    }
}

/* Limit unsigned actuator speeds */
static uint8_t actuator_speed(uint8_t speed) {

    return (speed > 100) ? 100 : speed;
}

/* Gripper arm */
void gripper_open(uint8_t speed) {

    motor_go(MOTOR_ARM, actuator_speed(speed));
}

void gripper_close(uint8_t speed) {

    motor_go(MOTOR_ARM, -actuator_speed(speed));
}

/* Container lifting mechanism */
void container_raise(uint8_t speed) {

    motor_go(MOTOR_CONTAINER, actuator_speed(speed));
}

void container_lower(uint8_t speed) {

    motor_go(MOTOR_CONTAINER, -actuator_speed(speed));
}

/* Read wheel encoder signals */
ISR(PCINT1_vect) {

    uint8_t p = ENC_PIN;

    uint8_t s1 =
        (((p >> ENC1A_BIT) & 1) << 1) |
         ((p >> ENC1B_BIT) & 1);

    uint8_t s2 =
        (((p >> ENC2A_BIT) & 1) << 1) |
         ((p >> ENC2B_BIT) & 1);

    enc_count[0] += qdec[(enc_prev1 << 2) | s1];
    enc_count[1] += qdec[(enc_prev2 << 2) | s2];

    enc_prev1 = s1;
    enc_prev2 = s2;
}

/* Read encoder atomically */
int32_t encoder_get(uint8_t wheel) {

    if (wheel > 1) return 0;

    uint8_t sreg = SREG;

    cli();

    int32_t value = enc_count[wheel];

    SREG = sreg;

    return value;
}

/* Reset wheel encoders */
void encoder_reset(void) {

    uint8_t sreg = SREG;

    cli();

    enc_count[0] = 0;
    enc_count[1] = 0;

    SREG = sreg;
}

/* Initialise motor module */
void motor_init(void) {

    /* Set initial output levels LOW */
    PORTB &= ~((1 << PB1) |
               (1 << PB2) |
               (1 << PB3));

    PORTD &= ~(1 << PD0);

    DIR_PORT &= ~((1 << DIR1_BIT) |
                  (1 << DIR2_BIT) |
                  (1 << DIR3_BIT) |
                  (1 << DIR4_BIT));

    /* Configure PWM output pins */
    DDRB |= (1 << PB1) |
            (1 << PB2) |
            (1 << PB3);

    DDRD |= (1 << PD0);

    /* Configure direction output pins */
    DIR_DDR |= (1 << DIR1_BIT) |
               (1 << DIR2_BIT) |
               (1 << DIR3_BIT) |
               (1 << DIR4_BIT);

    /* Timer 1: left and right wheel PWM */
    TCCR1A = (1 << WGM10);

    TCCR1B = (1 << WGM12) |
             (1 << CS11);

    /* Timer 2: gripper PWM */
    TCCR2A = (1 << WGM21) |
             (1 << WGM20);

    TCCR2B = (1 << CS21);

    /* Timer 3: container PWM */
    TCCR3A = (1 << WGM30);

    TCCR3B = (1 << WGM32) |
             (1 << CS31);

    /* Stop all motors initially */
    motor_stop_all();

    /* Configure encoder pins as inputs */
    ENC_DDR &= ~((1 << ENC1A_BIT) |
                 (1 << ENC1B_BIT) |
                 (1 << ENC2A_BIT) |
                 (1 << ENC2B_BIT));

    /* Read initial encoder states */
    uint8_t p = ENC_PIN;

    enc_prev1 =
        (((p >> ENC1A_BIT) & 1) << 1) |
         ((p >> ENC1B_BIT) & 1);

    enc_prev2 =
        (((p >> ENC2A_BIT) & 1) << 1) |
         ((p >> ENC2B_BIT) & 1);

    /* Enable encoder pin-change interrupts */
    PCMSK1 |= (1 << ENC1A_BIT) |
              (1 << ENC1B_BIT) |
              (1 << ENC2A_BIT) |
              (1 << ENC2B_BIT);

    PCIFR = (1 << PCIF1);
    PCICR |= (1 << PCIE1);

    sei();
<<<<<<< Updated upstream
}
=======
}
*/


#include "motor.h"
#include <avr/io.h>
#include <avr/interrupt.h>

// ATmega328PB pin mapping, taken from the PCB file Hovedprint_V6
// (ATmega2560 pins in brackets)

// Motor direction pins (GPIO1-GPIO4 -> TB6612FNG sockets J8/J9, inverted copy via 74HC04)
#define DIR_DDR  DDRC
#define DIR_PORT PORTC

#define DIR1_BIT PC0  // GPIO1, left motor      (was PA0 / D22)
#define DIR2_BIT PC1  // GPIO2, right motor     (was PA1 / D23)
#define DIR3_BIT PC2  // GPIO3, gripper motor   (was PA2 / D24)
#define DIR4_BIT PC3  // GPIO4, container motor (was PA3 / D25)

// Wheel encoder pins (through 1k/2k dividers on the PCB)
// The four signals are on three different ports, so each has its own PIN/PORT/DDR register
#define ENC1A_PIN  PINC
#define ENC1A_PORT PORTC
#define ENC1A_DDR  DDRC
#define ENC1A_BIT  PC4  // GPIO6, J1 pin 5 (was PB3 / D50)

#define ENC1B_PIN  PINC
#define ENC1B_PORT PORTC
#define ENC1B_DDR  DDRC
#define ENC1B_BIT  PC5  // GPIO5, J1 pin 6 (was PB2 / D51)

#define ENC2A_PIN  PIND
#define ENC2A_PORT PORTD
#define ENC2A_DDR  DDRD
#define ENC2A_BIT  PD2  // GPIO8, J2 pin 5 (was PB1 / D52)

#define ENC2B_PIN  PINB
#define ENC2B_PORT PORTB
#define ENC2B_DDR  DDRB
#define ENC2B_BIT  PB0  // GPIO7, J2 pin 6 (was PB0 / D53)

// Change in motor power per update
#define POWER_STEP 10

// Direction pin for each motor
static const uint8_t direction_pins[4] = {
    DIR1_BIT,
    DIR2_BIT,
    DIR3_BIT,
    DIR4_BIT
};

// Change to -1 if a motor rotates the wrong way
static const int8_t motor_polarity[4] = {
    1, 1, 1, 1
};

// Current and desired motor power
static int8_t current_power[4] = {0};
static int8_t target_power[4] = {0};

// Store wheel rotation counts
static volatile int32_t rotation_count[2] = {0};

// Previous encoder signals
static volatile uint8_t previous_left_state;
static volatile uint8_t previous_right_state;

// Table for detecting wheel rotation direction
static const int8_t encoder_table[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};


// Keep motor power between -100 and 100
static int8_t limit_motor_power(int16_t power) {

    if (power > 100)
        return 100;

    if (power < -100)
        return -100;

    return (int8_t)power;
}


// Convert motor power to a positive value
static int8_t positive_motor_power(int16_t power) {

    power = limit_motor_power(power);

    if (power < 0)
        power = -power;

    return power;
}


// Send PWM to the selected motor
static void set_motor_pwm(uint8_t motor,
                          uint8_t pwm_value) {

    switch (motor) {

        // Left motor - PB1 / OC1A (was D11 / PB5)
        case MOTOR_LEFT:

            OCR1A = pwm_value;

            if (pwm_value == 0) {

                TCCR1A &= ~(1 << COM1A1);
                PORTB &= ~(1 << PB1);

            } else {

                TCCR1A |= (1 << COM1A1);
            }

            break;


        // Right motor - PB2 / OC1B (was D12 / PB6)
        case MOTOR_RIGHT:

            OCR1B = pwm_value;

            if (pwm_value == 0) {

                TCCR1A &= ~(1 << COM1B1);
                PORTB &= ~(1 << PB2);

            } else {

                TCCR1A |= (1 << COM1B1);
            }

            break;


        // Gripper motor - PD5 / OC0B (was D4 / PG5)
        case MOTOR_ARM:

            OCR0B = pwm_value;

            if (pwm_value == 0) {

                TCCR0A &= ~(1 << COM0B1);
                PORTD &= ~(1 << PD5);

            } else {

                TCCR0A |= (1 << COM0B1);
            }

            break;


        // Container motor - PD3 / OC2B (was D9 / PH6)
        case MOTOR_CONTAINER:

            OCR2B = pwm_value;

            if (pwm_value == 0) {

                TCCR2A &= ~(1 << COM2B1);
                PORTD &= ~(1 << PD3);

            } else {

                TCCR2A |= (1 << COM2B1);
            }

            break;
    }
}


// Apply motor direction and power
static void apply_motor_power(uint8_t motor,
                              int8_t power) {

    power = limit_motor_power(power);

    // Stop the motor if power is zero
    if (power == 0) {

        set_motor_pwm(motor, 0);
        current_power[motor] = 0;

        return;
    }

    // Correct the motor rotation direction
    int8_t adjusted_power =
        power * motor_polarity[motor];

    // Set motor direction
    if (adjusted_power > 0) {

        DIR_PORT |= (1 << direction_pins[motor]);

    } else {

        DIR_PORT &= ~(1 << direction_pins[motor]);
    }

    // Get the positive power value
    uint8_t power_magnitude =
        (adjusted_power < 0) ?
        -adjusted_power : adjusted_power;

    // Convert percentage into a PWM value
    uint8_t pwm_value =
        ((uint16_t)power_magnitude * 255) / 100;

    // Send PWM to the motor
    set_motor_pwm(motor, pwm_value);

    // Save the current motor power
    current_power[motor] = power;
}


// Set the desired motor power
void set_target_power(uint8_t motor, int8_t power) {

    // Check that the motor number is valid
    if (motor > 3)
        return;

    target_power[motor] = limit_motor_power(power);
}


// Gradually increase or decrease motor power
void update_motor_power(void) {

    for (uint8_t motor = 0; motor < 4; motor++) {

        int8_t target = target_power[motor];

        // Reduce power to zero before reversing
        if ((current_power[motor] > 0 && target < 0) ||
            (current_power[motor] < 0 && target > 0)) {

            target = 0;
        }

        // Calculate the difference in power
        int16_t difference =
            target - current_power[motor];

        // Limit acceleration
        if (difference > POWER_STEP)
            difference = POWER_STEP;

        // Limit deceleration
        if (difference < -POWER_STEP)
            difference = -POWER_STEP;

        // Apply the new motor power
        if (difference != 0) {

            apply_motor_power(
                motor,
                current_power[motor] + difference
            );
        }
    }
}


// Control both driving motors
void drive_vehicle(int8_t left, int8_t right) {

    set_target_power(MOTOR_LEFT, left);
    set_target_power(MOTOR_RIGHT, right);
}


// Drive forward
void drive_forward(int8_t power) {

    power = positive_motor_power(power);

    drive_vehicle(power, power);
}


// Drive backward
void drive_backward(int8_t power) {

    power = positive_motor_power(power);

    drive_vehicle(-power, -power);
}


// Turn left
void turn_left(int8_t power) {

    steer_vehicle(power, -50);
}


// Turn right
void turn_right(int8_t power) {

    steer_vehicle(power, 50);
}


// Turn with different sharpness
void steer_vehicle(int8_t power, int8_t steering) {

    power = positive_motor_power(power);

    steering = limit_motor_power(steering);

    int8_t left = power;
    int8_t right = power;

    // Reduce left motor power to turn left
    if (steering < 0) {

        left = ((int16_t)power *
                (100 + steering)) / 100;
    }

    // Reduce right motor power to turn right
    else if (steering > 0) {

        right = ((int16_t)power *
                 (100 - steering)) / 100;
    }

    drive_vehicle(left, right);
}


// Gradually slow down the vehicle
void drive_decelerate(void) {

    drive_vehicle(0, 0);
}


// Stop both driving motors immediately
void stop_vehicle(void) {

    stop_motor(MOTOR_LEFT);
    stop_motor(MOTOR_RIGHT);
}


// Stop one motor immediately
void stop_motor(uint8_t motor) {

    if (motor > 3)
        return;

    target_power[motor] = 0;

    apply_motor_power(motor, 0);
}


// Stop all four motors
void stop_all_motors(void) {

    for (uint8_t motor = 0; motor < 4; motor++) {

        stop_motor(motor);
    }
}


// Open the gripper
void gripper_open(uint8_t power) {

    set_target_power(
        MOTOR_ARM,
        positive_motor_power(power)
    );
}


// Close the gripper
void gripper_close(uint8_t power) {

    set_target_power(
        MOTOR_ARM,
        -positive_motor_power(power)
    );
}


// Raise the waste container
void container_raise(uint8_t power) {

    set_target_power(
        MOTOR_CONTAINER,
        positive_motor_power(power)
    );
}


// Lower the waste container
void container_lower(uint8_t power) {

    set_target_power(
        MOTOR_CONTAINER,
        -positive_motor_power(power)
    );
}


// Detect changes in the wheel encoder signals
// (PB0 -> PCINT0_vect, PC4/PC5 -> PCINT1_vect, PD2 -> PCINT2_vect; all three run this code)
ISR(PCINT0_vect) {

    // Read left encoder signals
    uint8_t left_state =
        (((ENC1A_PIN >> ENC1A_BIT) & 1) << 1) |
         ((ENC1B_PIN >> ENC1B_BIT) & 1);

    // Read right encoder signals
    uint8_t right_state =
        (((ENC2A_PIN >> ENC2A_BIT) & 1) << 1) |
         ((ENC2B_PIN >> ENC2B_BIT) & 1);

    // Update wheel rotation counts
    rotation_count[0] +=
        encoder_table[
            (previous_left_state << 2) | left_state
        ];

    rotation_count[1] +=
        encoder_table[
            (previous_right_state << 2) | right_state
        ];

    // Save the current encoder signals
    previous_left_state = left_state;
    previous_right_state = right_state;
}

// The other two pin-change interrupts run the same code as PCINT0_vect
ISR(PCINT1_vect, ISR_ALIASOF(PCINT0_vect));
ISR(PCINT2_vect, ISR_ALIASOF(PCINT0_vect));


// Read the rotation count of a wheel
int32_t read_encoder(uint8_t wheel) {

    if (wheel > 1)
        return 0;

    // Save interrupt settings
    uint8_t interrupt_state = SREG;

    // Prevent changes while reading the count
    cli();

    int32_t value = rotation_count[wheel];

    // Restore interrupt settings
    SREG = interrupt_state;

    return value;
}


// Reset both wheel rotation counts
void reset_encoders(void) {

    uint8_t interrupt_state = SREG;

    cli();

    rotation_count[0] = 0;
    rotation_count[1] = 0;

    SREG = interrupt_state;
}


// Set up all motors and encoders
void motor_setup(void) {

    // Set PWM pins LOW
    PORTB &= ~((1 << PB1) | (1 << PB2));
    PORTD &= ~(1 << PD5);
    PORTD &= ~(1 << PD3);

    // Set direction pins LOW
    DIR_PORT &= ~((1 << DIR1_BIT) |
                  (1 << DIR2_BIT) |
                  (1 << DIR3_BIT) |
                  (1 << DIR4_BIT));

    // Configure PWM pins as outputs
    DDRB |= (1 << PB1) | (1 << PB2);
    DDRD |= (1 << PD5);
    DDRD |= (1 << PD3);

    // Configure direction pins as outputs
    DIR_DDR |= (1 << DIR1_BIT) |
               (1 << DIR2_BIT) |
               (1 << DIR3_BIT) |
               (1 << DIR4_BIT);

    // Timer 1 for the driving motors
    TCCR1A = (1 << WGM10);

    TCCR1B = (1 << WGM12) |
             (1 << CS11);

    // Timer 0 for the gripper motor
    TCCR0A = (1 << WGM00) |
             (1 << WGM01);

    TCCR0B = (1 << CS01);

    // Timer 2 for the container motor
    TCCR2A = (1 << WGM20) |
             (1 << WGM21);

    TCCR2B = (1 << CS21);

    // Make sure all motors are stopped
    stop_all_motors();

    // Configure encoder pins as inputs
    ENC1A_DDR &= ~(1 << ENC1A_BIT);
    ENC1B_DDR &= ~(1 << ENC1B_BIT);
    ENC2A_DDR &= ~(1 << ENC2A_BIT);
    ENC2B_DDR &= ~(1 << ENC2B_BIT);

    // Enable pull-ups on encoder inputs
    ENC1A_PORT |= (1 << ENC1A_BIT);
    ENC1B_PORT |= (1 << ENC1B_BIT);
    ENC2A_PORT |= (1 << ENC2A_BIT);
    ENC2B_PORT |= (1 << ENC2B_BIT);

    // Read the starting encoder signals
    previous_left_state =
        (((ENC1A_PIN >> ENC1A_BIT) & 1) << 1) |
         ((ENC1B_PIN >> ENC1B_BIT) & 1);

    previous_right_state =
        (((ENC2A_PIN >> ENC2A_BIT) & 1) << 1) |
         ((ENC2B_PIN >> ENC2B_BIT) & 1);

    reset_encoders();

    // Enable encoder pin-change interrupts
    PCMSK1 |= (1 << PCINT12) |   // PC4, left A
              (1 << PCINT13);    // PC5, left B
    PCMSK2 |= (1 << PCINT18);    // PD2, right A
    PCMSK0 |= (1 << PCINT0);     // PB0, right B

    // Clear previous interrupt flags
    PCIFR = (1 << PCIF0) | (1 << PCIF1) | (1 << PCIF2);

    // Enable encoder interrupts
    PCICR |= (1 << PCIE0) | (1 << PCIE1) | (1 << PCIE2);

    // Enable interrupts
    sei();
}
>>>>>>> Stashed changes
