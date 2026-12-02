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
}