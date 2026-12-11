#ifndef F_CPU
#define F_CPU 8000000UL
#endif

#include <avr/io.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include <stdint.h>

#include "motor.h"
#include "encoder.h"
#include "communication.h"
#include "I2C.h"
#include "multiplexer.h"
#include "colorSensor.h"
#include "ultrasonicSensor.h"
#include "ultrasonicSensor2.h"


// ============================================================
// 1. DRIVING SETTINGS
// ============================================================

// Working line following - unchanged

#define LOOP_MS                 20

#define BASE_POWER              22
#define STEER_POWER             12
#define RECOVERY_POWER          35
#define SLOW_RECOVERY_POWER     22

#define LINE_SIDE                1

// Weight compensation

#define LEFT_TRIM                5
#define RIGHT_TRIM              -3

// Slow driving

#define APPROACH_POWER          18
#define CREEP_POWER             14

// Object detection

#define SLOW_DISTANCE_CM        20
#define STOP_DISTANCE_CM         7

// Line recovery

#define LINE_RECOVERY_MS       150
#define LOST_LINE_MS         12000

// Ultrasonic sensor timing

#define DISTANCE_PERIOD_MS     150
#define DISTANCE_WAIT_MS       120
#define DISTANCE_STALE_MS      300

#define ROUTE_TIMEOUT_MS    120000


// ============================================================
// 2. RED LINE AND CONTAINER SETTINGS
// ============================================================

// Continue driving for 2 seconds after detecting red

#define RED_DRIVE_MS          2000

// Wait for the wheels to stop before lifting

#define STOP_WAIT_MS           200

// Additional red detection sensitivity
// Red must be 1.25 times stronger than green and blue

#define RED_RATIO_PERCENT      125

// Container motor power

#define CONTAINER_POWER         65

// Change to -1 if the container moves the wrong way

#define CONTAINER_DIRECTION      1

// Container movement durations

#define CONTAINER_UP_MS       1500
#define CONTAINER_WAIT_MS     1000
#define CONTAINER_DOWN_MS     1500

#define CONTAINER_CHECK_LOOPS   50


// ============================================================
// 3. WEBSITE STATES
// ============================================================

#define STATE_STANDBY       0
#define STATE_TO_PICKUP     1
#define STATE_PICKUP        2
#define STATE_TO_DROPOFF    3
#define STATE_DROPOFF       4


// ============================================================
// 4. ROBOT PHASES
// ============================================================

enum Phase {

    PH_IDLE,
    PH_FOLLOW,
    PH_RED_DRIVE,
    PH_STOP,
    PH_CONTAINER_UP,
    PH_CONTAINER_WAIT,
    PH_CONTAINER_DOWN,
    PH_FINISHED,
    PH_FAULT

};

static Phase phase = PH_IDLE;


// ============================================================
// 5. VARIABLES
// ============================================================

// Robot status

static bool wheels_moving = false;
static bool was_paused = true;
static bool green_detected = false;

// Timing

static uint32_t phase_start = 0;
static uint32_t route_start = 0;
static uint32_t last_tape = 0;
static uint32_t pause_start = 0;

// Fault information

static uint8_t fault_reason = 0;
static uint32_t fault_start = 0;

// Distance sensor

static float front_distance = -1;

static bool distance_ready = false;
static bool front_pending = false;
static bool front_discard = false;

static uint32_t front_started = 0;
static uint32_t front_received = 0;
static uint32_t last_distance = 0;


// ============================================================
// 6. TIMER
// ============================================================

// Timer4 runs at 8 MHz / 1024

#define MS_TICKS(ms) \
    ((uint32_t)(ms) * 125UL / 16UL)


static void timer_setup(void) {

    TCCR4A = 0;
    TCCR4B = 0;

    TCNT4 = 0;

    TCCR4B = (1 << CS42) | (1 << CS40);
}


// Get the current time

static uint32_t current_time(void) {

    static uint16_t previous = 0;
    static uint32_t total = 0;

    uint16_t current = TCNT4;

    total += (uint16_t)(current - previous);

    previous = current;

    return total;
}


// Change the robot's phase

static void go_to(Phase next_phase) {

    phase = next_phase;

    phase_start = current_time();
}


// Check whether the required time has passed

static bool phase_time_passed(uint32_t milliseconds) {

    return current_time() - phase_start
           >= MS_TICKS(milliseconds);
}


// ============================================================
// 7. MOTOR CONTROL
// ============================================================

// Control the left and right wheels

static void drive(int8_t left, int8_t right) {

    motor_power(MOTOR_LEFT, left);
    motor_power(MOTOR_RIGHT, right);

    wheels_moving = (left != 0 || right != 0);
}


// Stop every motor

static void stop_robot(void) {

    stop_all_motors();

    wheels_moving = false;
}


// Stop if something goes wrong

static void fault_stop(uint8_t reason) {

    stop_robot();

    fault_reason = reason;

    fault_start = current_time();

    go_to(PH_FAULT);
}


// Check whether the robot is in a driving phase

static bool driving_phase(void) {

    return phase == PH_FOLLOW ||
           phase == PH_RED_DRIVE;
}


// ============================================================
// 8. COLOUR DETECTION
// ============================================================

// All three colours are part of the track

static bool tape_seen(Color seen) {

    return seen == BLUE ||
           seen == GREEN ||
           seen == RED;
}


// Improved red detection
// This does not change the normal line-following colours.

static bool red_detected(Color seen) {

    // Normal red detection

    if (seen == RED)
        return true;


    // Only use the extra sensitive red detection
    // after green has been detected.

    if (!green_detected || seen != UNKNOWN)
        return false;


    // Read the actual colour values

    uint16_t values[4];

    read_color_data(values);

    uint16_t red = values[1];
    uint16_t green = values[2];
    uint16_t blue = values[3];


    // Ignore very weak colour readings

    if (red < 100)
        return false;


    // Check whether red is stronger than both other colours

    if (100UL * red > RED_RATIO_PERCENT * 1UL * green &&
        100UL * red > RED_RATIO_PERCENT * 1UL * blue) {

        return true;
    }

    return false;
}


// ============================================================
// 9. LINE RECOVERY - UNCHANGED
// ============================================================

static void recover_line(int8_t base) {

    uint32_t lost_time =
        current_time() - last_tape;

    uint32_t search_time =
        lost_time - MS_TICKS(LINE_RECOVERY_MS);

    int8_t power = RECOVERY_POWER;


    // Use less power when driving slowly

    if (base <= CREEP_POWER) {

        power = SLOW_RECOVERY_POWER;
    }

    int8_t direction = LINE_SIDE;


    // First search towards the expected line

    if (search_time < MS_TICKS(500)) {

        direction = LINE_SIDE;
    }


    // Then search in the opposite direction

    else if (search_time < MS_TICKS(1500)) {

        direction = -LINE_SIDE;
    }


    // Alternate until the line is found

    else {

        uint32_t search_step =
            (search_time - MS_TICKS(1500))
            / MS_TICKS(1200);

        if (search_step % 2 == 0) {

            direction = LINE_SIDE;

        } else {

            direction = -LINE_SIDE;
        }
    }


    // Stop briefly before reversing direction

    static int8_t previous_direction = 0;
    static uint32_t turn_stop_at = 0;

    if (previous_direction != direction) {

        drive(0, 0);

        previous_direction = direction;

        turn_stop_at = current_time();

        return;
    }


    if (current_time() - turn_stop_at < MS_TICKS(100)) {

        drive(0, 0);

        return;
    }


    // Rotate to find the line

    drive(
        power * direction,
        -power * direction
    );
}


// ============================================================
// 10. LINE FOLLOWING - UNCHANGED
// ============================================================

static void follow_line(int8_t base, Color seen) {

    bool on_tape = tape_seen(seen);

    uint32_t lost_time =
        current_time() - last_tape;


    // Search for the line if lost

    if (!on_tape &&
        lost_time >= MS_TICKS(LINE_RECOVERY_MS)) {

        recover_line(base);

        return;
    }


    // Steering strength

    int16_t steering = STEER_POWER;

    if (base <= CREEP_POWER) {

        steering = 8;
    }


    // Determine steering direction

    int16_t correction;

    if (on_tape) {

        correction = -steering * LINE_SIDE;

    } else {

        correction = steering * LINE_SIDE;
    }


    // Compensate for weight distribution

    int16_t left =
        base + correction + LEFT_TRIM;

    int16_t right =
        base - correction + RIGHT_TRIM;


    // Prevent backwards driving

    if (left < 0)
        left = 0;

    if (right < 0)
        right = 0;


    // Limit motor power

    if (left > 100)
        left = 100;

    if (right > 100)
        right = 100;


    drive((int8_t)left, (int8_t)right);
}


// ============================================================
// 11. DISTANCE CHECKING
// ============================================================

static bool valid_distance(float cm) {

    return cm > 0 && cm < 799;
}


// Assumed no-object reading from ultrasonic sensor

static bool no_object(float cm) {

    return cm >= 799 && cm <= 800;
}


// Check whether an object is nearby

static bool object_within(float cm) {

    return distance_ready &&
           valid_distance(front_distance) &&
           front_distance <= cm;
}


// Reduce power near objects

static int8_t approach_speed(void) {

    if (object_within(12))
        return CREEP_POWER;

    return APPROACH_POWER;
}


// Reset the distance measurement

static void reset_front_measurement(void) {

    distance_ready = false;

    if (front_pending)
        front_discard = true;
}


// ============================================================
// 12. FRONT ULTRASONIC SENSOR
// ============================================================

// Non-blocking measurement.
// The robot can follow the line while measuring distance.

static void update_distance(void) {

    uint32_t now = current_time();


    // Read completed measurement

    if (front_pending) {

        if (now - front_started <
            MS_TICKS(DISTANCE_WAIT_MS)) {

            return;
        }


        select_channel(ULTRASONIC_SENSOR_CHANNEL);

        i2c_start();

        i2c_write((ULTRASONIC_ADDRESS << 1) | 1);

        uint8_t high = i2c_read(1);
        uint8_t middle = i2c_read(1);
        uint8_t low = i2c_read(0);

        i2c_stop();

        close_channels();


        // Combine the three bytes

        uint32_t raw_distance =

            ((uint32_t)high << 16) |
            ((uint32_t)middle << 8) |
            low;


        // Convert to centimetres

        if (!front_discard) {

            front_distance =
                raw_distance / 10000.0f;

            distance_ready = true;

            front_received = current_time();
        }

        front_pending = false;
        front_discard = false;

        return;
    }


    // Start new measurement

    if (!distance_ready ||
        now - last_distance >=
            MS_TICKS(DISTANCE_PERIOD_MS)) {

        select_channel(ULTRASONIC_SENSOR_CHANNEL);

        i2c_start();

        i2c_write(ULTRASONIC_ADDRESS << 1);

        i2c_write(0x01);

        i2c_stop();

        close_channels();

        front_started = current_time();

        last_distance = front_started;

        front_pending = true;
    }
}


// ============================================================
// 13. DRIVE ALONG THE ROUTE
// ============================================================

static void follow_route(void) {


    // Stop exactly when the red countdown is finished

    if (phase == PH_RED_DRIVE &&
        phase_time_passed(RED_DRIVE_MS)) {

        stop_robot();

        reset_front_measurement();

        go_to(PH_STOP);

        return;
    }


    // Measure distance

    update_distance();


    // Check website Stop

    if (comm_motors_blocked()) {

        stop_robot();

        return;
    }


    // Wait until the first measurement is ready

    if (!distance_ready) {

        drive(0, 0);

        return;
    }


    // Stop if the measurement is too old

    if (current_time() - front_received >=
        MS_TICKS(DISTANCE_STALE_MS)) {

        fault_stop(1);

        return;
    }


    // Stop if the measurement is invalid

    if (!valid_distance(front_distance) &&
        !no_object(front_distance)) {

        fault_stop(1);

        return;
    }


    // Stop if an object is too close

    if (object_within(STOP_DISTANCE_CM)) {

        fault_stop(3);

        return;
    }


    // Read the colour underneath the robot

    Color seen = detect_color();

    if (comm_motors_blocked()) {

        stop_robot();

        return;
    }


    // Remember when the line was last detected

    if (tape_seen(seen)) {

        last_tape = current_time();
    }


    // ========================================================
    // GREEN LINE
    // ========================================================

    if (seen == GREEN) {

        green_detected = true;


        // Broken gripper is disabled

        motor_power(MOTOR_ARM, 0);


        // Simulate pickup for the website

        if (comm_get_state() == STATE_TO_PICKUP) {

            comm_gripper_activated();
        }
    }


    // ========================================================
    // RED LINE
    // ========================================================

    // Only start the countdown ONCE

    if (phase == PH_FOLLOW &&
        red_detected(seen)) {


        // Advance the website if green was missed

        if (comm_get_state() == STATE_TO_PICKUP) {

            comm_gripper_activated();
        }


        // Start the two-second countdown

        go_to(PH_RED_DRIVE);
    }


    // Stop if the two-second countdown has finished

    if (phase == PH_RED_DRIVE &&
        phase_time_passed(RED_DRIVE_MS)) {

        stop_robot();

        reset_front_measurement();

        go_to(PH_STOP);

        return;
    }


    // Stop only if line recovery fails for 12 seconds

    if (current_time() - last_tape >=
        MS_TICKS(LOST_LINE_MS)) {

        fault_stop(2);

        return;
    }


    // ========================================================
    // CONTINUE FOLLOWING THE LINE
    // ========================================================

    if (object_within(SLOW_DISTANCE_CM)) {

        follow_line(approach_speed(), seen);

    } else if (seen == GREEN) {

        follow_line(APPROACH_POWER, seen);

    } else {

        follow_line(BASE_POWER, seen);
    }
}


// ============================================================
// 14. MAIN ROBOT LOGIC
// ============================================================

static void drive_step(void) {

    uint32_t now = current_time();


    // Always keep the broken gripper switched off

    motor_power(MOTOR_ARM, 0);


    // Fault protection

    if (phase == PH_FAULT) {

        stop_robot();

        return;
    }


    // Website Stop

    if (comm_motors_blocked()) {

        stop_robot();

        if (!was_paused) {

            pause_start = now;

            reset_front_measurement();
        }

        was_paused = true;

        return;
    }


    // Website Start or resume

    if (was_paused) {

        uint32_t pause_duration =
            now - pause_start;

        route_start += pause_duration;

        phase_start += pause_duration;

        last_tape = now;

        reset_front_measurement();

        was_paused = false;
    }


    // Maximum route duration

    if (phase != PH_IDLE &&
        phase != PH_FINISHED &&
        now - route_start >= MS_TICKS(ROUTE_TIMEOUT_MS)) {

        fault_stop(5);

        return;
    }


    switch (phase) {


    // ========================================================
    // PHASE 1: WAIT FOR START
    // ========================================================

    case PH_IDLE:

        stop_robot();

        if (comm_get_state() == STATE_TO_PICKUP) {

            route_start = now;

            last_tape = now;

            green_detected = false;

            fault_reason = 0;

            reset_front_measurement();

            go_to(PH_FOLLOW);
        }

        break;


    // ========================================================
    // PHASE 2: FOLLOW THE LINE
    // ========================================================

    case PH_FOLLOW:

        follow_route();

        break;


    // ========================================================
    // PHASE 3: DRIVE FOR TWO SECONDS AFTER RED
    // ========================================================

    case PH_RED_DRIVE:

        follow_route();

        break;


    // ========================================================
    // PHASE 4: STOP THE CAR
    // ========================================================

    case PH_STOP:

        stop_robot();


        // Wait 200 ms for the wheels to stop

        if (phase_time_passed(STOP_WAIT_MS)) {

            go_to(PH_CONTAINER_UP);
        }

        break;


    // ========================================================
    // PHASE 5: LIFT THE CONTAINER
    // ========================================================

    case PH_CONTAINER_UP:

        // Wheels remain stopped

        drive(0, 0);


        // Lift the container for 1.5 seconds

        if (!phase_time_passed(CONTAINER_UP_MS)) {

            motor_power(
                MOTOR_CONTAINER,
                CONTAINER_POWER * CONTAINER_DIRECTION
            );

        } else {

            motor_power(MOTOR_CONTAINER, 0);

            go_to(PH_CONTAINER_WAIT);
        }

        break;


    // ========================================================
    // PHASE 6: WAIT FOR THE TRASH TO FALL OUT
    // ========================================================

    case PH_CONTAINER_WAIT:

        stop_robot();


        // Wait for one second

        if (phase_time_passed(CONTAINER_WAIT_MS)) {

            go_to(PH_CONTAINER_DOWN);
        }

        break;


    // ========================================================
    // PHASE 7: LOWER THE CONTAINER
    // ========================================================

    case PH_CONTAINER_DOWN:

        drive(0, 0);


        // Reverse the container motor

        if (!phase_time_passed(CONTAINER_DOWN_MS)) {

            motor_power(
                MOTOR_CONTAINER,
                -CONTAINER_POWER * CONTAINER_DIRECTION
            );

        } else {

            motor_power(MOTOR_CONTAINER, 0);

            // Tell website the delivery sequence is complete

            comm_dropoff_activated();

            go_to(PH_FINISHED);
        }

        break;


    // ========================================================
    // PHASE 8: FINISHED
    // ========================================================

    case PH_FINISHED:

        stop_robot();


        // Retry delivery notification if required

        if (comm_get_state() == STATE_TO_DROPOFF) {

            comm_dropoff_activated();
        }


        // New route requested

        else if (comm_get_state() == STATE_TO_PICKUP) {

            go_to(PH_IDLE);
        }

        break;


    // ========================================================
    // PHASE 9: FAULT
    // ========================================================

    case PH_FAULT:

        stop_robot();

        break;
    }
}


// ============================================================
// 15. FRONT AND REAR LIGHTS
// ============================================================

static void update_lights(void) {


    // Fault indication

    if (phase == PH_FAULT) {

        uint32_t cycle =
            (current_time() - fault_start) % MS_TICKS(4000);

        bool blink =
            cycle / MS_TICKS(400) < fault_reason &&
            cycle % MS_TICKS(400) < MS_TICKS(200);

        PORTD |= (1 << PD6);

        if (blink)
            PORTD |= (1 << PD7);
        else
            PORTD &= ~(1 << PD7);
    }


    // Both LEDs ON when red has been detected

    else if (phase == PH_RED_DRIVE &&
             !comm_motors_blocked()) {

        PORTD |= (1 << PD7);
        PORTD |= (1 << PD6);
    }


    // Blink front LED while operating the container

    else if ((phase == PH_CONTAINER_UP ||
              phase == PH_CONTAINER_DOWN) &&
             !comm_motors_blocked()) {

        PORTD |= (1 << PD6);

        if (current_time() % MS_TICKS(500) < MS_TICKS(250)) {

            PORTD |= (1 << PD7);

        } else {

            PORTD &= ~(1 << PD7);
        }
    }


    // Normal driving

    else if (wheels_moving &&
             !comm_motors_blocked()) {

        PORTD |= (1 << PD7);
        PORTD &= ~(1 << PD6);
    }


    // Robot stopped

    else {

        PORTD &= ~(1 << PD7);
        PORTD |= (1 << PD6);
    }
}


// ============================================================
// 16. CONTAINER DISTANCE SENSOR
// ============================================================

static void check_container(void) {

    static uint8_t container_timer = 0;


    // Only measure when stationary

    bool standing =

        comm_motors_blocked() ||
        phase == PH_IDLE ||
        phase == PH_FINISHED;


    if (!standing ||
        phase == PH_FAULT ||
        front_pending) {

        container_timer = 0;

        return;
    }


    container_timer++;


    // Measure approximately once per second

    if (container_timer >= CONTAINER_CHECK_LOOPS) {

        container_timer = 0;

        float cm = measure_distance2_cm();


        // Invalid measurement

        if (!valid_distance(cm)) {

            comm_container_reading(-1);
        }


        // Container full

        else if (cm <= FULL_THRESHOLD_CM) {

            comm_container_reading(1);
        }


        // Container not full

        else {

            comm_container_reading(0);
        }
    }
}


// ============================================================
// 17. MAIN PROGRAM
// ============================================================

int main(void) {

    // Disable previous watchdog

    MCUSR = 0;

    wdt_disable();


    // Set up motors and encoders

    motor_setup();

    encoder_setup();


    // Set up timer

    timer_setup();


    // Set up website communication

    comm_init();


    // Set up front and rear LEDs

    DDRD |= (1 << PD7) | (1 << PD6);

    PORTD &= ~((1 << PD7) | (1 << PD6));


    // Enable watchdog

    wdt_enable(WDTO_1S);


    // Set up sensors

    i2c_setup();

    multiplexer_setup();

    wdt_reset();

    colorSensor_setup();

    wdt_reset();


    // Main loop

    while (1) {

        wdt_reset();


        // Control robot

        drive_step();


        // Control lights

        update_lights();


        // Finish old ultrasonic measurements when stopped

        if (!driving_phase() ||
            comm_motors_blocked()) {

            if (front_pending &&
                phase != PH_FAULT) {

                front_discard = true;

                update_distance();
            }
        }


        // Check container contents

        check_container();


        // Wait before repeating

        _delay_ms(LOOP_MS);
    }
}
