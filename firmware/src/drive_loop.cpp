// drive_loop.cpp: the car's main program (TrashWagon, ATmega328PB on our PCB)
//
// What it does:
//   Start on the website -> the car follows the BLUE tape by its colour (sensor on the LEFT edge
//   of the tape; the old start sweep is switched off) to the GREEN marker, stops and opens the gripper, then drives on slowly and
//   looks for the trash with the front ultrasonic sensor. At the trash the arm runs through
//   pickup_steps[] (close, wait, open, close again), then the car follows the line to the RED marker,
//   tips the container, and the route is finished (Standby).
//   Stop on the website -> everything stops; Start continues where the car was.
//
// It only USES the group's existing functions (motor.h, colorSensor.h, ultrasonicSensor.h,
// ultrasonicSensor2.h, multiplexer.h, I2C.h) and the comm module (communication.h). It replaces the test
// program in main.cpp, so main.cpp must NOT be in the same build.

#ifndef F_CPU
#define F_CPU 8000000UL                 // ATmega328PB on our PCB: 8 MHz resonator
#endif

#include <avr/io.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include <stdint.h>

#include "motor.h"
#include "communication.h"
#include "I2C.h"
#include "multiplexer.h"
#include "colorSensor.h"
#include "ultrasonicSensor.h"     // front sensor: finds the trash after the green marker
#include "ultrasonicSensor2.h"    // container sensor: is the container full?


// =====================================================================================
// SETTINGS TO TUNE ON THE TRACK (everything you may need to change is here)
// =====================================================================================

#define LOOP_MS            20     // one loop turn every 20 ms

// Line following
#define BASE_POWER         30     // % forward power while following the line (slow = safer)
// NO TURNING (straight test): steering settings switched off
// #define STEER_GAIN         25     // % extra power on one wheel / less on the other at full error
// #define STEER_SIGN         1      // 1 = follow the LEFT edge of a DARK line on a light floor.
//                                   // If the car turns AWAY from the line, change to -1.

// FOLLOW BLUE: steer by the colour the sensor sees (sensor on the LEFT edge of the blue tape)
#define STEER_POWER        10     // % one wheel gets more and the other less when correcting
                                  // (wiggles too much: smaller; loses the tape in curves: bigger)
#define LINE_SIDE          1      // 1 = sensor on the LEFT edge of the tape.
                                  // If the car drives AWAY from the tape, change to -1.

// Markers on the line (colours from colorSensor.h: BLUE, GREEN, RED)
#define PICKUP_COLOR       GREEN
#define END_COLOR          RED
#define MARKER_NEEDED      5      // same colour 5 loops in a row (5 x 20 ms = 100 ms) before we trust it

// NO TURNING (straight test): sweep settings switched off
// Calibration sweep at the start of each route: the car turns a little right, left, and back,
// and remembers the brightest (floor) and darkest (line) reading.
// #define SWEEP_DEG          25     // how far it turns to each side (degrees)
// #define SWEEP_POWER        25     // % power while sweeping
// #define MIN_CONTRAST       100    // if line and floor differ less than this, the sweep "saw no line"
// #define DEFAULT_THRESHOLD  1000   // used when the sweep saw no line (raw clear-channel value)
// #define DEFAULT_HALF_RANGE 500

// Wheel geometry (placeholders until measured; only used for the sweep angle)
#define WHEEL_DIAMETER_MM  56
// #define WHEEL_BASE_MM      120    // distance between the two wheels (NO TURNING: only used by the sweep)
#define TICKS_PER_REV      720    // motor.cpp counts every edge of A and B. Check: turn one wheel
                                  // once by hand and read the count.

// Pickup: after the GREEN marker the car drives on slowly and looks for the trash
// with the front ultrasonic sensor (one measurement takes about 120 ms)
#define APPROACH_POWER     20     // % forward power while looking for the trash
#define GRIP_DISTANCE_CM   5      // close the gripper when the trash is this close (tune on the track)
#define APPROACH_MAX_MM    300    // safety net: grip anyway after driving this far without seeing it

// Pickup and dropoff (times in loop turns: 50 = 1 s)
#define GRIP_POWER         30     // % power for the gripper arm.  + = open, - = close
                                  // (if it moves the other way: swap the arm motor's two wires)
#define GRIP_OPEN_LOOPS    40     // at the green marker: open the gripper for 0.8 s (car stands still)

// What the arm does at the trash, step by step (one line = one movement).
// Change the order, add or remove lines, or change the times here - nothing else needs to change.
//      power         loop turns (50 = 1 s)
struct ArmStep { int8_t power; uint8_t loops; };
static const ArmStep pickup_steps[] = {
    { -GRIP_POWER,   40 },        // 1. close: grab the ball and put it up into the container (0.8 s)
    {  0,            25 },        // 2. wait 0.5 s
    {  GRIP_POWER,   40 },        // 3. open: let go of the ball (0.8 s)
    { -GRIP_POWER,   40 },        // 4. close again: arm back to its driving position (0.8 s)
};
#define PICKUP_STEP_COUNT  (sizeof(pickup_steps) / sizeof(pickup_steps[0]))
#define CONTAINER_POWER    30
#define CONTAINER_UP_LOOPS   75   // raise the container for 1.5 s
#define CONTAINER_WAIT_LOOPS 25   // wait 0.5 s at the top
#define CONTAINER_DOWN_LOOPS 75   // lower it for 1.5 s

#define CONTAINER_CHECK_LOOPS 50  // read the container sensor once per second (only while standing)

// =====================================================================================

// States from communication.cpp (must match)
#define STATE_STANDBY     0
#define STATE_TO_PICKUP   1
#define STATE_PICKUP      2
#define STATE_TO_DROPOFF  3
#define STATE_DROPOFF     4

// NO TURNING (straight test): switched off
// Encoder ticks per wheel for a SWEEP_DEG turn on the spot:
// each wheel rolls (wheel base / 2) x angle; one wheel turn = pi x diameter.
// #define SWEEP_TICKS ((int32_t)WHEEL_BASE_MM * SWEEP_DEG * TICKS_PER_REV / (360L * WHEEL_DIAMETER_MM))

// Encoder ticks for APPROACH_MAX_MM: distance / (pi x diameter) x ticks per turn  (pi ~ 22/7)
#define APPROACH_MAX_TICKS ((int32_t)APPROACH_MAX_MM * TICKS_PER_REV * 7 / (22L * WHEEL_DIAMETER_MM))

// What the driving loop is doing right now
enum Phase {
    PH_IDLE,            // standing still, waiting for Start
    // NO TURNING (straight test): sweep phases switched off
    // PH_SWEEP_RIGHT,     // calibration: turn right
    // PH_SWEEP_LEFT,      // calibration: turn left (twice as far)
    // PH_SWEEP_BACK,      // calibration: turn right back to the middle
    PH_FOLLOW,          // following the line
    PH_OPEN,            // at the green marker: standing still, opening the gripper
    PH_APPROACH,        // gripper open: slowly following the line, looking for the trash
    PH_GRIP,            // trash found: the arm runs through pickup_steps[]
    PH_WAIT_PICKUP,     // the website shows "Pickup" for 1 s (comm counts it down)
    PH_CONTAINER_UP,    // at the end marker: raising the container
    PH_CONTAINER_WAIT,
    PH_CONTAINER_DOWN,
    PH_WAIT_DROPOFF     // the website shows "Dropoff" for 1 s, then the route is finished
};

static Phase    phase        = PH_IDLE;
static uint16_t phase_loops  = 0;       // loop turns spent in the current phase
static uint8_t  marker_count = 0;       // marker colour seen this many loops in a row
static uint8_t  arm_step     = 0;       // which line of pickup_steps[] the arm is doing now

// NO TURNING (straight test): only used for steering and the sweep
// static uint16_t line_min     = 0xFFFF;  // darkest reading in the sweep
// static uint16_t line_max     = 0;       // brightest reading in the sweep
// static int32_t  threshold    = DEFAULT_THRESHOLD;   // halfway between line and floor
// static int32_t  half_range   = DEFAULT_HALF_RANGE;  // half the difference line <-> floor

static uint8_t  container_sensor_ok = 0;


// ---------- small helpers ----------

static void go_to(Phase p)
{
    phase       = p;
    phase_loops = 0;
}

// Both wheels: left and right power (-100..100). Opposite signs = turn on the spot.
static void drive(int8_t left, int8_t right)
{
    motor_power(MOTOR_LEFT,  left);
    motor_power(MOTOR_RIGHT, right);
}

// Encoder values at the start of the current sweep step (instead of resetting the encoders,
// so the counts the Pi receives never jump back to 0)
static int32_t start_left  = 0;
static int32_t start_right = 0;

// Remember where the wheels are now; wheel_ticks() counts from here
static void mark_start(void)
{
    start_left  = read_encoder(MOTOR_LEFT);
    start_right = read_encoder(MOTOR_RIGHT);
}

// How far the wheels have turned since mark_start() (average of both, always positive)
static int32_t wheel_ticks(void)
{
    int32_t l = read_encoder(MOTOR_LEFT)  - start_left;
    int32_t r = read_encoder(MOTOR_RIGHT) - start_right;
    if (l < 0) l = -l;
    if (r < 0) r = -r;
    return (l + r) / 2;
}

// NO TURNING (straight test): only used for steering and the sweep
// // Brightness under the sensor (the "clear" channel of the colour sensor)
// static uint16_t read_brightness(void)
// {
//     uint8_t data[2];
//     select_channel(COLOR_SENSOR_CHANNEL);
//     read_multiple_bytes(COLORSENSOR_ADDRESS, 0xB4, data, 2);
//     close_channels();
//     return ((uint16_t)data[1] << 8) | data[0];
// }
//
// // Remember the darkest and brightest reading during the sweep
// static void sweep_sample(void)
// {
//     uint16_t c = read_brightness();
//     if (c < line_min) line_min = c;
//     if (c > line_max) line_max = c;
// }

// True when the wanted marker colour has been seen MARKER_NEEDED loops in a row
// (FOLLOW BLUE: gets the colour that was already read, so the sensor is read once per loop)
static bool marker_seen(Color seen, Color wanted)
{
    if (seen == wanted) {
        if (marker_count < 255) marker_count++;
    } else {
        marker_count = 0;
    }
    return marker_count >= MARKER_NEEDED;
}

// One step of line following: steer by the colour under the sensor (FOLLOW BLUE).
// base = forward power (BASE_POWER normally, APPROACH_POWER while looking for the trash)
// seen = the colour the sensor sees right now
//   tape (BLUE, or a GREEN/RED marker) -> the car is too far right -> steer a little left
//   floor (UNKNOWN)                    -> the car is too far left  -> steer a little right
static void follow_line(int16_t base, Color seen)
{
    // Old brightness steering (switched off):
    // int32_t error = ((int32_t)read_brightness() - threshold) * 100 / half_range;   // about -100..100
    // if (error > 100)  error = 100;
    // if (error < -100) error = -100;
    //
    // int16_t correction = (int16_t)(error * STEER_GAIN / 100) * STEER_SIGN;

    bool on_tape = (seen == BLUE || seen == GREEN || seen == RED);   // markers lie on the tape too
    int16_t correction = (on_tape ? -STEER_POWER : STEER_POWER) * LINE_SIDE;

    int16_t left  = base + correction;
    int16_t right = base - correction;

    if (left < 0)    left = 0;          // no wheel goes backwards while following
    if (right < 0)   right = 0;
    if (left > 100)  left = 100;
    if (right > 100) right = 100;

    drive((int8_t)left, (int8_t)right);
}


// ---------- the driving loop: called once per loop turn ----------

static void drive_step(void)
{
    uint8_t state = comm_get_state();

    // Stop on the website (or no Start yet): everything stands still.
    // The phase is kept, so Start continues where the car was.
    if (comm_motors_blocked()) {
        stop_all_motors();
        if (phase == PH_WAIT_DROPOFF && state == STATE_STANDBY) {
            go_to(PH_IDLE);                         // route finished (comm blocks the motors at the end)
        }
        return;
    }

    phase_loops++;

    switch (phase) {

    case PH_IDLE:
        drive(0, 0);
        if (state == STATE_TO_PICKUP) {             // Start was pressed: a new route
            // line_min = 0xFFFF;                  // NO TURNING: sweep switched off
            // line_max = 0;
            mark_start();
            // NO TURNING (straight test): skip the left/right sweep. Remove the // to turn it back on.
            // go_to(PH_SWEEP_RIGHT);
            marker_count = 0;
            go_to(PH_FOLLOW);                       // no sweep: start following the blue tape right away
        }
        break;

    // NO TURNING (straight test): the whole sweep is switched off
    // // --- calibration sweep: right, left, back to the middle ---
    // case PH_SWEEP_RIGHT:
    //     sweep_sample();
    //     drive(SWEEP_POWER, -SWEEP_POWER);
    //     if (wheel_ticks() >= SWEEP_TICKS) {
    //         mark_start();
    //         go_to(PH_SWEEP_LEFT);
    //     }
    //     break;
    //
    // case PH_SWEEP_LEFT:
    //     sweep_sample();
    //     drive(-SWEEP_POWER, SWEEP_POWER);
    //     if (wheel_ticks() >= 2 * SWEEP_TICKS) {
    //         mark_start();
    //         go_to(PH_SWEEP_BACK);
    //     }
    //     break;
    //
    // case PH_SWEEP_BACK:
    //     sweep_sample();
    //     drive(SWEEP_POWER, -SWEEP_POWER);
    //     if (wheel_ticks() >= SWEEP_TICKS) {
    //         drive(0, 0);
    //         if (line_max > line_min && (line_max - line_min) >= MIN_CONTRAST) {
    //             threshold  = ((int32_t)line_min + line_max) / 2;
    //             half_range = ((int32_t)line_max - line_min) / 2;
    //         } else {
    //             threshold  = DEFAULT_THRESHOLD;       // saw no line: use the fixed values
    //             half_range = DEFAULT_HALF_RANGE;
    //         }
    //         marker_count = 0;
    //         go_to(PH_FOLLOW);
    //     }
    //     break;

    // --- following the line, looking for the next marker ---
    case PH_FOLLOW:
    {
        Color seen = detect_color();                // read the colour sensor once per loop
        follow_line(BASE_POWER, seen);

        if (state == STATE_TO_PICKUP && marker_seen(seen, PICKUP_COLOR)) {
            drive(0, 0);
            marker_count = 0;
            go_to(PH_OPEN);                         // green: stop and open the gripper first
        }
        else if (state == STATE_TO_DROPOFF && marker_seen(seen, END_COLOR)) {
            drive(0, 0);
            marker_count = 0;
            go_to(PH_CONTAINER_UP);
        }
        break;
    }

    // --- pickup ---
    case PH_OPEN:
        drive(0, 0);
        motor_power(MOTOR_ARM, GRIP_POWER);         // open (set again every loop, so it restarts after a Stop)
        if (phase_loops >= GRIP_OPEN_LOOPS) {
            motor_power(MOTOR_ARM, 0);
            mark_start();                           // the safety net counts from here
            go_to(PH_APPROACH);                     // gripper open: now look for the trash
        }
        break;

    case PH_APPROACH:
        follow_line(APPROACH_POWER, detect_color());   // keep following the line, slowly
        {
            float cm = measure_distance_cm();       // front ultrasonic sensor, takes about 120 ms
            bool found   = (cm > 0 && cm < GRIP_DISTANCE_CM);
            bool too_far = (wheel_ticks() >= APPROACH_MAX_TICKS);
            if (found || too_far) {
                drive(0, 0);                        // stop in front of the trash
                arm_step = 0;                       // start with the first line of pickup_steps[]
                go_to(PH_GRIP);
            }
        }
        break;

    case PH_GRIP:
        drive(0, 0);
        motor_power(MOTOR_ARM, pickup_steps[arm_step].power);   // set again every loop, so it restarts after a Stop
        if (phase_loops >= pickup_steps[arm_step].loops) {
            arm_step++;                             // this movement is done: next line of the table
            phase_loops = 0;
            if (arm_step >= PICKUP_STEP_COUNT) {    // all movements done
                motor_power(MOTOR_ARM, 0);
                comm_gripper_activated();           // website: "Pickup" for 1 s, then "to dropoff"
                go_to(PH_WAIT_PICKUP);
            }
        }
        break;

    case PH_WAIT_PICKUP:
        drive(0, 0);
        if (state == STATE_TO_DROPOFF) {            // comm has counted down the 1 s
            marker_count = 0;
            go_to(PH_FOLLOW);
        } else if (state == STATE_TO_PICKUP) {
            comm_gripper_activated();               // a Stop came in at that exact moment: tell comm again
        }
        break;

    // --- dropoff ---
    case PH_CONTAINER_UP:
        drive(0, 0);
        motor_power(MOTOR_CONTAINER, CONTAINER_POWER);
        if (phase_loops >= CONTAINER_UP_LOOPS) {
            motor_power(MOTOR_CONTAINER, 0);
            go_to(PH_CONTAINER_WAIT);
        }
        break;

    case PH_CONTAINER_WAIT:
        drive(0, 0);
        if (phase_loops >= CONTAINER_WAIT_LOOPS) {
            go_to(PH_CONTAINER_DOWN);
        }
        break;

    case PH_CONTAINER_DOWN:
        drive(0, 0);
        motor_power(MOTOR_CONTAINER, -CONTAINER_POWER);
        if (phase_loops >= CONTAINER_DOWN_LOOPS) {
            motor_power(MOTOR_CONTAINER, 0);
            comm_dropoff_activated();               // website: "Dropoff" for 1 s, then Standby
            go_to(PH_WAIT_DROPOFF);
        }
        break;

    case PH_WAIT_DROPOFF:
        drive(0, 0);
        if (state == STATE_STANDBY) {               // route finished
            go_to(PH_IDLE);
        } else if (state == STATE_TO_DROPOFF) {
            comm_dropoff_activated();               // a Stop came in at that exact moment: tell comm again
        }
        break;
    }
}


int main(void)
{
    // If the watchdog restarted the chip, switch it off first (it stays on after a watchdog reset)
    MCUSR = 0;
    wdt_disable();

    motor_setup();                      // the 4 motors, all stopped
    encoder_setup();                    // the 2 wheel encoders (counting starts now)

    comm_init();                        // UART to the Pi + 10 ms timer: telemetry starts now

    // Watchdog: if the program ever hangs (e.g. a sensor stops answering on I2C),
    // the chip restarts after 1 s. After a restart the motors are off and the car waits for Start.
    wdt_enable(WDTO_1S);

    i2c_init();
    multiplexer_setup();
    wdt_reset();

    colorSensor_setup();
    wdt_reset();

    container_sensor_ok = 1;            // ultrasonic sensor in the container: needs no setup
    wdt_reset();

    uint8_t container_timer = 0;

    while (1) {
        wdt_reset();

        drive_step();                   // decide what the motors should do

        // Container sensor: only while the car stands still, so line following is not delayed
        bool standing = comm_motors_blocked() || phase == PH_IDLE ||
                        phase == PH_WAIT_PICKUP || phase == PH_WAIT_DROPOFF;
        if (container_sensor_ok && standing) {
            if (++container_timer >= CONTAINER_CHECK_LOOPS) {
                container_timer = 0;
                float cm = measure_distance2_cm();                  // takes about 120 ms
                comm_container_reading(cm < FULL_THRESHOLD_CM ? 1 : 0);
            }
        }

        _delay_ms(LOOP_MS);
    }
}
