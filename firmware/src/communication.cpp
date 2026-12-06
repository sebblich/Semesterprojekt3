
#include <avr/io.h>
#include <avr/interrupt.h>
#include "communication.h"
#include "uart_328pb.h"
#include "motor.h"

// Constants

// Timing (the timer ISR runs every 10 ms)
#define TICKS_PER_FRAME   5      // 5 x 10 ms = 50 ms between messages
#define EVENT_TICKS     100      // 100 x 10 ms = 1 s showing Pickup / Dropoff
#define FULL_COUNT        5      // container readings in a row before the flag changes

// States (must match the Pi: messages.hpp)
#define STATE_STANDBY        0
#define STATE_TO_PICKUP      1
#define STATE_PICKUP         2
#define STATE_TO_DROPOFF     3
#define STATE_DROPOFF        4

// Commands from the RPI, it must match the RPI!: messages.hpp, Stop = 1, Start = 2
#define CMD_STOP      1
#define CMD_START     2

// Flag bits in the message, it must match RPI !: messages.hpp, constexpr uint8_t kFlagContainerFull = 0x08;
#define FLAG_CONTAINER_FULL  0x08 // 

// Message format (agreed protocol)
#define FRAME_START     0xAA
#define TYPE_TELEMETRY  0x01
#define TYPE_COMMAND    0x11
#define TELEMETRY_LEN   10      // data bytes in a telemetry message
#define MAX_LEN         32      // longest data part allowed

// Static vairables

// Car status (shared between the timer ISR and the group's code -> volatile)
static volatile uint8_t state          = STATE_STANDBY;
static volatile uint8_t stopped        = 1;   // 1 = motors blocked until Start is pressed
static volatile uint8_t container_full = 0;   // 1 = container is really full
static volatile uint8_t saved_state = STATE_TO_PICKUP;   // state to continue with after Start

// Counters
static uint8_t seq         = 0;   // message number, +1 per message (only the ISR uses it)
static uint8_t tick_count  = 0;   // counts 10 ms ticks: 0..4, sends at 5
static volatile uint8_t event_timer = 0;   // countdown for Pickup/Dropoff (0 = not running)
static uint8_t full_streak = 0;   // container readings in a row that disagree with the flag

// Command checker (only the ISR uses these)
static uint8_t rx_step  = 0;   // which step of the form: 0 = wait for AA, 1 = type, 2 = length, 3 = data, 4 = checksum
static uint8_t rx_type  = 0;   // the type byte of the message being checked
static uint8_t rx_len   = 0;   // how many data bytes it says it has
static uint8_t rx_count = 0;   // how many data bytes we have read so far
static uint8_t rx_data  = 0;   // the first data byte (the command number)
static uint8_t rx_sum   = 0;   // running XOR, to check against the checksum

// static functions

// Acts on a correct command from the Pi.
// Option A: Stop = pause (remember the state, report Standby), Start = continue.
static void handle_command(uint8_t temp) 
{
    if (temp == CMD_STOP) {
        if (!stopped) {
            saved_state = state;        // remember where we were (only on the first Stop)
        }
        stopped = 1;                    // block the motors (the motor_set hook checks this)
        state   = STATE_STANDBY;        // the Pi only allows Start in Standby
        stop_all_motors();               // stop all 4 motors right now
    }
    else if (temp == CMD_START) {
        if (stopped) {
            state   = saved_state;      // continue where we were
            stopped = 0;                // allow the motors again
        }
    }
    // any other number: ignore it
}

// Command checker: gets ONE byte at a time and follows the message "form":
//   AA | type | length | data... | checksum
// A correct command (type 0x11, length 1) is passed to handle_command().
static void check_byte(uint8_t b)
{

    switch (rx_step) {

    case 0:                                   // waiting for the start byte
        if (b == FRAME_START) {
            rx_step = 1;
        }
        break;                                // anything else = noise, ignore it

    case 1:                                   // type
        rx_type = b;
        rx_sum  = b;                          // start the XOR with the type
        rx_step = 2;
        break;

    case 2:                                   // length
        rx_len   = b;
        rx_sum  ^= b;
        rx_count = 0;
        if (rx_len > MAX_LEN) {
            rx_step = 0;                      // impossible length: garbage, start over
        } else if (rx_len == 0) {
            rx_step = 4;                      // no data: the next byte is the checksum
        } else {
            rx_step = 3;
        }
        break;

    case 3:                                   // data bytes
        if (rx_count == 0) {
            rx_data = b;                      // keep the first data byte (the command number)
        }
        rx_sum ^= b;
        rx_count++;
        if (rx_count == rx_len) {
            rx_step = 4;                      // all data read: the next byte is the checksum
        }
        break;

    case 4:                                   // checksum
        if (b == rx_sum && rx_type == TYPE_COMMAND && rx_len == 1) {
            handle_command(rx_data);          // correct command: act on it
        }
        rx_step = 0;                          // either way: wait for the next message
        break;

    default:                                  // should never happen: start over
        rx_step = 0;
        break;
    }
}

// Builds the 14-byte telemetry message and sends it to the Pi.
// Called ONLY from the timer ISR, every 50 ms.
static void send_telemetry(void)
{
    // 1. Wheel ticks (running totals). The Pi only uses the difference, so cutting to 16 bits is fine.
    uint16_t left  = (uint16_t)read_encoder(MOTOR_LEFT);
    uint16_t right = (uint16_t)read_encoder(MOTOR_RIGHT);

    // 2. Flags
    uint8_t flags = 0;
    if (container_full) {
        flags |= FLAG_CONTAINER_FULL;
    }

    // 3. The 14 bytes, in the agreed order
    uint8_t frame[14];
    frame[0]  = FRAME_START;          // AA
    frame[1]  = TYPE_TELEMETRY;       // 01
    frame[2]  = TELEMETRY_LEN;        // 0A = 10 data bytes
    frame[3]  = seq;                  // message number
    frame[4]  = left & 0xFF;          // left ticks, low byte
    frame[5]  = left >> 8;            // left ticks, high byte
    frame[6]  = right & 0xFF;         // right ticks, low byte
    frame[7]  = right >> 8;           // right ticks, high byte
    frame[8]  = state;                // 0..4
    frame[9]  = flags;
    frame[10] = 0;                    // colour: none (not used yet)
    frame[11] = 0xFF;                 // obstacle: 0xFFFF = none (not used yet, but it is here none the less cause it is agreed on the Pi for it to be here)
    frame[12] = 0xFF;   

    // 4. Checksum: XOR of bytes 1..12 (type, length, data). NOT the AA.
    uint8_t sum = 0;
    for (uint8_t i = 1; i <= 12; i++) {
        sum ^= frame[i];
    }
    frame[13] = sum;

    // 5. Send (puts it in the TX buffer and returns at once)
    uart_328pb_send(frame, 14);

    // 6. Next message gets the next number (255 + 1 wraps to 0 by itself)
    seq++;
}

// Start the link to the Pi (UART + 10 ms timer + interrupts). Call once at the start of main().
void comm_init(void)
{
// 1. UART to the Pi
    uart_328pb_init();

        // 2. Timer3: ring every 10 ms (Timer0 is used by the group's gripper PWM)
    TCCR3A = 0;                                         // no PWM outputs
    TCCR3B = (1 << WGM32) | (1 << CS31) | (1 << CS30);  // mode: CTC + prescaler 64 -> one count every 8 us
    OCR3A  = 1249;                                      // count 0..1249 = 1250 x 8 us = 10 ms
    TIMSK3 = (1 << OCIE3A);                             // switch on the timer's interrupt ("ring at 1249")

    // 3. All interrupts on (last, when everything is ready)
    sei();
}

// Runs by itself every ~10 ms (Timer3, set up in comm_init), without this the whole chip would restart every 10 ms
ISR(TIMER3_COMPA_vect)
{
    // 1. Handle every byte that arrived from the Pi
    uint8_t tempVariable;
    while (uart_328pb_receive(&tempVariable)) {
        check_byte(tempVariable);
    }

    // 2. Count down Pickup / Dropoff (paused while stopped)
    if (!stopped && event_timer > 0) {
        event_timer--;
        if (event_timer == 0) {
            if (state == STATE_PICKUP) {
                state = STATE_TO_DROPOFF;          // picked up -> drive to dropoff
            } else if (state == STATE_DROPOFF) {
                state       = STATE_STANDBY;       // emptied -> route finished
                stopped     = 1;                   // wait for the next Start
                saved_state = STATE_TO_PICKUP;     // next Start = a new route
            }
        }
    }

    // 3. Every 5th tick (5 x 10 ms = 50 ms): send a message to the Pi
    tick_count++;
    if (tick_count >= TICKS_PER_FRAME) {
        tick_count = 0;
        send_telemetry();
    }
}

// For the group's driving loop: what should the car be doing right now?

// For the group's driving loop: what should the car be doing right now?
uint8_t comm_get_state(void)             // 0 Standby, 1 to pickup, 2 pickup, 3 to dropoff, 4 dropoff
{
    return state;
}

// Hooks for the group's code (one line each in their functions):
uint8_t comm_motors_blocked(void)             // returns 1 = Stop or Pause active (force speed 0), 0 = motors allowed
{
    return stopped;
}

// Hook for gripper_close(): show "Pickup" for 1 s, then "to dropoff"
void    comm_gripper_activated(void)         // call in gripper_close()
{
    uint8_t sreg = SREG;        // remember if interrupts were on
    cli();                      // pause interrupts: the timer ISR must not jump in halfway
    if (!stopped) {
        state       = STATE_PICKUP;
        event_timer = EVENT_TICKS;
    }
    SREG = sreg;                // interrupts back as they were
}

// Hook for the dropoff function: show "Dropoff" for 1 s, then the route is finished
void    comm_dropoff_activated(void)         // call in the dropoff function
{
    uint8_t sreg = SREG;
    cli();
    if (!stopped) {
        state       = STATE_DROPOFF;
        event_timer = EVENT_TICKS;
    }
    SREG = sreg;
}


// Hook for container_status(): 1 = full, 0 = not full, -1 = sensor error.
// The flag only changes after FULL_COUNT (5) readings in a row that disagree with it.
void    comm_container_reading(int8_t result) // call in container_status(): 1 = full, 0 = not full, -1 = sensor error
{
    if (result < 0) {
        return;                         // sensor error: ignore
    }
    if ((uint8_t)result == container_full) {
        full_streak = 0;                // agrees with the flag: nothing to change
    } else {
        full_streak++;                  // disagrees: count it
        if (full_streak >= FULL_COUNT) {
            container_full = (uint8_t)result;   // 5 in a row: change the flag
            full_streak = 0;
        }
    }
}


