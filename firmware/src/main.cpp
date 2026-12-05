#ifndef F_CPU
#define F_CPU 16000000UL
// #define F_CPU 8000000UL   // ATmega328PB on our PCB: 8 MHz
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <stdio.h>
#include "motor.h"


// Set up UART communication
static void uart_init(void) {

    UBRR0 = 103;
    // UBRR0 = (F_CPU / 16UL / 9600UL) - 1;   // 9600 baud: 51 at 8 MHz (was 103 at 16 MHz) last change
    UCSR0B = (1 << TXEN0) | (1 << RXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}


// Send messages to Tera Term
static void uart_send(const char *s) {

    while (*s) {

        while (!(UCSR0A & (1 << UDRE0)));

        UDR0 = *s++;
    }
}


// Display encoder values
static void print_encoders(void) {

    char buf[80];

    snprintf(buf, sizeof buf,
             "Left encoder: %ld\r\n"
             "Right encoder: %ld\r\n",
             (long)read_encoder(MOTOR_LEFT),
             (long)read_encoder(MOTOR_RIGHT));

    uart_send(buf);
}


// Run the motors for a limited time
static bool run_motors(uint16_t updates) {

    for (uint16_t i = 0; i < updates; i++) {

        // Stop if the user presses s
        if (UCSR0A & (1 << RXC0)) {

            if (UDR0 == 's') {

                stop_all_motors();
                return false;
            }
        }

        update_motor_power();

        _delay_ms(20);
    }

    return true;
}


// Display available commands
static void print_menu(void) {

    uart_send("\r\n--- MOTOR TEST ---\r\n");

    uart_send("1: Left motor\r\n");
    uart_send("2: Right motor\r\n");
    uart_send("f: Forward\r\n");
    uart_send("b: Backward\r\n");
    uart_send("l: Turn left\r\n");
    uart_send("r: Turn right\r\n");
    uart_send("a: Acceleration and deceleration\r\n");
    uart_send("o: Open gripper\r\n");
    uart_send("c: Close gripper\r\n");
    uart_send("u: Raise container\r\n");
    uart_send("d: Lower container\r\n");
    uart_send("s: Stop all motors\r\n");
    uart_send("e: Read encoders\r\n");
    uart_send("z: Reset encoders\r\n");
    uart_send("m: Show menu\r\n");
}


// Main program
int main(void) {

    uart_init();

    uart_send("Program started\r\n");

    motor_setup();

    uart_send("Motor setup completed\r\n");

    print_menu();

    while (1) {

        // Wait for a keyboard command
        if (UCSR0A & (1 << RXC0)) {

            char command = UDR0;

            switch (command) {

                case '1':

                    uart_send("Left motor running\r\n");
                    set_target_power(MOTOR_LEFT, 30);
                    run_motors(50);

                    break;


                case '2':

                    uart_send("Right motor running\r\n");
                    set_target_power(MOTOR_RIGHT, 30);
                    run_motors(50);

                    break;


                case 'f':

                    uart_send("Driving forward\r\n");
                    drive_forward(40);
                    run_motors(50);

                    break;


                case 'b':

                    uart_send("Driving backward\r\n");
                    drive_backward(40);
                    run_motors(50);

                    break;


                case 'l':

                    uart_send("Turning left\r\n");
                    turn_left(40);
                    run_motors(50);

                    break;


                case 'r':

                    uart_send("Turning right\r\n");
                    turn_right(40);
                    run_motors(50);

                    break;


                case 'a':

                    uart_send("Accelerating\r\n");
                    drive_forward(50);

                    if (run_motors(25)) {

                        uart_send("Decelerating\r\n");
                        drive_decelerate();
                        run_motors(10);
                    }

                    break;


                case 'o':

                    uart_send("Opening gripper\r\n");
                    gripper_open(30);
                    run_motors(10);

                    break;


                case 'c':

                    uart_send("Closing gripper\r\n");
                    gripper_close(30);
                    run_motors(10);

                    break;


                case 'u':

                    uart_send("Raising container\r\n");
                    container_raise(30);
                    run_motors(10);

                    break;


                case 'd':

                    uart_send("Lowering container\r\n");
                    container_lower(30);
                    run_motors(10);

                    break;


                case 's':

                    stop_all_motors();
                    uart_send("All motors stopped\r\n");

                    continue;


                case 'e':

                    print_encoders();

                    continue;


                case 'z':

                    reset_encoders();
                    uart_send("Encoders reset\r\n");

                    continue;


                case 'm':

                    print_menu();

                    continue;


                default:

                    continue;
            }

            // Automatically stop after each test
            stop_all_motors();

            uart_send("Test finished - motors stopped\r\n");

            print_encoders();

            uart_send("--------------------\r\n");
        }

        _delay_ms(10);
    }
}



/*#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <stdio.h>

#include "i2c.h"
#include "multiplexer.h"
#include "ultrasonicSensor.h"
#include "colorSensor.h"
#include "distanceSensor.h"
#include "motor.h"


// Set up UART communication at 9600 baud
static void uart_init(void) {

    UBRR0 = 103;

    UCSR0B = (1 << TXEN0) |
             (1 << RXEN0);

    UCSR0C = (1 << UCSZ01) |
             (1 << UCSZ00);
}


// Send a message to Tera Term
static void uart_send(const char *s) {

    while (*s) {

        while (!(UCSR0A & (1 << UDRE0)));

        UDR0 = *s++;
    }
}


// Read and display data from all sensors
static void read_sensors(void) {

    char buf[100];

    // Measure the ultrasonic distance
    float distance = measure_distance_cm();

    snprintf(buf, sizeof buf,
             "Distance: %u cm\r\n",
             (unsigned int)distance);

    uart_send(buf);


    // Read the raw colour values
    uint16_t color_values[4];

    read_color_data(color_values);

    snprintf(buf, sizeof buf,
             "C: %u R: %u G: %u B: %u\r\n",
             color_values[0],
             color_values[1],
             color_values[2],
             color_values[3]);

    uart_send(buf);


    // Identify the colour
    Color color = detect_color();

    if (color == BLUE) {
        uart_send("Colour: BLUE\r\n");
    }
    else if (color == GREEN) {
        uart_send("Colour: GREEN\r\n");
    }
    else if (color == RED) {
        uart_send("Colour: RED\r\n");
    }
    else {
        uart_send("Colour: UNKNOWN\r\n");
    }


    // Check if the container is full
    int8_t full = container_status();

    if (full == 1) {
        uart_send("Container FULL\r\n");
    }
    else if (full == 0) {
        uart_send("Container NOT FULL\r\n");
    }

    uart_send("--------------------\r\n");
}


// Display the wheel rotation counts
static void print_encoders(void) {

    char buf[80];

    snprintf(buf, sizeof buf,
             "Left encoder: %ld\r\n"
             "Right encoder: %ld\r\n",
             (long)read_encoder(MOTOR_LEFT),
             (long)read_encoder(MOTOR_RIGHT));

    uart_send(buf);
}


// Update the motors for a limited time
static bool run_motors(uint16_t updates) {

    for (uint16_t i = 0; i < updates; i++) {

        // Check if the user requests a stop
        if (UCSR0A & (1 << RXC0)) {

            if (UDR0 == 's') {

                stop_all_motors();

                return false;
            }
        }

        // Gradually change motor power
        update_motor_power();

        _delay_ms(20);
    }

    return true;
}


// Display the available motor commands
static void print_menu(void) {

    uart_send("\r\n--- MOTOR TEST ---\r\n");

    uart_send("1: Left motor\r\n");
    uart_send("2: Right motor\r\n");
    uart_send("f: Drive forward\r\n");
    uart_send("b: Drive backward\r\n");
    uart_send("l: Turn left\r\n");
    uart_send("r: Turn right\r\n");
    uart_send("a: Acceleration and deceleration\r\n");
    uart_send("o: Open gripper\r\n");
    uart_send("c: Close gripper\r\n");
    uart_send("u: Raise container\r\n");
    uart_send("d: Lower container\r\n");
    uart_send("s: Stop all motors\r\n");
    uart_send("e: Read encoders\r\n");
    uart_send("z: Reset encoders\r\n");
    uart_send("m: Show menu\r\n");

    uart_send("--------------------\r\n");
}


// Perform the selected motor test
static void motor_test(char command) {

    switch (command) {

        case '1':

            uart_send("Left motor running\r\n");

            set_target_power(MOTOR_LEFT, 30);

            run_motors(50);

            break;


        case '2':

            uart_send("Right motor running\r\n");

            set_target_power(MOTOR_RIGHT, 30);

            run_motors(50);

            break;


        case 'f':

            uart_send("Driving FORWARD\r\n");

            drive_forward(40);

            run_motors(50);

            break;


        case 'b':

            uart_send("Driving BACKWARD\r\n");

            drive_backward(40);

            run_motors(50);

            break;


        case 'l':

            uart_send("Turning LEFT\r\n");

            turn_left(40);

            run_motors(50);

            break;


        case 'r':

            uart_send("Turning RIGHT\r\n");

            turn_right(40);

            run_motors(50);

            break;


        case 'a':

            uart_send("Accelerating\r\n");

            drive_forward(50);

            if (run_motors(25)) {

                uart_send("Decelerating\r\n");

                drive_decelerate();

                run_motors(10);
            }

            break;


        case 'o':

            uart_send("Opening gripper\r\n");

            gripper_open(30);

            run_motors(10);

            break;


        case 'c':

            uart_send("Closing gripper\r\n");

            gripper_close(30);

            run_motors(10);

            break;


        case 'u':

            uart_send("Raising container\r\n");

            container_raise(30);

            run_motors(10);

            break;


        case 'd':

            uart_send("Lowering container\r\n");

            container_lower(30);

            run_motors(10);

            break;


        case 's':

            stop_all_motors();

            uart_send("All motors STOPPED\r\n");

            return;


        case 'e':

            print_encoders();

            return;


        case 'z':

            reset_encoders();

            uart_send("Encoders reset\r\n");

            return;


        case 'm':

            print_menu();

            return;


        default:

            return;
    }

    // Stop all motors after the test
    stop_all_motors();

    uart_send("Test finished - motors stopped\r\n");

    print_encoders();

    uart_send("--------------------\r\n");
}


int main(void) {

    // Set up communication
    uart_init();

    // Set up the motors
    motor_setup();

    // Set up I2C communication
    i2c_init();

    // Close all multiplexer channels
    close_channels();

    _delay_ms(200);

    // Set up the colour sensor
    colorSensor_setup();

    // Set up the distance sensor
    if (distanceSensor_setup() != 0) {

        stop_all_motors();

        uart_send("Distance sensor setup failed\r\n");

        return 1;
    }

    // Display the motor commands
    print_menu();


    while (1) {

        // Check if a motor command has been received
        if (UCSR0A & (1 << RXC0)) {

            char command = UDR0;

            motor_test(command);
        }

        // Read and display sensor data
        read_sensors();

        // Wait while checking for motor commands
        for (uint8_t i = 0; i < 50; i++) {

            if (UCSR0A & (1 << RXC0)) {
                break;
            }

            _delay_ms(20);
        }
    }
}

/*
#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <stdio.h>

#include "i2c.h"
#include "multiplexer.h"
#include "distanceSensor.h"
#include "ultrasonicSensor.h"
#include "colorSensor.h"

static void uart_init(void) {

    UBRR0 = 103;
    UCSR0B = (1 << TXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

static void uart_send(const char *s) {

    while (*s) {

        while (!(UCSR0A & (1 << UDRE0)));

        UDR0 = *s++;
    }
}

int main(void) {

    uart_init();
    i2c_init();
    tca_close();

    _delay_ms(200);

    if (vl53_setup() != 0)
        return 1;

    while (1) {

        int8_t full = is_container_full();

        if (full == 1) {
            uart_send("Container FULL\r\n");
        }
        else if (full == 0) {
            uart_send("Container NOT FULL\r\n");
        }

        _delay_ms(1000);
    }
}
*/

/*

int main(void) {

    uart_init();
    uart_send("Program started\r\n");

    i2c_init();
    uart_send("I2C initialized\r\n");

    tca_close();
    uart_send("Multiplexer closed\r\n");

    // int8_t vl53_ok = vl53_setup();
    // uart_send("Distance sensor setup finished\r\n");

    tcs_init();
    uart_send("Colour sensor initialized\r\n");

    char buf[100];
    uint16_t col[4];
    uart_send("Checking VL53L0X\r\n");

    snprintf(buf, sizeof buf, "VL53 ID: %02X\r\n",
        vl53_id(TOF_CHANNEL));

    uart_send(buf);
    uart_send("Starting VL53 setup\r\n");

    int8_t vl53_ok = vl53_setup();

    snprintf(buf, sizeof buf, "VL53 setup: %d\r\n", vl53_ok);

    uart_send(buf);

    snprintf(buf, sizeof buf, "TCS ID: %02X\r\n", tcs_id());
    uart_send(buf);

    while (1) {

    uart_send("Starting ultrasonic measurement\r\n");

    float distance = us_cm(US_FRONT_CHANNEL);

    uart_send("Ultrasonic measurement finished\r\n");

    snprintf(buf, sizeof buf, "Distance: %u cm\r\n",
            (unsigned int)distance);

    uart_send(buf);

        /* Colour sensor test 
        tcs_read(col);

        snprintf(buf, sizeof buf,
                 "C: %u R: %u G: %u B: %u\r\n",
                 col[0], col[1], col[2], col[3]);

        uart_send(buf);

        Color color = detect_color();

        if (color == BLUE) {
            uart_send("BLUE\r\n");
        }
        else if (color == GREEN) {
            uart_send("GREEN\r\n");
        }
        else if (color == RED) {
            uart_send("RED\r\n");
        }
        else {
            uart_send("UNKNOWN\r\n");
        }

        /* VL53L0X test
if (vl53_ok == 0) {

    uint16_t distance_mm = vl53_read_mm(TOF_CHANNEL);
snprintf(buf, sizeof buf,
         "VL53 raw distance: %u mm\r\n",
         distance_mm);

uart_send(buf);

    if (distance_mm >= 8190) {
        uart_send("VL53 measurement error\r\n");
    }
    else {
        snprintf(buf, sizeof buf,
                 "ToF distance: %u mm\r\n", distance_mm);

        uart_send(buf);

        if (distance_mm < FULL_THRESHOLD_MM) {
            uart_send("Container FULL\r\n");
        }
        else {
            uart_send("Container NOT FULL\r\n");
        }
    }
}

        uart_send("--------------------\r\n");

        _delay_ms(1000);
    }
}*/