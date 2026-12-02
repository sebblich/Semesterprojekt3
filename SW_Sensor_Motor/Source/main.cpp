#ifndef F_CPU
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

// Set up UART communication at 9600 baud
static void uart_init(void) {

    UBRR0 = 103;
    UCSR0B = (1 << TXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}


// Send a message to Tera Term
static void uart_send(const char *s) {

    while (*s) {

        // Wait until UART is ready to send
        while (!(UCSR0A & (1 << UDRE0)));

        // Send the next character
        UDR0 = *s++;
    }
}


int main(void) {

    char buf[100];

    // Set up communication
    uart_init();
    i2c_init();

    // Close all multiplexer channels before starting
    close_channels();

    _delay_ms(200);

    // Set up the colour sensor
    colorSensor_setup();

    // Set up the distance sensor and check for errors
    if (distanceSensor_setup() != 0) {

        uart_send("Distance sensor setup failed\r\n");

        return 1;
    }

    // Continuously read data from all three sensors
    while (1) {

        // Measure the ultrasonic distance
        float distance = measure_distance_cm();

        // Convert the distance into text
        snprintf(buf, sizeof buf,
                 "Distance: %u cm\r\n",
                 (unsigned int)distance);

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


        // Check if the waste container is full
        int8_t full = container_status();

        if (full == 1) {
            uart_send("Container FULL\r\n");
        }
        else if (full == 0) {
            uart_send("Container NOT FULL\r\n");
        }

        // Separate each set of sensor measurements
        uart_send("--------------------\r\n");

        // Wait before reading the sensors again
        _delay_ms(1000);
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