#define F_CPU 8000000UL

#include <avr/io.h>
#include <util/delay.h>
#include "i2c.h"
#include "multiplexer.h"
#include "ultrasonicSensor2.h"

int main(void)
{
    DDRD |= (1 << PD7);

    i2c_init();
    multiplexer_setup();

    while (1) {
        PORTD &= ~(1 << PD7);

        float cm = measure_distance2_cm();

        if (cm > 0 && cm <= 5)
            PORTD |= (1 << PD7);

        _delay_ms(500);
    }
}