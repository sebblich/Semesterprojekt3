#define F_CPU 8000000UL

#include <avr/io.h>
#include <util/delay.h>
#include "i2c.h"
#include "multiplexer.h"
#include "distanceSensor.h"

int main(void)
{
    DDRD |= (1 << PD7);
    PORTD &= ~(1 << PD7);

    i2c_init();
    multiplexer_setup();
    select_channel(DISTANCE_SENSOR_CHANNEL);
    distanceSensor_setup();

    while (1) {
        if (container_status() == 1)
            PORTD &= ~(1 << PD7);
        else
            PORTD |= (1 << PD7);
        _delay_ms(200);
    }
}