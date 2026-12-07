#define F_CPU 8000000UL

#include <avr/io.h>
#include <util/delay.h>
#include "i2c.h"
#include "multiplexer.h"
#include "colorSensor.h"

int main(void)
{
  DDRD |= (1 << PD7);
    PORTD &= ~(1 << PD7);

    i2c_init();
    select_channel(COLOR_SENSOR_CHANNEL);
    colorSensor_setup();

    while (1) {
        if (detect_color() == RED)
            PORTD |= (1 << PD7);
                   
        else
            PORTD &= ~(1 << PD7);

        _delay_ms(200);
    }
}
