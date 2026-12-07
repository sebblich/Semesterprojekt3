#include <avr/io.h>
#include "i2c.h"
#include "multiplexer.h"
#include "ultrasonicSensor.h"

int main(void)
{
    DDRD |= (1 << PD7) | (1 << PD6);      // PD7 = forlys, PD6 = baglys som udgange

    i2c_init();
    select_channel(_SENSOR_CHANNEL);

    while (1) {
        float cm = measure_distance_cm();

        if (cm > 0 && cm < 20) PORTD |=  (1 << PD7);   // forlys til
        else                   PORTD &= ~(1 << PD7);   // forlys fra

        if (cm > 0 && cm < 5)  PORTD |=  (1 << PD7);   // baglys til
        else                   PORTD &= ~(1 << PD7);   // baglys fra
    }
}
