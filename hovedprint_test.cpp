#define F_CPU 8000000UL
#include <avr/io.h>
#include <util/delay.h>

int main()
{
    // PD4 konfigureres som udgang
    DDRD |= (1 << PD4);

    // Buzzeren starter slukket
    PORTD &= ~(1 << PD4);

    while (true)
    {
        // Aktiver buzzeren i 3 sekunder
        PORTD |= (1 << PD4);
        _delay_ms(3000);

        // Deaktiver buzzeren i 3 sekunder 
        PORTD &= ~(1 << PD4);
        _delay_ms(3000);
    }
}