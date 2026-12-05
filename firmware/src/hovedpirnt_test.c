#define F_CPU 8000000UL
#include <avr/io.h>
#include <util/delay.h>

int main()
{
    // PD7 og PD6 konfigureres som udgange
    DDRD |= (1 << PD7) | (1 << PD6);

    // For- og baglygterne starter slukket
    PORTD &= ~((1 << PD7) | (1 << PD6));

    // PD4 konfigureres som udgang
    DDRD |= (1 << PD4);

    // Buzzeren starter slukket
    PORTD &= ~(1 << PD4);

    while (1)    {
        // Tænd for- og baglygterne
        PORTD |= (1 << PD7) | (1 << PD6);
        PORTD |= (1 << PD4);
        _delay_ms(3000);

        // Sluk for- og baglygterne
        PORTD &= ~((1 << PD7) | (1 << PD6));
        // Deaktiver buzzeren i 3 sekunder 
        PORTD &= ~(1 << PD4);
        _delay_ms(3000);
    }
}