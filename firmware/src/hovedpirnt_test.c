#define F_CPU 8000000UL
#include <avr/io.h>
#include <util/delay.h>

int main()
{
    // PD7 og PD6 konfigureres som udgange
    DDRD |= (1 << PD7) | (1 << PD6);

    // For- og baglygterne starter slukket
    PORTD &= ~((1 << PD7) | (1 << PD6));

    while (true)
    {
        // Tænd for- og baglygterne
        PORTD |= (1 << PD7) | (1 << PD6);
        _delay_ms(3000);

        // Sluk for- og baglygterne
        PORTD &= ~((1 << PD7) | (1 << PD6));
        _delay_ms(3000);
    }
}