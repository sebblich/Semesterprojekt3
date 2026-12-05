/* code for ATmega328PB
#include <avr/io.h>
#include <util/delay.h>
*/
#include "multiplexer.h"
#include "i2c.h"

// Open the selected sensor channel
void select_channel(uint8_t channel) {

    i2c_start();
    i2c_write(Multiplexer_address << 1);
    i2c_write(1 << channel);
    i2c_stop();
}

// Close all channels on the multiplexer
void close_channels(void) {

    i2c_start();
    i2c_write(Multiplexer_address << 1);
    i2c_write(0x00);
    i2c_stop();
}

/* code for ATmega328PB
// Set up the multiplexer
void multiplexer_setup(void) {

    // Configure the reset pin as an output
    PORTE &= ~(1 << PE2);
    DDRE |= (1 << PE2);

    // Reset the multiplexer
    _delay_ms(1);

    // Allow normal operation
    PORTE |= (1 << PE2);

    _delay_ms(1);

    close_channels();
}
    */