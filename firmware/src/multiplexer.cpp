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
