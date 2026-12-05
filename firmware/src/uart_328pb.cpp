
#include <avr/io.h>
#include <avr/interrupt.h>
#include "uart_328pb.h"

// Implementation of Uart that is to communicate with the Pi

// Size of how many bytes fit
#define RX_SIZE 16
#define TX_SIZE 32

// Receive buffer
static volatile uint8_t rx_buf[RX_SIZE];
static volatile uint8_t rx_head = 0;
static volatile uint8_t rx_tail = 0;

// Send waiting line
static volatile uint8_t tx_buf[TX_SIZE];
static volatile uint8_t tx_head = 0;
static volatile uint8_t tx_tail = 0;

uint8_t uart_328pb_receive(uint8_t* byte)
{
//This is in the case that the recive buffer is empty, since then there is nothing to give. 
    if(rx_head == rx_tail)
    {return 0;}

    //Give the byte on slot 0 of the array to the caller
    *byte = rx_buf[rx_tail];
    //Move the read forward
    rx_tail = (rx_tail + 1) % RX_SIZE;

    return 1;
}

// catches a byte from the Pi and stores it.
ISR(USART0_RX_vect)
{
    uint8_t tempVariable = UDR0;                           // 1. take the byte from the chip

    uint8_t next = (rx_head + 1) % RX_SIZE;     // 2. where would head move to?

    if (next != rx_tail) {                      // 3. room left?
        rx_buf[rx_head] = tempVariable;                    //    yes: store the byte
        rx_head = next;                         //    and move head forward
    }                                           //    no: buffer full, byte is dropped
}

void uart_328pb_init(void)                        /* 9600 8N1 */
{
    UCSR0A = (1 << U2X0);                               // 1. double speed
    UBRR0  = 103;                                       // 2. 8 MHz / (8 * 9600) - 1 = 103.2 -> 103
    UCSR0B = (1 << TXEN0) | (1 << RXEN0) | (1 << RXCIE0); // 3. sender on, receiver on, RX interrupt on
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);             // 4. 8 data bits, no parity, 1 stop bit
}

// pushes the stored bytes out to the Pi, one by one.
// If the whole message does not fit, nothing is sent (better no message than half a message).
void uart_328pb_send(const uint8_t* data, uint8_t n)
{
    // 1. How much room is left in the TX buffer?
    uint8_t tail = tx_tail;                                // copy once: the TX ISR may move tx_tail
    uint8_t used = (tx_head - tail + TX_SIZE) % TX_SIZE;   // bytes still waiting to be sent
    uint8_t room = (TX_SIZE - 1) - used;                   // free slots (one slot always stays empty)

    // 2. Not enough room for the whole message? Then send nothing.
    if (n > room) {
        return;
    }

    // 3. Copy the message into the TX buffer
    for (uint8_t i = 0; i < n; i++) {
        tx_buf[tx_head] = data[i];
        tx_head = (tx_head + 1) % TX_SIZE;
    }

    // 4. Switch the "ready for next byte" interrupt on (|= keeps the other switches as they are)
    UCSR0B |= (1 << UDRIE0);
}

// Runs by itself whenever the chip is ready to send the next byte
// (only while UDRIE0 is switched on, which send() does)
ISR(USART0_UDRE_vect)
{
    if (tx_head == tx_tail) {                // 1. nothing left to send?
        UCSR0B &= ~(1 << UDRIE0);            //    switch this interrupt off
    } else {
        UDR0 = tx_buf[tx_tail];              // 2. give the oldest byte to the chip
        tx_tail = (tx_tail + 1) % TX_SIZE;   // 3. move the read bookmark forward
    }
}
