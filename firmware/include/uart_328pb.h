/*
 * uart.h - The two serial ports.
 *
 * This is the file that will be going on the 328pb
 *   
 */
#ifndef UART_H
#define UART_H

#include <stdint.h>

uint8_t uart_328pb_receive(uint8_t* byte);

void uart_328pb_init(void);
void uart_328pb_send(const uint8_t* data, uint8_t n);     /* waits until all bytes are handed to the UART */

#endif  
