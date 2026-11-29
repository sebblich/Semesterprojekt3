#ifndef SERIAL_PORT_HPP

#define SERIAL_PORT_HPP

#include <cstdint>

class SerialPort {

public:

  ~SerialPort();                           // destructor: closes the port automatically

  // Open the serial port.
  bool open(const char* path, int baud);   // true = OK, false = error
  int read(uint8_t* buf, int n);           // bytes read, 0 = timeout, -1 = error
  int write(const uint8_t* buf, int n);    // bytes written, -1 = error
  void close();                            // safe to call even if not open

private:

int fd_ = -1;                              // file descriptor, -1 = not open

};

#endif // SERIAL_PORT_HPP