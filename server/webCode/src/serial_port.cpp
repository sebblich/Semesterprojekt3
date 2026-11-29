#include "serial_port.hpp"

// Linux headers (only needed here, not in the .hpp)
#include <fcntl.h>    // ::open(), O_RDWR, O_NOCTTY
#include <termios.h>  // termios, tcgetattr(), tcsetattr(), B9600
#include <unistd.h>   // ::read(), ::write(), ::close()
#include <cerrno>     // errno
#include <cstring>    // strerror()
#include <cstdio>     // fprintf()

SerialPort::~SerialPort() {
    close();
}

bool SerialPort::open(const char* path, int baud) {
    close();  // in case it was already open

    // Turn the number (e.g. 9600) into the Linux constant (e.g. B9600)
    speed_t speed;
    switch (baud) {
        case 9600:  speed = B9600;  break;   // agreed protocol speed
        case 38400: speed = B38400; break;   // only if the group decides to change
        default:
            fprintf(stderr, "SerialPort: unsupported baud rate %d (use 9600 or 38400)\n", baud);
            return false;
    }

    // Open the serial port
    fd_ = ::open(path, O_RDWR | O_NOCTTY);
    if (fd_ < 0) {
        fprintf(stderr, "SerialPort: error %d from open(%s): %s\n", errno, path, strerror(errno));
        return false;
    }

    // Read in existing settings
    struct termios tty;
    if (tcgetattr(fd_, &tty) != 0) {
        fprintf(stderr, "SerialPort: error %d from tcgetattr: %s\n", errno, strerror(errno));
        close();
        return false;
    }

    // 8N1, no hardware flow control
    tty.c_cflag &= ~PARENB;         // no parity
    tty.c_cflag &= ~CSTOPB;         // 1 stop bit
    tty.c_cflag &= ~CSIZE;          // clear data size bits
    tty.c_cflag |= CS8;             // 8 data bits
    tty.c_cflag &= ~CRTSCTS;        // no RTS/CTS
    tty.c_cflag |= CREAD | CLOCAL;  // enable receiver, ignore modem lines

    // Raw mode: no line buffering, no echo, no signals
    tty.c_lflag &= ~ICANON;
    tty.c_lflag &= ~ECHO;
    tty.c_lflag &= ~ECHOE;
    tty.c_lflag &= ~ECHONL;
    tty.c_lflag &= ~ISIG;
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);                                       // no software flow control
    tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);  // no special byte handling

    tty.c_oflag &= ~OPOST;          // send bytes as they are
    tty.c_oflag &= ~ONLCR;          // no \n -> \r\n

    // read() waits max 100 ms, so the reader thread can stop quickly
    tty.c_cc[VTIME] = 1;            // 1 = 100 ms
    tty.c_cc[VMIN]  = 0;

    cfsetispeed(&tty, speed);
    cfsetospeed(&tty, speed);

    // Save settings
    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
        fprintf(stderr, "SerialPort: error %d from tcsetattr: %s\n", errno, strerror(errno));
        close();
        return false;
    }

    // Throw away old bytes in the buffers
    tcflush(fd_, TCIOFLUSH);
    return true;
}

int SerialPort::read(uint8_t* buf, int n) {
    if (fd_ < 0) return -1;
    // May return fewer bytes than asked for. That is normal.
    int got = ::read(fd_, buf, n);
    if (got < 0) {
        fprintf(stderr, "SerialPort: error %d from read: %s\n", errno, strerror(errno));
    }
    return got;
}

int SerialPort::write(const uint8_t* buf, int n) {
    if (fd_ < 0) return -1;
    int sent = ::write(fd_, buf, n);
    if (sent < 0) {
        fprintf(stderr, "SerialPort: error %d from write: %s\n", errno, strerror(errno));
    }
    return sent;
}

void SerialPort::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}
