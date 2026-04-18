#include "serial_driver/serial_port.h"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <iostream>

namespace serial_driver {

namespace {

speed_t ToSpeed(int baudrate) {
  switch (baudrate) {
    case 9600:   return B9600;
    case 19200:  return B19200;
    case 57600:  return B57600;
    case 115200:
    default:     return B115200;
  }
}

}  // namespace

SerialPort::~SerialPort() { Close(); }

bool SerialPort::Open(const std::string& path, int baudrate) {
  Close();

  fd_ = open(path.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
  if (fd_ < 0) {
    std::cerr << "Open serial failed: " << path << " errno=" << errno << "\n";
    return false;
  }

  termios tty{};
  if (tcgetattr(fd_, &tty) != 0) {
    std::cerr << "tcgetattr failed: errno=" << errno << "\n";
    Close();
    return false;
  }

  cfsetospeed(&tty, ToSpeed(baudrate));
  cfsetispeed(&tty, ToSpeed(baudrate));

  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
  tty.c_cflag |= CLOCAL | CREAD;
  tty.c_cflag &= ~(PARENB | PARODD);
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;

  tty.c_iflag = 0;
  tty.c_lflag = 0;
  tty.c_oflag = 0;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 1;

  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    std::cerr << "tcsetattr failed: errno=" << errno << "\n";
    Close();
    return false;
  }

  return true;
}

void SerialPort::Close() {
  if (fd_ >= 0) {
    close(fd_);
    fd_ = -1;
  }
}

bool SerialPort::Write(const std::vector<uint8_t>& data) const {
  if (fd_ < 0 || data.empty()) return false;

  size_t offset = 0;
  while (offset < data.size()) {
    const ssize_t written = write(fd_, data.data() + offset, data.size() - offset);
    if (written > 0) {
      offset += static_cast<size_t>(written);
    } else if (written < 0 && errno == EINTR) {
      continue;
    } else {
      return false;
    }
  }
  return tcdrain(fd_) == 0;
}

}  // namespace serial_driver
