#pragma once

#include <string>
#include <vector>

namespace serial_driver {

class SerialPort {
 public:
  SerialPort() = default;
  ~SerialPort();

  bool Open(const std::string& path, int baudrate);
  void Close();
  bool Write(const std::vector<uint8_t>& data) const;
  bool IsOpen() const { return fd_ >= 0; }

 private:
  int fd_ = -1;
};

}  // namespace serial_driver
