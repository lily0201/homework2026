#pragma once

#include <array>
#include <cstdint>
#include <vector>

namespace serial_driver {

class TurretProtocol {
 public:
  static std::array<uint8_t, 5> BuildAnglePacket(float angle_deg);
  static std::vector<uint8_t> BuildFirePacket();
};

}  // namespace serial_driver
