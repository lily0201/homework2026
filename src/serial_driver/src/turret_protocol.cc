#include "serial_driver/turret_protocol.h"

#include <cstring>

namespace serial_driver {

std::array<uint8_t, 5> TurretProtocol::BuildAnglePacket(float angle_deg) {
  std::array<uint8_t, 5> packet{0x01, 0, 0, 0, 0};
  std::memcpy(packet.data() + 1, &angle_deg, sizeof(float));
  return packet;
}

std::vector<uint8_t> TurretProtocol::BuildFirePacket() {
  return {0x02, 0x00};
}

}  // namespace serial_driver
