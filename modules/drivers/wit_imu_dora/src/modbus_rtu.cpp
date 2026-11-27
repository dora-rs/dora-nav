#include "modbus_rtu.h"

namespace modbus {

uint16_t crc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) crc = (crc & 1) ? static_cast<uint16_t>((crc >> 1) ^ 0xA001) : static_cast<uint16_t>(crc >> 1);
  }
  return crc;
}

std::vector<uint8_t> readRequest(uint8_t slave, uint16_t start, uint16_t count) {
  std::vector<uint8_t> f = {slave, 0x03, static_cast<uint8_t>(start >> 8), static_cast<uint8_t>(start & 0xFF),
                            static_cast<uint8_t>(count >> 8), static_cast<uint8_t>(count & 0xFF)};
  const uint16_t crc = crc16(f.data(), f.size());
  f.push_back(static_cast<uint8_t>(crc & 0xFF));
  f.push_back(static_cast<uint8_t>(crc >> 8));
  return f;
}

Err parseReadResponse(const std::vector<uint8_t>& f, uint8_t slave, uint16_t count, std::vector<int16_t>& regs) {
  if (f.size() < 3) return Err::Short;
  if (f[0] != slave) return Err::BadSlave;
  if (f[1] != 0x03) return Err::BadFunction;           // 0x83: an exception response
  const size_t want = 2u * count;
  if (f[2] != want) return Err::BadLength;
  if (f.size() < 3 + want + 2) return Err::Short;
  const uint16_t crc = crc16(f.data(), 3 + want);
  if (f[3 + want] != (crc & 0xFF) || f[4 + want] != (crc >> 8)) return Err::BadCrc;
  regs.resize(count);
  for (size_t i = 0; i < count; ++i)
    regs[i] = static_cast<int16_t>(static_cast<uint16_t>(f[3 + 2 * i] << 8 | f[4 + 2 * i]));
  return Err::Ok;
}

}  // namespace modbus
