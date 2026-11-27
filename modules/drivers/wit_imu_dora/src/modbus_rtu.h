// Modbus RTU framing (function 0x03, read holding registers) for the WIT HWT9073-485.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace modbus {

// CRC-16/MODBUS (poly 0xA001 reflected, init 0xFFFF); on the wire low byte first.
uint16_t crc16(const uint8_t* data, size_t len);

// slave, 0x03, start (big-endian), count (big-endian), CRC.
std::vector<uint8_t> readRequest(uint8_t slave, uint16_t start, uint16_t count);

enum class Err { Ok, Short, BadCrc, BadSlave, BadFunction, BadLength };

// A read response: slave, 0x03, byte count 2*count, registers (big-endian int16), CRC. regs is set on Ok only.
Err parseReadResponse(const std::vector<uint8_t>& frame, uint8_t slave, uint16_t count, std::vector<int16_t>& regs);

}  // namespace modbus
