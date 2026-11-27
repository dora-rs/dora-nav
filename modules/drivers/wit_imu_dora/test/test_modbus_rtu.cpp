// Modbus RTU framing for the WIT HWT9073-485 (Hunter SE plan 1, Task 1.4).
#include <gtest/gtest.h>

#include <vector>

#include "modbus_rtu.h"

namespace {
// A valid read response from `slave` for `regs` (big-endian registers, CRC low byte first).
std::vector<uint8_t> response(uint8_t slave, const std::vector<int16_t>& regs) {
  std::vector<uint8_t> f = {slave, 0x03, static_cast<uint8_t>(2 * regs.size())};
  for (int16_t r : regs) {
    f.push_back(static_cast<uint8_t>((static_cast<uint16_t>(r) >> 8) & 0xFF));
    f.push_back(static_cast<uint8_t>(static_cast<uint16_t>(r) & 0xFF));
  }
  const uint16_t crc = modbus::crc16(f.data(), f.size());
  f.push_back(static_cast<uint8_t>(crc & 0xFF));
  f.push_back(static_cast<uint8_t>(crc >> 8));
  return f;
}
}  // namespace

TEST(Modbus, Crc16KnownVector) {  // the classic Modbus example: 01 03 00 00 00 0A -> CRC bytes C5 CD (low first)
  const uint8_t f[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x0A};
  EXPECT_EQ(modbus::crc16(f, 6), 0xCDC5);
}

TEST(Modbus, ReadRequestBytes) {
  const auto r = modbus::readRequest(0x50, 0x34, 6);
  ASSERT_EQ(r.size(), 8u);
  EXPECT_EQ(r[0], 0x50);
  EXPECT_EQ(r[1], 0x03);
  EXPECT_EQ(r[2], 0x00);
  EXPECT_EQ(r[3], 0x34);
  EXPECT_EQ(r[4], 0x00);
  EXPECT_EQ(r[5], 6);
  EXPECT_EQ(r[6] | (r[7] << 8), modbus::crc16(r.data(), 6));
}

TEST(Modbus, ParseOk) {
  std::vector<int16_t> regs;
  EXPECT_EQ(modbus::parseReadResponse(response(0x50, {2048, -2048, 0, 1, -1, 1638}), 0x50, 6, regs), modbus::Err::Ok);
  EXPECT_EQ(regs, (std::vector<int16_t>{2048, -2048, 0, 1, -1, 1638}));
}

TEST(Modbus, ParseErrors) {  // Review Focus 3
  std::vector<int16_t> regs;
  auto f = response(0x50, {1, 2, 3, 4, 5, 6});
  auto bad_crc = f;
  bad_crc.back() ^= 0xFF;
  EXPECT_EQ(modbus::parseReadResponse(bad_crc, 0x50, 6, regs), modbus::Err::BadCrc);
  EXPECT_EQ(modbus::parseReadResponse(response(0x51, {1, 2, 3, 4, 5, 6}), 0x50, 6, regs), modbus::Err::BadSlave);
  EXPECT_EQ(modbus::parseReadResponse(std::vector<uint8_t>(f.begin(), f.begin() + 10), 0x50, 6, regs),
            modbus::Err::Short);
  auto bad_len = f;
  bad_len[2] = 10;
  EXPECT_EQ(modbus::parseReadResponse(bad_len, 0x50, 6, regs), modbus::Err::BadLength);
  std::vector<uint8_t> exception = {0x50, 0x83, 0x02};
  const uint16_t crc = modbus::crc16(exception.data(), 3);
  exception.push_back(crc & 0xFF);
  exception.push_back(crc >> 8);
  EXPECT_EQ(modbus::parseReadResponse(exception, 0x50, 6, regs), modbus::Err::BadFunction);
  EXPECT_EQ(modbus::parseReadResponse({}, 0x50, 6, regs), modbus::Err::Short);
}
