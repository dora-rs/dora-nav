#pragma once

#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace ourrosbag {

// Bounds-checked cursor for little-endian ROS1 and CDR binary streams.
class BinaryReader {
 public:
  BinaryReader(const uint8_t* data, size_t size) : data_(data), size_(size) {}
  explicit BinaryReader(const std::vector<uint8_t>& buf) : data_(buf.data()), size_(buf.size()) {}

  size_t pos() const { return pos_; }
  size_t size() const { return size_; }
  size_t remaining() const { return pos_ <= size_ ? size_ - pos_ : 0; }

  void seek(size_t pos) {
    if (pos > size_) {
      throw std::out_of_range("BinaryReader: seek past end of buffer");
    }
    pos_ = pos;
  }

  void skip(size_t n) {
    if (n > remaining()) {
      throw std::out_of_range("BinaryReader: skip past end of buffer");
    }
    pos_ += n;
  }

  // Aligns relative to an arbitrary CDR origin (typically 4 bytes after encapsulation header).
  void alignFrom(size_t origin, size_t alignment) {
    if (alignment <= 1) return;
    const size_t rel = pos_ - origin;
    const size_t rem = rel % alignment;
    if (rem != 0) {
      skip(alignment - rem);
    }
  }

  uint8_t readU8() {
    ensure(1);
    return data_[pos_++];
  }

  int8_t readI8() {
    return static_cast<int8_t>(readU8());
  }

  uint16_t readU16() {
    ensure(2);
    uint16_t v = 0;
    std::memcpy(&v, data_ + pos_, 2);
    pos_ += 2;
    return v;
  }

  uint32_t readU32() {
    ensure(4);
    uint32_t v = 0;
    std::memcpy(&v, data_ + pos_, 4);
    pos_ += 4;
    return v;
  }

  int32_t readI32() {
    ensure(4);
    int32_t v = 0;
    std::memcpy(&v, data_ + pos_, 4);
    pos_ += 4;
    return v;
  }

  uint64_t readU64() {
    ensure(8);
    uint64_t v = 0;
    std::memcpy(&v, data_ + pos_, 8);
    pos_ += 8;
    return v;
  }

  int64_t readI64() {
    ensure(8);
    int64_t v = 0;
    std::memcpy(&v, data_ + pos_, 8);
    pos_ += 8;
    return v;
  }

  float readF32() {
    ensure(4);
    float v = 0.0F;
    std::memcpy(&v, data_ + pos_, 4);
    pos_ += 4;
    return v;
  }

  double readF64() {
    ensure(8);
    double v = 0.0;
    std::memcpy(&v, data_ + pos_, 8);
    pos_ += 8;
    return v;
  }

  std::vector<uint8_t> readBytes(size_t n) {
    ensure(n);
    std::vector<uint8_t> out(data_ + pos_, data_ + pos_ + n);
    pos_ += n;
    return out;
  }

  std::string readString(size_t n) {
    ensure(n);
    std::string out(reinterpret_cast<const char*>(data_ + pos_), n);
    pos_ += n;
    return out;
  }

  std::string readRos1String() {
    const uint32_t len = readU32();
    return readString(len);
  }

  std::string readCdrString(size_t cdr_origin) {
    alignFrom(cdr_origin, 4);
    const uint32_t len = readU32();
    if (len == 0) return {};
    std::string s = readString(len);
    if (!s.empty() && s.back() == '\0') {
      s.pop_back();
    }
    return s;
  }

 private:
  void ensure(size_t n) const {
    if (n > remaining()) {
      throw std::out_of_range("BinaryReader: unexpected end of buffer");
    }
  }

  const uint8_t* data_ = nullptr;
  size_t size_ = 0;
  size_t pos_ = 0;
};

}  // namespace ourrosbag
