#include "ourrosbag/bag_reader.hpp"
#include "ourrosbag/binary_reader.hpp"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>
#include <vector>

#ifdef OURROSBAG_HAVE_SQLITE3
#include <sqlite3.h>
#endif

#ifdef OURROSBAG_HAVE_BZ2
#include <bzlib.h>
#endif

#ifdef OURROSBAG_HAVE_ZSTD
#include <zstd.h>
#endif

#ifdef OURROSBAG_HAVE_LZ4
#include <lz4frame.h>
#endif

namespace fs = std::filesystem;

namespace ourrosbag {

namespace {

std::string trim(const std::string& s) {
  size_t b = 0;
  while (b < s.size() && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
  size_t e = s.size();
  while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
  return s.substr(b, e - b);
}

std::string unquote(const std::string& s) {
  std::string t = trim(s);
  if (t.size() >= 2 &&
      ((t.front() == '"' && t.back() == '"') || (t.front() == '\'' && t.back() == '\''))) {
    return t.substr(1, t.size() - 2);
  }
  return t;
}

bool readExact(std::ifstream& in, void* dst, size_t n) {
  if (n == 0) return true;
  return static_cast<bool>(in.read(reinterpret_cast<char*>(dst), static_cast<std::streamsize>(n)));
}

void seekAbs(std::ifstream& in, uint64_t offset) {
  in.clear();
  in.seekg(static_cast<std::streamoff>(offset), std::ios::beg);
  if (!in) {
    throw std::runtime_error("Failed seeking to file offset");
  }
}

void skipRel(std::ifstream& in, uint64_t n) {
  if (n == 0) return;
  in.seekg(static_cast<std::streamoff>(n), std::ios::cur);
  if (!in) {
    throw std::runtime_error("Failed skipping bytes in bag stream");
  }
}

uint64_t streamSize(std::ifstream& in) {
  in.clear();
  in.seekg(0, std::ios::end);
  const std::streamoff sz = in.tellg();
  in.seekg(0, std::ios::beg);
  return sz > 0 ? static_cast<uint64_t>(sz) : 0ULL;
}

// ── Optional chunk decompression helpers ─────────────────────────────────────

void decompressBz2(const uint8_t* src, size_t src_len, uint64_t expected_size, std::vector<uint8_t>& dst) {
#ifdef OURROSBAG_HAVE_BZ2
  size_t out_cap = expected_size > 0 ? static_cast<size_t>(expected_size) : std::max<size_t>(src_len * 4, 4096);
  for (int attempt = 0; attempt < 6; ++attempt) {
    dst.resize(out_cap);
    unsigned int dest_len = static_cast<unsigned int>(out_cap);
    const int rc = BZ2_bzBuffToBuffDecompress(
        reinterpret_cast<char*>(dst.data()),
        &dest_len,
        const_cast<char*>(reinterpret_cast<const char*>(src)),
        static_cast<unsigned int>(src_len),
        0,
        0);
    if (rc == BZ_OK) {
      dst.resize(dest_len);
      return;
    }
    if (rc != BZ_OUTBUFF_FULL) {
      throw std::runtime_error("BZ2 chunk decompression failed (code " + std::to_string(rc) + ")");
    }
    out_cap *= 2;
  }
  throw std::runtime_error("BZ2 chunk exceeded decompression buffer limit");
#else
  (void)src; (void)src_len; (void)expected_size; (void)dst;
  throw std::runtime_error("Compressed 'bz2' chunk encountered, but ourrosbag was built without BZip2");
#endif
}

void decompressZstd(const uint8_t* src, size_t src_len, uint64_t expected_size, std::vector<uint8_t>& dst) {
#ifdef OURROSBAG_HAVE_ZSTD
  size_t out_cap = expected_size > 0 ? static_cast<size_t>(expected_size) : 0;
  if (out_cap == 0) {
    const unsigned long long fsz = ZSTD_getFrameContentSize(src, src_len);
    if (fsz != ZSTD_CONTENTSIZE_UNKNOWN && fsz != ZSTD_CONTENTSIZE_ERROR) {
      out_cap = static_cast<size_t>(fsz);
    } else {
      out_cap = std::max<size_t>(src_len * 4, 4096);
    }
  }
  dst.resize(out_cap);
  const size_t rc = ZSTD_decompress(dst.data(), out_cap, src, src_len);
  if (ZSTD_isError(rc)) {
    throw std::runtime_error(std::string("Zstd chunk decompression failed: ") + ZSTD_getErrorName(rc));
  }
  dst.resize(rc);
#else
  (void)src; (void)src_len; (void)expected_size; (void)dst;
  throw std::runtime_error("Compressed 'zstd' chunk encountered, but ourrosbag was built without Zstd");
#endif
}

void decompressLz4Frame(const uint8_t* src, size_t src_len, uint64_t expected_size, std::vector<uint8_t>& dst) {
#ifdef OURROSBAG_HAVE_LZ4
  LZ4F_decompressionContext_t dctx = nullptr;
  const LZ4F_errorCode_t err = LZ4F_createDecompressionContext(&dctx, LZ4F_VERSION);
  if (LZ4F_isError(err)) {
    throw std::runtime_error(std::string("LZ4F context init failed: ") + LZ4F_getErrorName(err));
  }
  struct Guard {
    LZ4F_decompressionContext_t ctx;
    ~Guard() { if (ctx) LZ4F_freeDecompressionContext(ctx); }
  } guard{dctx};

  dst.clear();
  size_t pos = 0;
  std::vector<uint8_t> tmp(expected_size > 0 ? std::min<size_t>(static_cast<size_t>(expected_size), 1 << 20) : 65536);
  if (expected_size > 0) dst.reserve(static_cast<size_t>(expected_size));

  while (pos < src_len) {
    size_t dst_sz = tmp.size();
    size_t src_sz = src_len - pos;
    const size_t hint = LZ4F_decompress(dctx, tmp.data(), &dst_sz, src + pos, &src_sz, nullptr);
    if (LZ4F_isError(hint)) {
      throw std::runtime_error(std::string("LZ4F chunk decompression failed: ") + LZ4F_getErrorName(hint));
    }
    dst.insert(dst.end(), tmp.begin(), tmp.begin() + static_cast<std::ptrdiff_t>(dst_sz));
    pos += src_sz;
    if (hint == 0) break;
    if (src_sz == 0 && dst_sz == 0) break;
  }
#else
  (void)src; (void)src_len; (void)expected_size; (void)dst;
  throw std::runtime_error("Compressed 'lz4' chunk encountered, but ourrosbag was built without LZ4");
#endif
}

// ── ROS1 .bag v2.0 streaming binary reader ───────────────────────────────────

std::map<std::string, std::vector<uint8_t>> parseRos1HeaderFields(const uint8_t* data, size_t len) {
  std::map<std::string, std::vector<uint8_t>> fields;
  BinaryReader r(data, len);
  while (r.remaining() >= 4) {
    const uint32_t flen = r.readU32();
    const auto fbytes = r.readBytes(flen);
    auto eq = std::find(fbytes.begin(), fbytes.end(), static_cast<uint8_t>('='));
    if (eq == fbytes.end()) continue;
    std::string key(fbytes.begin(), eq);
    std::vector<uint8_t> val(eq + 1, fbytes.end());
    fields[std::move(key)] = std::move(val);
  }
  return fields;
}

std::string fieldAsString(const std::map<std::string, std::vector<uint8_t>>& m, const std::string& k) {
  auto it = m.find(k);
  if (it == m.end()) return {};
  return std::string(it->second.begin(), it->second.end());
}

uint8_t fieldAsU8(const std::map<std::string, std::vector<uint8_t>>& m, const std::string& k) {
  auto it = m.find(k);
  if (it == m.end() || it->second.empty()) return 0;
  return it->second[0];
}

uint32_t fieldAsU32(const std::map<std::string, std::vector<uint8_t>>& m, const std::string& k) {
  auto it = m.find(k);
  if (it == m.end() || it->second.size() < 4) return 0;
  uint32_t v = 0;
  std::memcpy(&v, it->second.data(), 4);
  return v;
}

uint64_t fieldAsU64(const std::map<std::string, std::vector<uint8_t>>& m, const std::string& k) {
  auto it = m.find(k);
  if (it == m.end() || it->second.size() < 8) return 0;
  uint64_t v = 0;
  std::memcpy(&v, it->second.data(), 8);
  return v;
}

uint64_t fieldAsTimeNs(const std::map<std::string, std::vector<uint8_t>>& m, const std::string& k) {
  auto it = m.find(k);
  if (it == m.end() || it->second.size() < 8) return 0;
  uint32_t sec = 0, nsec = 0;
  std::memcpy(&sec, it->second.data(), 4);
  std::memcpy(&nsec, it->second.data() + 4, 4);
  return static_cast<uint64_t>(sec) * 1000000000ULL + static_cast<uint64_t>(nsec);
}

struct Ros1Connection {
  uint32_t id = 0;
  std::string topic;
  std::string msgtype;
};

struct Ros1Scratch {
  std::vector<uint8_t> hdr_buf;
  std::vector<uint8_t> data_buf;
  std::vector<uint8_t> decomp_buf;
  RawMessage raw_msg;
};

void scanRos1Buffer(const uint8_t* buf,
                    size_t len,
                    std::map<uint32_t, Ros1Connection>& conns,
                    const std::set<std::string>* filter_set,
                    const MessageCallback* callback,
                    Ros1Scratch& scratch,
                    bool& stop_requested) {
  BinaryReader r(buf, len);
  while (r.remaining() >= 8 && !stop_requested) {
    const uint32_t hlen = r.readU32();
    if (hlen > r.remaining()) {
      throw std::runtime_error("Corrupt ROS1 record: header exceeds chunk buffer");
    }
    const uint8_t* hptr = buf + r.pos();
    r.skip(hlen);
    if (r.remaining() < 4) break;
    const uint32_t dlen = r.readU32();
    if (dlen > r.remaining()) {
      throw std::runtime_error("Corrupt ROS1 record: data exceeds chunk buffer");
    }
    const uint8_t* dptr = buf + r.pos();
    r.skip(dlen);

    const auto hdr = parseRos1HeaderFields(hptr, hlen);
    const uint8_t op = fieldAsU8(hdr, "op");

    if (op == 0x07) {  // CONNECTION
      const uint32_t conn_id = fieldAsU32(hdr, "conn");
      const auto sub = parseRos1HeaderFields(dptr, dlen);
      Ros1Connection c;
      c.id = conn_id;
      c.topic = fieldAsString(sub, "topic");
      if (c.topic.empty()) c.topic = fieldAsString(hdr, "topic");
      c.msgtype = fieldAsString(sub, "type");
      conns[conn_id] = std::move(c);
    } else if (op == 0x02 && callback != nullptr) {  // MESSAGE_DATA
      const uint32_t conn_id = fieldAsU32(hdr, "conn");
      auto cit = conns.find(conn_id);
      if (cit == conns.end()) continue;
      if (filter_set != nullptr && !filter_set->empty() &&
          filter_set->find(cit->second.topic) == filter_set->end()) {
        continue;
      }
      scratch.raw_msg.topic = cit->second.topic;
      scratch.raw_msg.msgtype = cit->second.msgtype;
      scratch.raw_msg.timestamp_ns = fieldAsTimeNs(hdr, "time");
      scratch.raw_msg.bag_version = BagVersion::V2_ROS1;
      scratch.raw_msg.payload.assign(dptr, dptr + dlen);
      if (!(*callback)(scratch.raw_msg)) {
        stop_requested = true;
      }
    }
  }
}

void readRos1BagStreaming(const std::string& path,
                          std::map<std::string, std::string>* topics_out,
                          const std::set<std::string>* filter_set,
                          const MessageCallback* callback) {
  std::ifstream in(path, std::ios::binary);
  if (!in.is_open()) {
    throw std::runtime_error("Cannot open file: " + path);
  }
  const uint64_t fsize = streamSize(in);
  static const char kMagic[] = "#ROSBAG V2.0\n";
  constexpr uint64_t kMagicLen = 13;
  char magic_buf[13] = {};
  if (fsize < kMagicLen || !readExact(in, magic_buf, kMagicLen) ||
      std::memcmp(magic_buf, kMagic, kMagicLen) != 0) {
    throw std::runtime_error("Invalid ROS1 .bag header (expected '#ROSBAG V2.0'): " + path);
  }

  std::map<uint32_t, Ros1Connection> conns;
  Ros1Scratch scratch;
  bool stop = false;
  const bool discover_only = (callback == nullptr);
  bool jumped_to_index = false;

  while (!stop) {
    uint32_t hlen = 0;
    if (!readExact(in, &hlen, 4)) break;
    scratch.hdr_buf.resize(hlen);
    if (!readExact(in, scratch.hdr_buf.data(), hlen)) break;
    uint32_t dlen = 0;
    if (!readExact(in, &dlen, 4)) {
      throw std::runtime_error("Corrupt ROS1 bag record: missing data length");
    }

    const auto hdr = parseRos1HeaderFields(scratch.hdr_buf.data(), hlen);
    const uint8_t op = fieldAsU8(hdr, "op");

    if (discover_only && op == 0x03 && !jumped_to_index) {  // BAG_HEADER
      const uint64_t index_pos = fieldAsU64(hdr, "index_pos");
      skipRel(in, dlen);
      if (index_pos > kMagicLen && index_pos < fsize) {
        seekAbs(in, index_pos);
        jumped_to_index = true;
      }
      continue;
    }

    if (op == 0x07) {  // CONNECTION
      scratch.data_buf.resize(dlen);
      if (!readExact(in, scratch.data_buf.data(), dlen)) {
        throw std::runtime_error("Corrupt ROS1 CONNECTION record");
      }
      const uint32_t conn_id = fieldAsU32(hdr, "conn");
      const auto sub = parseRos1HeaderFields(scratch.data_buf.data(), dlen);
      Ros1Connection c;
      c.id = conn_id;
      c.topic = fieldAsString(sub, "topic");
      if (c.topic.empty()) c.topic = fieldAsString(hdr, "topic");
      c.msgtype = fieldAsString(sub, "type");
      conns[conn_id] = std::move(c);
    } else if (op == 0x05) {  // CHUNK
      if (discover_only && jumped_to_index) {
        skipRel(in, dlen);
        continue;
      }
      if (discover_only && !conns.empty()) {
        // Unindexed bag with top-level connections already seen; skip chunk payload.
        skipRel(in, dlen);
        continue;
      }
      scratch.data_buf.resize(dlen);
      if (!readExact(in, scratch.data_buf.data(), dlen)) {
        throw std::runtime_error("Corrupt ROS1 CHUNK record");
      }
      const std::string comp = fieldAsString(hdr, "compression");
      const uint32_t uncomp_size = fieldAsU32(hdr, "size");
      const uint8_t* chunk_ptr = scratch.data_buf.data();
      size_t chunk_len = dlen;

      if (comp == "bz2") {
        decompressBz2(scratch.data_buf.data(), dlen, uncomp_size, scratch.decomp_buf);
        chunk_ptr = scratch.decomp_buf.data();
        chunk_len = scratch.decomp_buf.size();
      } else if (comp == "lz4") {
        decompressLz4Frame(scratch.data_buf.data(), dlen, uncomp_size, scratch.decomp_buf);
        chunk_ptr = scratch.decomp_buf.data();
        chunk_len = scratch.decomp_buf.size();
      } else if (!comp.empty() && comp != "none") {
        throw std::runtime_error("Unsupported ROS1 bag chunk compression: " + comp);
      }

      scanRos1Buffer(chunk_ptr, chunk_len, conns, filter_set, callback, scratch, stop);
    } else if (op == 0x02 && callback != nullptr) {  // Top-level MESSAGE_DATA (un-chunked bags)
      const uint32_t conn_id = fieldAsU32(hdr, "conn");
      auto cit = conns.find(conn_id);
      if (cit == conns.end() ||
          (filter_set != nullptr && !filter_set->empty() &&
           filter_set->find(cit->second.topic) == filter_set->end())) {
        skipRel(in, dlen);
        continue;
      }
      scratch.raw_msg.topic = cit->second.topic;
      scratch.raw_msg.msgtype = cit->second.msgtype;
      scratch.raw_msg.timestamp_ns = fieldAsTimeNs(hdr, "time");
      scratch.raw_msg.bag_version = BagVersion::V2_ROS1;
      scratch.raw_msg.payload.resize(dlen);
      if (!readExact(in, scratch.raw_msg.payload.data(), dlen)) {
        throw std::runtime_error("Corrupt ROS1 MESSAGE_DATA record");
      }
      if (!(*callback)(scratch.raw_msg)) {
        stop = true;
      }
    } else {
      skipRel(in, dlen);
    }
  }

  if (topics_out != nullptr) {
    for (const auto& [id, c] : conns) {
      (void)id;
      if (!c.topic.empty()) {
        (*topics_out)[c.topic] = c.msgtype;
      }
    }
  }
}

// ── ROS2 MCAP v0 streaming binary reader ─────────────────────────────────────

std::string readMcapString(BinaryReader& r) {
  const uint32_t len = r.readU32();
  return r.readString(len);
}

struct McapState {
  std::map<uint16_t, std::string> schemas;
  std::map<uint16_t, std::pair<uint16_t, std::string>> channels;
};

struct McapScratch {
  std::vector<uint8_t> rec_buf;
  std::vector<uint8_t> decomp_buf;
  RawMessage raw_msg;
};

void scanMcapBuffer(const uint8_t* buf,
                    size_t len,
                    McapState& state,
                    const std::set<std::string>* filter_set,
                    const MessageCallback* callback,
                    McapScratch& scratch,
                    bool& stop_requested) {
  BinaryReader r(buf, len);
  while (r.remaining() >= 9 && !stop_requested) {
    const uint8_t op = r.readU8();
    const uint64_t rlen = r.readU64();
    if (rlen > r.remaining()) {
      throw std::runtime_error("Corrupt MCAP record: length exceeds chunk buffer");
    }
    const uint8_t* rptr = buf + r.pos();
    r.skip(static_cast<size_t>(rlen));

    if (op == 0x02 || (callback != nullptr && op == 0x0F)) {  // Footer or DataEnd
      break;
    } else if (op == 0x03) {  // Schema
      BinaryReader sr(rptr, static_cast<size_t>(rlen));
      const uint16_t sid = sr.readU16();
      state.schemas[sid] = readMcapString(sr);
    } else if (op == 0x04) {  // Channel
      BinaryReader cr(rptr, static_cast<size_t>(rlen));
      const uint16_t cid = cr.readU16();
      const uint16_t sid = cr.readU16();
      state.channels[cid] = {sid, readMcapString(cr)};
    } else if (op == 0x05 && callback != nullptr) {  // Message
      BinaryReader mr(rptr, static_cast<size_t>(rlen));
      const uint16_t cid = mr.readU16();
      (void)mr.readU32();  // sequence
      const uint64_t log_time = mr.readU64();
      (void)mr.readU64();  // publish_time
      auto cit = state.channels.find(cid);
      if (cit == state.channels.end()) continue;
      const std::string& topic = cit->second.second;
      if (filter_set != nullptr && !filter_set->empty() && filter_set->find(topic) == filter_set->end()) {
        continue;
      }
      std::string msgtype;
      auto sit = state.schemas.find(cit->second.first);
      if (sit != state.schemas.end()) msgtype = sit->second;

      scratch.raw_msg.topic = topic;
      scratch.raw_msg.msgtype = std::move(msgtype);
      scratch.raw_msg.timestamp_ns = log_time;
      scratch.raw_msg.bag_version = BagVersion::V3_ROS2;
      scratch.raw_msg.payload.assign(rptr + mr.pos(), rptr + static_cast<size_t>(rlen));
      if (!(*callback)(scratch.raw_msg)) {
        stop_requested = true;
      }
    }
  }
}

void readMcapStreaming(const std::string& path,
                       std::map<std::string, std::string>* topics_out,
                       const std::set<std::string>* filter_set,
                       const MessageCallback* callback) {
  std::ifstream in(path, std::ios::binary);
  if (!in.is_open()) {
    throw std::runtime_error("Cannot open file: " + path);
  }
  const uint64_t fsize = streamSize(in);
  static const uint8_t kMcapMagic[8] = {0x89, 'M', 'C', 'A', 'P', '0', '\r', '\n'};
  uint8_t magic_buf[8] = {};
  if (fsize < 16 || !readExact(in, magic_buf, 8) || std::memcmp(magic_buf, kMcapMagic, 8) != 0) {
    throw std::runtime_error("Invalid MCAP magic bytes: " + path);
  }

  uint64_t data_end_limit = fsize;
  if (fsize >= 16) {
    seekAbs(in, fsize - 8);
    if (readExact(in, magic_buf, 8) && std::memcmp(magic_buf, kMcapMagic, 8) == 0) {
      data_end_limit = fsize - 8;
    }
  }

  McapState state;
  McapScratch scratch;
  bool stop = false;
  const bool discover_only = (callback == nullptr);
  uint64_t start_offset = 8;

  // O(1) summary discovery via MCAP Footer at EOF - 37 (8 magic + 20 Footer payload + 9 record header)
  if (discover_only && data_end_limit >= 8 + 29) {
    seekAbs(in, data_end_limit - 29);
    uint8_t fop = 0;
    uint64_t flen = 0;
    if (readExact(in, &fop, 1) && readExact(in, &flen, 8) && fop == 0x02 && flen == 20) {
      uint64_t summary_start = 0;
      uint64_t summary_offset_start = 0;
      uint32_t summary_crc = 0;
      if (readExact(in, &summary_start, 8) && readExact(in, &summary_offset_start, 8) &&
          readExact(in, &summary_crc, 4)) {
        if (summary_start >= 8 && summary_start < data_end_limit - 29) {
          start_offset = summary_start;
        }
      }
    }
  }

  seekAbs(in, start_offset);

  while (!stop) {
    const std::streamoff cur_off = in.tellg();
    if (cur_off < 0 || static_cast<uint64_t>(cur_off) + 9 > data_end_limit) break;

    uint8_t op = 0;
    uint64_t rlen = 0;
    if (!readExact(in, &op, 1) || !readExact(in, &rlen, 8)) break;
    if (static_cast<uint64_t>(cur_off) + 9 + rlen > data_end_limit) {
      throw std::runtime_error("Corrupt MCAP record: length exceeds file");
    }

    if (op == 0x02 || (!discover_only && op == 0x0F)) {
      break;
    }

    if (op == 0x03) {  // Schema
      scratch.rec_buf.resize(static_cast<size_t>(rlen));
      if (!readExact(in, scratch.rec_buf.data(), scratch.rec_buf.size())) break;
      BinaryReader sr(scratch.rec_buf);
      const uint16_t sid = sr.readU16();
      state.schemas[sid] = readMcapString(sr);
    } else if (op == 0x04) {  // Channel
      scratch.rec_buf.resize(static_cast<size_t>(rlen));
      if (!readExact(in, scratch.rec_buf.data(), scratch.rec_buf.size())) break;
      BinaryReader cr(scratch.rec_buf);
      const uint16_t cid = cr.readU16();
      const uint16_t sid = cr.readU16();
      state.channels[cid] = {sid, readMcapString(cr)};
    } else if (op == 0x06) {  // Chunk
      if (discover_only) {
        skipRel(in, rlen);
        continue;
      }
      // Chunk header: start(8) + end(8) + uncomp_size(8) + crc(4) + comp_len(4) + comp + records_len(8)
      uint64_t msg_start = 0, msg_end = 0, uncomp_size = 0;
      uint32_t uncomp_crc = 0, comp_len = 0;
      if (!readExact(in, &msg_start, 8) || !readExact(in, &msg_end, 8) ||
          !readExact(in, &uncomp_size, 8) || !readExact(in, &uncomp_crc, 4) ||
          !readExact(in, &comp_len, 4)) {
        throw std::runtime_error("Corrupt MCAP Chunk header");
      }
      (void)msg_start; (void)msg_end; (void)uncomp_crc;
      std::string comp(comp_len, '\0');
      if (comp_len > 0 && !readExact(in, comp.data(), comp_len)) {
        throw std::runtime_error("Corrupt MCAP Chunk compression string");
      }
      uint64_t records_len = 0;
      if (!readExact(in, &records_len, 8)) {
        throw std::runtime_error("Corrupt MCAP Chunk records_len");
      }
      scratch.rec_buf.resize(static_cast<size_t>(records_len));
      if (!readExact(in, scratch.rec_buf.data(), scratch.rec_buf.size())) {
        throw std::runtime_error("Truncated MCAP Chunk payload");
      }

      const uint8_t* rec_ptr = scratch.rec_buf.data();
      size_t rec_bytes = scratch.rec_buf.size();
      if (comp == "zstd") {
        decompressZstd(scratch.rec_buf.data(), scratch.rec_buf.size(), uncomp_size, scratch.decomp_buf);
        rec_ptr = scratch.decomp_buf.data();
        rec_bytes = scratch.decomp_buf.size();
      } else if (comp == "lz4") {
        decompressLz4Frame(scratch.rec_buf.data(), scratch.rec_buf.size(), uncomp_size, scratch.decomp_buf);
        rec_ptr = scratch.decomp_buf.data();
        rec_bytes = scratch.decomp_buf.size();
      } else if (!comp.empty() && comp != "none") {
        throw std::runtime_error("Unsupported MCAP chunk compression: " + comp);
      }

      scanMcapBuffer(rec_ptr, rec_bytes, state, filter_set, callback, scratch, stop);
    } else if (op == 0x05 && callback != nullptr) {  // Unchunked Message
      if (rlen < 22) {
        skipRel(in, rlen);
        continue;
      }
      uint16_t cid = 0;
      uint32_t seq = 0;
      uint64_t log_time = 0, pub_time = 0;
      if (!readExact(in, &cid, 2) || !readExact(in, &seq, 4) ||
          !readExact(in, &log_time, 8) || !readExact(in, &pub_time, 8)) {
        break;
      }
      (void)seq; (void)pub_time;
      const uint64_t payload_len = rlen - 22;
      auto cit = state.channels.find(cid);
      if (cit == state.channels.end() ||
          (filter_set != nullptr && !filter_set->empty() &&
           filter_set->find(cit->second.second) == filter_set->end())) {
        skipRel(in, payload_len);
        continue;
      }
      std::string msgtype;
      auto sit = state.schemas.find(cit->second.first);
      if (sit != state.schemas.end()) msgtype = sit->second;

      scratch.raw_msg.topic = cit->second.second;
      scratch.raw_msg.msgtype = std::move(msgtype);
      scratch.raw_msg.timestamp_ns = log_time;
      scratch.raw_msg.bag_version = BagVersion::V3_ROS2;
      scratch.raw_msg.payload.resize(static_cast<size_t>(payload_len));
      if (!readExact(in, scratch.raw_msg.payload.data(), scratch.raw_msg.payload.size())) break;
      if (!(*callback)(scratch.raw_msg)) {
        stop = true;
      }
    } else {
      skipRel(in, rlen);
    }
  }

  if (topics_out != nullptr) {
    for (const auto& [cid, info] : state.channels) {
      (void)cid;
      std::string msgtype;
      auto sit = state.schemas.find(info.first);
      if (sit != state.schemas.end()) msgtype = sit->second;
      (*topics_out)[info.second] = msgtype;
    }
  }
}

#ifdef OURROSBAG_HAVE_SQLITE3
void readSqlite3File(const std::string& path,
                     std::map<std::string, std::string>* topics_out,
                     const std::set<std::string>* filter_set,
                     const MessageCallback* callback) {
  sqlite3* db = nullptr;
  if (sqlite3_open_v2(path.c_str(), &db, SQLITE_OPEN_READONLY, nullptr) != SQLITE_OK) {
    std::string err = db ? sqlite3_errmsg(db) : "unknown error";
    if (db) sqlite3_close(db);
    throw std::runtime_error("Failed to open SQLite3 bag '" + path + "': " + err);
  }

  auto close_db = [&]() { sqlite3_close(db); };
  sqlite3_stmt* stmt = nullptr;
  if (topics_out != nullptr) {
    if (sqlite3_prepare_v2(db, "SELECT name, type FROM topics", -1, &stmt, nullptr) == SQLITE_OK) {
      while (sqlite3_step(stmt) == SQLITE_ROW) {
        const char* n = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 0));
        const char* t = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 1));
        if (n) (*topics_out)[n] = t ? t : "";
      }
      sqlite3_finalize(stmt);
    }
  }

  if (callback != nullptr) {
    const char* q =
        "SELECT t.name, t.type, m.timestamp, m.data "
        "FROM messages m JOIN topics t ON m.topic_id = t.id ORDER BY m.timestamp ASC";
    if (sqlite3_prepare_v2(db, q, -1, &stmt, nullptr) != SQLITE_OK) {
      std::string err = sqlite3_errmsg(db);
      close_db();
      throw std::runtime_error("SQLite3 query failed: " + err);
    }
    RawMessage msg;
    while (sqlite3_step(stmt) == SQLITE_ROW) {
      const char* n = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 0));
      const char* t = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 1));
      std::string topic = n ? n : "";
      if (filter_set != nullptr && !filter_set->empty() && filter_set->find(topic) == filter_set->end()) {
        continue;
      }
      msg.topic = std::move(topic);
      msg.msgtype = t ? t : "";
      msg.timestamp_ns = static_cast<uint64_t>(sqlite3_column_int64(stmt, 2));
      msg.bag_version = BagVersion::V3_ROS2;
      const auto* blob = static_cast<const uint8_t*>(sqlite3_column_blob(stmt, 3));
      const int blob_sz = sqlite3_column_bytes(stmt, 3);
      if (blob && blob_sz > 0) {
        msg.payload.assign(blob, blob + blob_sz);
      } else {
        msg.payload.clear();
      }
      if (!(*callback)(msg)) break;
    }
    sqlite3_finalize(stmt);
  }
  close_db();
}
#endif

std::vector<std::string> resolveV3DataFiles(const std::string& dir, const V3Metadata& meta) {
  std::vector<std::string> out;
  for (const auto& rel : meta.relative_file_paths) {
    fs::path p = fs::path(dir) / rel;
    if (fs::exists(p)) out.push_back(p.string());
  }
  if (!out.empty()) return out;

  for (const auto& entry : fs::directory_iterator(dir)) {
    if (!entry.is_regular_file()) continue;
    const auto ext = entry.path().extension().string();
    if (ext == ".mcap" || ext == ".db3") {
      out.push_back(entry.path().string());
    }
  }
  std::sort(out.begin(), out.end());
  return out;
}

}  // namespace

bool isV3Directory(const std::string& path) {
  std::error_code ec;
  if (!fs::is_directory(path, ec)) return false;
  return fs::exists(fs::path(path) / "metadata.yaml", ec);
}

V3Metadata readV3Metadata(const std::string& dir_path) {
  V3Metadata meta;
  const fs::path meta_path = fs::path(dir_path) / "metadata.yaml";
  std::ifstream in(meta_path);
  if (!in.is_open()) return meta;

  bool in_bag_info = false;
  bool in_duration = false;
  bool in_rel_paths = false;
  bool in_topics = false;
  TopicInfo current_topic;
  bool has_current_topic = false;

  std::string line;
  while (std::getline(in, line)) {
    const std::string t = trim(line);
    if (t.empty() || t[0] == '#') continue;

    if (t == "rosbag2_bagfile_information:") {
      in_bag_info = true;
      continue;
    }
    if (!in_bag_info) continue;

    if (t.rfind("storage_identifier:", 0) == 0) {
      meta.storage_identifier = unquote(t.substr(19));
      in_duration = in_rel_paths = in_topics = false;
    } else if (t.rfind("duration:", 0) == 0) {
      const std::string rest = trim(t.substr(9));
      if (!rest.empty()) {
        meta.duration_ns = std::stoull(unquote(rest));
        in_duration = false;
      } else {
        in_duration = true;
      }
      in_rel_paths = in_topics = false;
    } else if (in_duration && t.rfind("nanoseconds:", 0) == 0) {
      meta.duration_ns = std::stoull(unquote(t.substr(12)));
      in_duration = false;
    } else if (t.rfind("message_count:", 0) == 0) {
      const uint64_t val = std::stoull(unquote(t.substr(14)));
      if (in_topics && has_current_topic) {
        current_topic.message_count = val;
      } else {
        meta.message_count = val;
      }
    } else if (t.rfind("relative_file_paths:", 0) == 0) {
      in_rel_paths = true;
      in_duration = in_topics = false;
    } else if (in_rel_paths && t.rfind("-", 0) == 0) {
      const std::string p = unquote(t.substr(1));
      if (!p.empty()) meta.relative_file_paths.push_back(p);
    } else if (t.rfind("topics_with_message_count:", 0) == 0) {
      in_topics = true;
      in_rel_paths = in_duration = false;
    } else if (in_topics) {
      if (t.rfind("- topic_metadata:", 0) == 0) {
        if (has_current_topic && !current_topic.name.empty()) {
          meta.topics.push_back(current_topic);
        }
        current_topic = TopicInfo{};
        has_current_topic = true;
      } else if (has_current_topic && t.rfind("name:", 0) == 0) {
        current_topic.name = unquote(t.substr(5));
      } else if (has_current_topic && t.rfind("type:", 0) == 0) {
        current_topic.msgtype = unquote(t.substr(5));
      }
    }
  }
  if (has_current_topic && !current_topic.name.empty()) {
    meta.topics.push_back(current_topic);
  }
  return meta;
}

BagReader::BagReader(const BagConfig& config) : path_(config.bag_path), topics_(config.topics) {
  version_ = detectVersion();
  validate();
  if (version_ == BagVersion::V3_ROS2) {
    v3_meta_ = readV3Metadata(path_);
    std::cout << "[BagReader] Detected ROSbag v3 (ROS2)\n"
              << "[BagReader]   storage : " << v3_meta_.storage_identifier << "\n";
    if (v3_meta_.duration_ns > 0) {
      std::cout << "[BagReader]   duration: " << (static_cast<double>(v3_meta_.duration_ns) / 1e9) << "s\n";
    }
    if (v3_meta_.message_count > 0) {
      std::cout << "[BagReader]   messages: " << v3_meta_.message_count << "\n";
    }
  } else {
    std::cout << "[BagReader] Detected ROSbag v2 (ROS1)\n";
  }
}

BagVersion BagReader::detectVersion() const {
  if (isV3Directory(path_)) return BagVersion::V3_ROS2;
  const fs::path p(path_);
  if (p.extension() == ".bag") return BagVersion::V2_ROS1;
  std::error_code ec;
  if (fs::is_directory(p, ec)) return BagVersion::V3_ROS2;
  return BagVersion::V2_ROS1;
}

void BagReader::validate() const {
  std::error_code ec;
  if (!fs::exists(path_, ec)) {
    throw std::runtime_error("Bag not found: " + path_);
  }
  if (version_ == BagVersion::V2_ROS1) {
    if (fs::path(path_).extension() != ".bag") {
      throw std::invalid_argument("Not a .bag file: " + path_);
    }
  } else {
    const fs::path meta_path = fs::path(path_) / "metadata.yaml";
    if (!fs::exists(meta_path, ec)) {
      throw std::runtime_error("Directory '" + path_ +
                               "' looks like a ROS2 bag but is missing metadata.yaml");
    }
    std::ifstream in(meta_path);
    std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (content.find("rosbag2_bagfile_information") == std::string::npos) {
      throw std::invalid_argument("metadata.yaml in '" + path_ +
                                  "' does not contain rosbag2_bagfile_information");
    }
  }
}

std::map<std::string, std::string> BagReader::availableTopics() const {
  std::map<std::string, std::string> topics;
  if (version_ == BagVersion::V2_ROS1) {
    readRos1BagStreaming(path_, &topics, nullptr, nullptr);
    return topics;
  }

  for (const auto& t : v3_meta_.topics) {
    if (!t.name.empty()) topics[t.name] = t.msgtype;
  }
  if (!topics.empty()) return topics;

  for (const auto& file : resolveV3DataFiles(path_, v3_meta_)) {
    const auto ext = fs::path(file).extension().string();
    if (ext == ".mcap") {
      readMcapStreaming(file, &topics, nullptr, nullptr);
    } else if (ext == ".db3") {
#ifdef OURROSBAG_HAVE_SQLITE3
      readSqlite3File(file, &topics, nullptr, nullptr);
#else
      throw std::runtime_error("SQLite3 (.db3) support was not enabled at CMake configure time");
#endif
    }
  }
  return topics;
}

std::vector<std::string> BagReader::filterTopics(
    const std::map<std::string, std::string>& available) const {
  std::vector<std::string> selected;
  if (topics_.empty()) {
    for (const auto& [name, _] : available) {
      selected.push_back(name);
    }
    return selected;
  }
  for (const auto& t : topics_) {
    if (available.find(t) != available.end()) {
      selected.push_back(t);
    }
  }
  return selected;
}

size_t BagReader::readMessages(const MessageCallback& callback) const {
  const std::set<std::string> filter_set(topics_.begin(), topics_.end());

  size_t count = 0;
  MessageCallback counting_cb = [&](const RawMessage& msg) -> bool {
    ++count;
    return callback(msg);
  };

  if (version_ == BagVersion::V2_ROS1) {
    readRos1BagStreaming(path_, nullptr, &filter_set, &counting_cb);
    return count;
  }

  for (const auto& file : resolveV3DataFiles(path_, v3_meta_)) {
    const auto ext = fs::path(file).extension().string();
    if (ext == ".mcap") {
      readMcapStreaming(file, nullptr, &filter_set, &counting_cb);
    } else if (ext == ".db3") {
#ifdef OURROSBAG_HAVE_SQLITE3
      readSqlite3File(file, nullptr, &filter_set, &counting_cb);
#else
      throw std::runtime_error("SQLite3 (.db3) support was not enabled at CMake configure time");
#endif
    }
  }
  return count;
}

}  // namespace ourrosbag
