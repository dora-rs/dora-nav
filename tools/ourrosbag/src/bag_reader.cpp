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

std::vector<uint8_t> readWholeFile(const std::string& path) {
  std::ifstream f(path, std::ios::binary | std::ios::ate);
  if (!f.is_open()) {
    throw std::runtime_error("Cannot open file: " + path);
  }
  const std::streamsize sz = f.tellg();
  if (sz < 0) return {};
  f.seekg(0, std::ios::beg);
  std::vector<uint8_t> buf(static_cast<size_t>(sz));
  if (sz > 0 && !f.read(reinterpret_cast<char*>(buf.data()), sz)) {
    throw std::runtime_error("Failed reading file: " + path);
  }
  return buf;
}

// ── ROS1 .bag v2.0 binary reader ─────────────────────────────────────────────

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

void scanRos1Records(const uint8_t* buf,
                     size_t len,
                     std::map<uint32_t, Ros1Connection>& conns,
                     const std::set<std::string>* filter_set,
                     const MessageCallback* callback,
                     bool& stop_requested) {
  BinaryReader r(buf, len);
  while (r.remaining() >= 8 && !stop_requested) {
    const uint32_t hlen = r.readU32();
    const auto hbytes = r.readBytes(hlen);
    const uint32_t dlen = r.readU32();
    if (dlen > r.remaining()) {
      throw std::runtime_error("Corrupt ROS1 bag record: data exceeds buffer");
    }
    const uint8_t* dptr = buf + r.pos();
    r.skip(dlen);

    const auto hdr = parseRos1HeaderFields(hbytes.data(), hbytes.size());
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
    } else if (op == 0x05) {  // CHUNK
      const std::string comp = fieldAsString(hdr, "compression");
      if (!comp.empty() && comp != "none") {
        throw std::runtime_error("Compressed ROS1 bag chunk '" + comp +
                                 "' is not supported without codec support; use uncompressed bags");
      }
      scanRos1Records(dptr, dlen, conns, filter_set, callback, stop_requested);
    } else if (op == 0x02 && callback != nullptr) {  // MESSAGE_DATA
      const uint32_t conn_id = fieldAsU32(hdr, "conn");
      auto cit = conns.find(conn_id);
      if (cit == conns.end()) continue;
      if (filter_set != nullptr && !filter_set->empty() &&
          filter_set->find(cit->second.topic) == filter_set->end()) {
        continue;
      }
      RawMessage msg;
      msg.topic = cit->second.topic;
      msg.msgtype = cit->second.msgtype;
      msg.timestamp_ns = fieldAsTimeNs(hdr, "time");
      msg.bag_version = BagVersion::V2_ROS1;
      msg.payload.assign(dptr, dptr + dlen);
      if (!(*callback)(msg)) {
        stop_requested = true;
      }
    }
  }
}

void readRos1Bag(const std::string& path,
                 std::map<std::string, std::string>& topics_out,
                 const std::set<std::string>* filter_set,
                 const MessageCallback* callback) {
  const auto bytes = readWholeFile(path);
  static const char kMagic[] = "#ROSBAG V2.0\n";
  constexpr size_t kMagicLen = 13;
  if (bytes.size() < kMagicLen || std::memcmp(bytes.data(), kMagic, kMagicLen) != 0) {
    throw std::runtime_error("Invalid ROS1 .bag header (expected '#ROSBAG V2.0'): " + path);
  }
  std::map<uint32_t, Ros1Connection> conns;
  bool stop = false;
  scanRos1Records(bytes.data() + kMagicLen, bytes.size() - kMagicLen, conns, filter_set, callback, stop);
  for (const auto& [id, c] : conns) {
    (void)id;
    if (!c.topic.empty()) {
      topics_out[c.topic] = c.msgtype;
    }
  }
}

// ── ROS2 MCAP v0 binary reader ───────────────────────────────────────────────

std::string readMcapString(BinaryReader& r) {
  const uint32_t len = r.readU32();
  return r.readString(len);
}

struct McapState {
  std::map<uint16_t, std::string> schemas;  // schema_id -> schema name (msgtype)
  std::map<uint16_t, std::pair<uint16_t, std::string>> channels;  // channel_id -> (schema_id, topic)
};

void scanMcapRecords(const uint8_t* buf,
                     size_t len,
                     McapState& state,
                     const std::set<std::string>* filter_set,
                     const MessageCallback* callback,
                     bool& stop_requested) {
  BinaryReader r(buf, len);
  while (r.remaining() >= 9 && !stop_requested) {
    const uint8_t op = r.readU8();
    const uint64_t rlen = r.readU64();
    if (rlen > r.remaining()) {
      throw std::runtime_error("Corrupt MCAP record: length exceeds buffer");
    }
    const uint8_t* rptr = buf + r.pos();
    r.skip(static_cast<size_t>(rlen));

    if (op == 0x02 || op == 0x0F) {  // Footer or DataEnd
      if (callback != nullptr && op == 0x0F) break;
      if (op == 0x02) break;
    } else if (op == 0x03) {  // Schema
      BinaryReader sr(rptr, static_cast<size_t>(rlen));
      const uint16_t sid = sr.readU16();
      const std::string name = readMcapString(sr);
      state.schemas[sid] = name;
    } else if (op == 0x04) {  // Channel
      BinaryReader cr(rptr, static_cast<size_t>(rlen));
      const uint16_t cid = cr.readU16();
      const uint16_t sid = cr.readU16();
      const std::string topic = readMcapString(cr);
      state.channels[cid] = {sid, topic};
    } else if (op == 0x06) {  // Chunk
      BinaryReader kr(rptr, static_cast<size_t>(rlen));
      (void)kr.readU64();  // message_start_time
      (void)kr.readU64();  // message_end_time
      (void)kr.readU64();  // uncompressed_size
      (void)kr.readU32();  // uncompressed_crc
      const std::string comp = readMcapString(kr);
      const uint64_t records_len = kr.readU64();
      if (!comp.empty() && comp != "none") {
        throw std::runtime_error("Compressed MCAP chunk '" + comp +
                                 "' is not supported without codec support; use uncompressed MCAP");
      }
      if (records_len > kr.remaining()) {
        throw std::runtime_error("Corrupt MCAP chunk: records_len exceeds chunk");
      }
      scanMcapRecords(rptr + kr.pos(), static_cast<size_t>(records_len), state, filter_set, callback, stop_requested);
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

      RawMessage msg;
      msg.topic = topic;
      msg.msgtype = msgtype;
      msg.timestamp_ns = log_time;
      msg.bag_version = BagVersion::V3_ROS2;
      msg.payload.assign(rptr + mr.pos(), rptr + static_cast<size_t>(rlen));
      if (!(*callback)(msg)) {
        stop_requested = true;
      }
    }
  }
}

void readMcapFile(const std::string& path,
                  std::map<std::string, std::string>& topics_out,
                  const std::set<std::string>* filter_set,
                  const MessageCallback* callback) {
  const auto bytes = readWholeFile(path);
  static const uint8_t kMcapMagic[8] = {0x89, 'M', 'C', 'A', 'P', '0', '\r', '\n'};
  if (bytes.size() < 16 || std::memcmp(bytes.data(), kMcapMagic, 8) != 0) {
    throw std::runtime_error("Invalid MCAP magic bytes: " + path);
  }
  // Strip trailing 8-byte magic if present at EOF.
  size_t end_len = bytes.size();
  if (end_len >= 16 && std::memcmp(bytes.data() + end_len - 8, kMcapMagic, 8) == 0) {
    end_len -= 8;
  }
  McapState state;
  bool stop = false;
  scanMcapRecords(bytes.data() + 8, end_len - 8, state, filter_set, callback, stop);
  for (const auto& [cid, info] : state.channels) {
    (void)cid;
    std::string msgtype;
    auto sit = state.schemas.find(info.first);
    if (sit != state.schemas.end()) msgtype = sit->second;
    topics_out[info.second] = msgtype;
  }
}

#ifdef OURROSBAG_HAVE_SQLITE3
void readSqlite3File(const std::string& path,
                     std::map<std::string, std::string>& topics_out,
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
  if (sqlite3_prepare_v2(db, "SELECT name, type FROM topics", -1, &stmt, nullptr) == SQLITE_OK) {
    while (sqlite3_step(stmt) == SQLITE_ROW) {
      const char* n = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 0));
      const char* t = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 1));
      if (n) topics_out[n] = t ? t : "";
    }
    sqlite3_finalize(stmt);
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
    while (sqlite3_step(stmt) == SQLITE_ROW) {
      const char* n = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 0));
      const char* t = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 1));
      std::string topic = n ? n : "";
      if (filter_set != nullptr && !filter_set->empty() && filter_set->find(topic) == filter_set->end()) {
        continue;
      }
      RawMessage msg;
      msg.topic = std::move(topic);
      msg.msgtype = t ? t : "";
      msg.timestamp_ns = static_cast<uint64_t>(sqlite3_column_int64(stmt, 2));
      msg.bag_version = BagVersion::V3_ROS2;
      const auto* blob = static_cast<const uint8_t*>(sqlite3_column_blob(stmt, 3));
      const int blob_sz = sqlite3_column_bytes(stmt, 3);
      if (blob && blob_sz > 0) {
        msg.payload.assign(blob, blob + blob_sz);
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
    readRos1Bag(path_, topics, nullptr, nullptr);
    return topics;
  }

  for (const auto& t : v3_meta_.topics) {
    if (!t.name.empty()) topics[t.name] = t.msgtype;
  }
  if (!topics.empty()) return topics;

  for (const auto& file : resolveV3DataFiles(path_, v3_meta_)) {
    const auto ext = fs::path(file).extension().string();
    if (ext == ".mcap") {
      readMcapFile(file, topics, nullptr, nullptr);
    } else if (ext == ".db3") {
#ifdef OURROSBAG_HAVE_SQLITE3
      readSqlite3File(file, topics, nullptr, nullptr);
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
  const auto available = availableTopics();
  const auto selected_vec = filterTopics(available);
  const std::set<std::string> filter_set(selected_vec.begin(), selected_vec.end());

  size_t count = 0;
  MessageCallback counting_cb = [&](const RawMessage& msg) -> bool {
    ++count;
    return callback(msg);
  };

  if (version_ == BagVersion::V2_ROS1) {
    std::map<std::string, std::string> dummy;
    readRos1Bag(path_, dummy, &filter_set, &counting_cb);
    return count;
  }

  for (const auto& file : resolveV3DataFiles(path_, v3_meta_)) {
    const auto ext = fs::path(file).extension().string();
    std::map<std::string, std::string> dummy;
    if (ext == ".mcap") {
      readMcapFile(file, dummy, &filter_set, &counting_cb);
    } else if (ext == ".db3") {
#ifdef OURROSBAG_HAVE_SQLITE3
      readSqlite3File(file, dummy, &filter_set, &counting_cb);
#else
      throw std::runtime_error("SQLite3 (.db3) support was not enabled at CMake configure time");
#endif
    }
  }
  return count;
}

}  // namespace ourrosbag
