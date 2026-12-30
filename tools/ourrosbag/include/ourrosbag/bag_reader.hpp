#pragma once

#include "ourrosbag/config.hpp"
#include "ourrosbag/types.hpp"

#include <functional>
#include <map>
#include <string>
#include <vector>

namespace ourrosbag {

using MessageCallback = std::function<bool(const RawMessage&)>;

bool isV3Directory(const std::string& path);
V3Metadata readV3Metadata(const std::string& dir_path);

class BagReader {
 public:
  explicit BagReader(const BagConfig& config);

  BagVersion version() const { return version_; }
  const std::string& path() const { return path_; }
  const V3Metadata& v3Metadata() const { return v3_meta_; }

  std::map<std::string, std::string> availableTopics() const;
  std::vector<std::string> filterTopics(const std::map<std::string, std::string>& available) const;

  // Streams messages in bag order. Return false from callback to stop early.
  size_t readMessages(const MessageCallback& callback) const;

 private:
  BagVersion detectVersion() const;
  void validate() const;

  std::string path_;
  std::vector<std::string> topics_;
  BagVersion version_ = BagVersion::V2_ROS1;
  V3Metadata v3_meta_;
};

}  // namespace ourrosbag
