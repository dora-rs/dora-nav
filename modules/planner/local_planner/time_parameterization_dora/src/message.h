#pragma once
#include <string>
#include <string_view>

#include "profile.h"
namespace timing {
struct Reply {
  std::string trajectory, status;
};
Config load(const std::string& file);
Reply process(const Config& config, std::string_view data);
}  // namespace timing
