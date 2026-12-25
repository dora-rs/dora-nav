#pragma once
#include <nlohmann/json.hpp>
#include <string_view>

#include "geometry.h"

namespace smoothing {
using Json = nlohmann::json;
Settings loadSettings(const std::string& file);
Json parseJson(std::string_view text);

struct Reply {
  Json status;
  std::optional<Json> path;
};
Reply process(const Settings& cfg, std::string_view bytes);
}  // namespace smoothing
