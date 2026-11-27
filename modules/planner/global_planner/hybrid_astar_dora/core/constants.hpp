// Copyright (c) 2020, Samsung Research America
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License. Reserved.
//
// Modified for DORA_NAV hybrid_astar_dora (2026): namespace hybrid_astar; only the Reeds-Shepp motion model
// is kept (Von Neumann, Moore and Dubin removed). See PROVENANCE.md.

#ifndef HYBRID_ASTAR__CONSTANTS_HPP_
#define HYBRID_ASTAR__CONSTANTS_HPP_

#include <string>

namespace hybrid_astar
{
enum class MotionModel
{
  UNKNOWN = 0,
  REEDS_SHEPP = 4,
};

inline std::string toString(const MotionModel & n)
{
  switch (n) {
    case MotionModel::REEDS_SHEPP:
      return "Reeds-Shepp";
    default:
      return "Unknown";
  }
}

inline MotionModel fromString(const std::string & n)
{
  if (n == "REEDS_SHEPP") {
    return MotionModel::REEDS_SHEPP;
  } else {
    return MotionModel::UNKNOWN;
  }
}

}  // namespace hybrid_astar

#endif  // HYBRID_ASTAR__CONSTANTS_HPP_
