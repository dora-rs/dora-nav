#pragma once
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>

#include "dora_nav/dora_c_api.hpp"

namespace timing {
class Channel {
  std::unique_ptr<void, decltype(&free_dora_context)> context{
      init_dora_context_from_env(), free_dora_context};

 public:
  using Event = std::unique_ptr<void, decltype(&free_dora_event)>;
  Channel() {
    if (!context) throw std::runtime_error("Dora initialization failed");
  }
  Event next() {
    return Event(dora_next_event(context.get()), free_dora_event);
  }
  void send(std::string_view id, std::string_view bytes) {
    if (dora_send_output(context.get(), id.data(), id.size(), bytes.data(),
                         bytes.size()) != 0)
      throw std::runtime_error("Dora send failed: " + std::string(id));
  }
  // Views are borrowed until the event is released.
  static std::string_view view(const Event& event,
                               decltype(&read_dora_input_data) read) {
    char* p = nullptr;
    std::size_t n = 0;
    read(event.get(), &p, &n);
    if (n && !p) throw std::runtime_error("invalid Dora buffer");
    return {p ? p : "", n};
  }
};
}  // namespace timing
