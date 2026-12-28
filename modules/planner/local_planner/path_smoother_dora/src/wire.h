#pragma once
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>

#include "dora_nav/dora_c_api.hpp"

namespace wire {
using Context = std::unique_ptr<void, decltype(&free_dora_context)>;
using Event = std::unique_ptr<void, decltype(&free_dora_event)>;

inline Context open() {
  Context ctx(init_dora_context_from_env(), free_dora_context);
  if (!ctx) throw std::runtime_error("cannot initialize Dora");
  return ctx;
}
inline Event next(const Context& ctx) {
  return Event(dora_next_event(ctx.get()), free_dora_event);
}
inline std::string_view read(const Event& e,
                             void (*reader)(void*, char**, size_t*)) {
  char* p = nullptr;
  size_t n = 0;
  reader(e.get(), &p, &n);
  return p ? std::string_view(p, n) : std::string_view{};
}
inline void send(const Context& ctx, std::string_view port,
                 const std::string& data) {
  if (dora_send_output(ctx.get(), port.data(), port.size(), data.data(),
                       data.size()) != 0)
    throw std::runtime_error("send failed on " + std::string(port));
}
}  // namespace wire
