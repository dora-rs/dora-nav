#include <dora_nav/source_dora.hpp>
// wit_imu_dora_node (Hunter SE plan 1): WitMotion HWT9073-485 IMU over Modbus RTU (USB-RS485).
//   argv[1]: config JSON (gen/imu.json, rendered from robots/_drivers/wit_hwt9073.yaml + sensors.imu.params):
//            port (required), baud, slave_id, timeout_ms, frame_id
//   inputs : tick (dora/timer/millis/5, queue_size 1): one Modbus read of AX..GZ per tick
//   outputs: imu {"header":{"timestamp","seq","frame_id"},"linear_acceleration" (g),"angular_velocity" (rad/s)}
// Stamps: host CLOCK_REALTIME when the answer arrived (the lidar driver uses the host clock too). A missing answer or
// a bad frame sends nothing and is counted; an unplugged device is reopened every second, and an open port without a
// valid answer for 0.3 s (a stalled USB-serial read endpoint, wit::Poller) at once; counters go to stderr every 5 s
// while they change. No ROS.
#include <csignal>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>

#include <dora_nav/dora_c_api.hpp>
#include "poller.h"
#include "wit_hwt9073.h"

int main(int argc, char** argv) {
  if (argc < 2) { std::cerr << "[wit_imu] usage: wit_imu_dora_node <config.json>\n"; return 2; }
  wit::Config cfg;
  std::optional<dora_nav::source::SourceConfig> source_config;
  try {
    std::ifstream f(argv[1]);
    if (!f) throw std::runtime_error("cannot open");
    cfg = wit::loadConfig(nlohmann::json::parse(f));
  } catch (const std::exception& e) {
    std::cerr << "[wit_imu] bad config " << argv[1] << ": " << e.what() << "\n";
    return 2;
  }
  std::cout << "[wit_imu] " << cfg.port << " @" << cfg.baud << " slave 0x" << std::hex << cfg.slave_id << std::dec
            << ", timeout " << cfg.timeout_ms << " ms, frame " << cfg.frame_id << std::endl;
  void* ctx = init_dora_context_from_env();
  if (!ctx) { std::cerr << "[wit_imu] no dora context\n"; return 1; }
  auto source_bootstrap=dora_nav::source::bootstrap_dora_from_env(ctx);
  source_config=source_bootstrap?std::optional(source_bootstrap->take_leaf_config()):dora_nav::source::source_config_from_env();
  if(source_config&&source_config->frame!=cfg.frame_id)throw std::invalid_argument("IMU source frame differs from driver frame");
  wit::Poller poller(cfg.port, cfg.baud, static_cast<uint8_t>(cfg.slave_id), cfg.timeout_ms);
  uint64_t seq = 0, sent = 0, last_errors = 0, last_stall_reopens = 0;
  auto errors = [&] {
    const auto& c = poller.counters();
    return c.timeouts + c.bad_crc + c.bad_slave + c.short_frames + c.open_failures;
  };
  double last_report = 0;
  while (true) {
    void* ev = dora_nav::source::next_source_event(ctx,source_bootstrap.get());
    if (!ev) break;
    const auto ty = read_dora_event_type(ev);
    if (ty == DoraEventType_Stop) { free_dora_event(ev); break; }
    if (ty == DoraEventType_Input) {
      char* id; size_t id_len;
      read_dora_input_id(ev, &id, &id_len);
      if (std::string(id, id_len) == "tick") {
        const auto s = poller.pollOnce();
        if (poller.counters().stall_reopens != last_stall_reopens) {
          last_stall_reopens = poller.counters().stall_reopens;
          std::cerr << "[wit_imu] no valid answer from " << cfg.port << " for " << poller.stallReopenS()
                    << " s on an open port: closed it to reopen"
                    << " (stall reopen " << last_stall_reopens << ")" << std::endl;
        }
        if (s) {
          if(seq==UINT64_MAX)throw std::overflow_error("IMU source sequence exhausted");
          ++seq;
          std::string msg=wit::imuToJson(*s,seq,cfg.frame_id);
          if(source_config) {
            auto timing=poller.lastTiming().value();timing.mapping_id=source_config->config_revision;
            msg=wit::imuWithBasis(*s,timing,*source_config,seq).dump();
            const auto execution=wit::makeExecutionSample(*s,timing,*source_config,seq).dump();
            if(dora_send_output(ctx,"imu_execution",13,execution.data(),execution.size())!=0)
              std::cerr<<"[wit_imu] execution send failed\n";
          }
          if (dora_send_output(ctx, "imu", 3, msg.data(), msg.size()) != 0) std::cerr << "[wit_imu] send failed\n";
          ++sent;
          if (s->t - last_report >= 5.0) {
            const uint64_t e = errors();
            if (e != last_errors) {
              const auto& c = poller.counters();
              std::cerr << "[wit_imu] samples " << sent << "; timeouts " << c.timeouts << ", bad CRC " << c.bad_crc
                        << ", wrong slave " << c.bad_slave << ", short frames " << c.short_frames
                        << ", open failures " << c.open_failures << ", stall reopens " << c.stall_reopens << std::endl;
              last_errors = e;
            }
            last_report = s->t;
          }
        } else if (errors() % 100 == 1 && errors() != last_errors) {
          std::cerr << "[wit_imu] no sample from " << cfg.port << " (" << errors() << " errors so far)" << std::endl;
          last_errors = errors();
        }
      }
    }
    free_dora_event(ev);
  }
  std::cout << "[wit_imu] stopped after " << sent << " samples" << std::endl;
  free_dora_context(ctx);
  return 0;
}
