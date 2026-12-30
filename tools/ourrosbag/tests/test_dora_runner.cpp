extern "C" {
#include "node_api.h"
}

#include "ourrosbag/dora_runner.hpp"

#include <chrono>
#include <condition_variable>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;

namespace {

struct MockEvent {
  DoraEventType type = DoraEventType_Stop;
  std::string id;
  std::string data;
};

struct MockOutput {
  std::string id;
  std::vector<uint8_t> data;
};

struct MockContext {
  std::mutex mu;
  std::condition_variable cv;
  std::queue<MockEvent*> events;
  std::vector<MockOutput> outputs;
  bool closed = false;
};

}  // namespace

extern "C" {

void* init_dora_context_from_env(void) { return new MockContext(); }
void free_dora_context(void* context) { delete static_cast<MockContext*>(context); }

void* dora_next_event(void* context) {
  auto* ctx = static_cast<MockContext*>(context);
  std::unique_lock<std::mutex> lk(ctx->mu);
  ctx->cv.wait(lk, [&]() { return !ctx->events.empty() || ctx->closed; });
  if (ctx->events.empty()) return nullptr;
  MockEvent* ev = ctx->events.front();
  ctx->events.pop();
  return ev;
}

void free_dora_event(void* event) { delete static_cast<MockEvent*>(event); }
enum DoraEventType read_dora_event_type(void* event) { return static_cast<MockEvent*>(event)->type; }

void read_dora_input_id(void* event, char** out_ptr, size_t* out_len) {
  auto* ev = static_cast<MockEvent*>(event);
  *out_ptr = const_cast<char*>(ev->id.data());
  *out_len = ev->id.size();
}

void read_dora_input_data(void* event, char** out_ptr, size_t* out_len) {
  auto* ev = static_cast<MockEvent*>(event);
  *out_ptr = const_cast<char*>(ev->data.data());
  *out_len = ev->data.size();
}

int dora_send_output(void* context, const char* id_ptr, size_t id_len,
                     const char* data_ptr, size_t data_len) {
  auto* ctx = static_cast<MockContext*>(context);
  std::lock_guard<std::mutex> lk(ctx->mu);
  MockOutput o;
  o.id.assign(id_ptr, id_len);
  o.data.assign(reinterpret_cast<const uint8_t*>(data_ptr),
                reinterpret_cast<const uint8_t*>(data_ptr) + data_len);
  ctx->outputs.push_back(std::move(o));
  return 0;
}

}  // extern "C"

namespace {

template <typename T>
void pushPod(std::vector<uint8_t>& buf, const T& val) {
  const size_t off = buf.size();
  buf.resize(off + sizeof(T));
  std::memcpy(buf.data() + off, &val, sizeof(T));
}

void pushBytes(std::vector<uint8_t>& buf, const void* ptr, size_t n) {
  const auto* p = static_cast<const uint8_t*>(ptr);
  buf.insert(buf.end(), p, p + n);
}

void pushRos1Field(std::vector<uint8_t>& hdr, const std::string& k, const void* v, size_t vlen) {
  pushPod(hdr, static_cast<uint32_t>(k.size() + 1 + vlen));
  pushBytes(hdr, k.data(), k.size());
  hdr.push_back(static_cast<uint8_t>('='));
  pushBytes(hdr, v, vlen);
}

void pushRos1FieldStr(std::vector<uint8_t>& hdr, const std::string& k, const std::string& v) {
  pushRos1Field(hdr, k, v.data(), v.size());
}

void pushRos1Record(std::vector<uint8_t>& bag, const std::vector<uint8_t>& hdr, const std::vector<uint8_t>& data) {
  pushPod(bag, static_cast<uint32_t>(hdr.size()));
  pushBytes(bag, hdr.data(), hdr.size());
  pushPod(bag, static_cast<uint32_t>(data.size()));
  pushBytes(bag, data.data(), data.size());
}

std::string writeTwoMsgBag(const fs::path& dir) {
  const fs::path p = dir / "mock.bag";
  std::vector<uint8_t> bag;
  const char magic[] = "#ROSBAG V2.0\n";
  pushBytes(bag, magic, 13);

  {
    std::vector<uint8_t> hdr, data;
    uint8_t op = 0x07; uint32_t conn = 0;
    pushRos1Field(hdr, "op", &op, 1);
    pushRos1Field(hdr, "conn", &conn, 4);
    pushRos1FieldStr(data, "topic", "/imu");
    pushRos1FieldStr(data, "type", "sensor_msgs/Imu");
    pushRos1Record(bag, hdr, data);
  }
  {
    std::vector<uint8_t> hdr, data;
    uint8_t op = 0x07; uint32_t conn = 1;
    pushRos1Field(hdr, "op", &op, 1);
    pushRos1Field(hdr, "conn", &conn, 4);
    pushRos1FieldStr(data, "topic", "/unknown");
    pushRos1FieldStr(data, "type", "custom/Unknown");
    pushRos1Record(bag, hdr, data);
  }
  for (uint32_t sec = 1; sec <= 2; ++sec) {
    std::vector<uint8_t> mhdr, mdata;
    uint8_t op = 0x02; uint32_t conn = 0; uint32_t tp[2] = {sec, 0};
    pushRos1Field(mhdr, "op", &op, 1);
    pushRos1Field(mhdr, "conn", &conn, 4);
    pushRos1Field(mhdr, "time", tp, 8);
    pushPod(mdata, sec); pushPod(mdata, sec); pushPod(mdata, static_cast<uint32_t>(0));
    pushPod(mdata, static_cast<uint32_t>(3)); pushBytes(mdata, "imu", 3);
    for (int i = 0; i < 4 + 9 + 3 + 9 + 3 + 9; ++i) pushPod(mdata, 0.0);
    pushRos1Record(bag, mhdr, mdata);
  }
  {
    std::vector<uint8_t> mhdr, mdata = {1, 2, 3};
    uint8_t op = 0x02; uint32_t conn = 1; uint32_t tp[2] = {3, 0};
    pushRos1Field(mhdr, "op", &op, 1);
    pushRos1Field(mhdr, "conn", &conn, 4);
    pushRos1Field(mhdr, "time", tp, 8);
    pushRos1Record(bag, mhdr, mdata);
  }

  std::ofstream out(p, std::ios::binary);
  out.write(reinterpret_cast<const char*>(bag.data()), static_cast<std::streamsize>(bag.size()));
  return p.string();
}

void pushEvent(MockContext* ctx, DoraEventType type, std::string id = "", std::string data = "") {
  {
    std::lock_guard<std::mutex> lk(ctx->mu);
    ctx->events.push(new MockEvent{type, std::move(id), std::move(data)});
  }
  ctx->cv.notify_all();
}

}  // namespace

int main() {
  const fs::path tmp = fs::temp_directory_path() / "ourrosbag_mock_dora_test";
  fs::create_directories(tmp);
  const std::string bag_path = writeTwoMsgBag(tmp);

  // 1. Single-pass EOF exit (no control, no loop) drops unknown topic and emits 2 imu messages.
  {
    auto* ctx = static_cast<MockContext*>(init_dora_context_from_env());
    ourrosbag::BagConfig cfg;
    cfg.bag_path = bag_path;
    ourrosbag::DoraRunOptions opts;
    opts.disable_sleep = true;
    const int rc = ourrosbag::runDoraPlayback(ctx, cfg, opts);
    if (rc != 0 || ctx->outputs.size() != 2 || ctx->outputs[0].id != "imu") {
      std::cerr << "FAIL: single-pass EOF Dora test failed\n";
      free_dora_context(ctx);
      return 1;
    }
    free_dora_context(ctx);
  }

  // 2. Looped + control mode handles pause -> resume -> stop cleanly.
  {
    auto* ctx = static_cast<MockContext*>(init_dora_context_from_env());
    ourrosbag::BagConfig cfg;
    cfg.bag_path = bag_path;
    cfg.playback.loop = true;
    ourrosbag::DoraRunOptions opts;
    opts.enable_control = true;
    opts.disable_sleep = true;

    std::thread driver([&]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(40));
      pushEvent(ctx, DoraEventType_Input, "control", "pause");
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      pushEvent(ctx, DoraEventType_Input, "control", "resume");
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      pushEvent(ctx, DoraEventType_Stop);
    });

    const int rc = ourrosbag::runDoraPlayback(ctx, cfg, opts);
    driver.join();
    if (rc != 0 || ctx->outputs.size() < 2) {
      std::cerr << "FAIL: control/stop Dora test failed\n";
      free_dora_context(ctx);
      return 1;
    }
    free_dora_context(ctx);
  }

  std::error_code ec;
  fs::remove_all(tmp, ec);
  std::cout << "[ourrosbag_dora_mock_tests] All tests passed.\n";
  return 0;
}
