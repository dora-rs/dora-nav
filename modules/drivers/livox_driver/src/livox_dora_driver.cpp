//
// The MIT License (MIT)
//
// Copyright (c) 2022 Livox. All rights reserved.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//

#include <iostream>
#include <chrono>
#include <vector>
#include <csignal>
#include <thread>
#include <string>
#include "livox_ros_driver2.h"
#include "point_cloud_format.hpp"
#include <cstdlib>
#include "dora_node.h"
#include "lddc_dora.h"
#include "lds_lidar.h"

#include <dora_nav/source_dora.hpp>   // includes node_api.h (no include guard: once per translation unit)
#include "execution_source.hpp"

using namespace livox_ros;

int main(int argc, char **argv) {
  std::cout << "Livox Dora Driver Version: " << LIVOX_ROS_DRIVER2_VERSION_STRING << std::endl;

  try {
    (void)livox_dora::parsePointCloudFormat(std::getenv("POINT_CLOUD_FORMAT"));
  } catch (const std::invalid_argument& error) {
    std::cerr << "Invalid point cloud format: " << error.what() << std::endl;
    return -1;
  }

  // ── Dora context ──────────────────────────────────────────────────────────
  void *dora_context = init_dora_context_from_env();
  if (dora_context == nullptr) {
    std::cerr << "Failed to initialize Dora context" << std::endl;
    return -1;
  }
  std::cout << "Dora context initialized successfully" << std::endl;

  // /2 source mode (NAV_SOURCE_CONFIG, set by the /2 wiring). Declared before dora_node: its poll threads, joined when it
  // is destroyed, use these. 64 outputs is several 10 ms ticks of 200 Hz IMU and 10 Hz clouds (two outputs each).
  const char* source_config = std::getenv("NAV_SOURCE_CONFIG");
  const bool execution_mode = source_config && *source_config;
  livox_dora::ExecutionOutbox execution_outbox(64);
  std::unique_ptr<dora_nav::source::SourceBootstrap> source_bootstrap;
  std::unique_ptr<livox_dora::SourceStreams> source_streams;

  livox_ros::DoraNode dora_node(dora_context);

  // ── Driver parameters ─────────────────────────────────────────────────────
  int         xfer_format  = kPointCloud2Msg;
  int         multi_topic  = 0;
  int         data_src     = kSourceRawLidar;
  double      publish_freq = 10.0;   // point-cloud rate declared to the SDK (Hz)
  int         output_type  = kOutputToRos;
  std::string frame_id     = "livox_frame";

  std::cout << "Point-cloud publish frequency: " << publish_freq << " Hz" << std::endl;
  std::cout << "IMU publish rate: hardware-driven (200 Hz for MID360)" << std::endl;

  // ── Create LDDC and register LDS ─────────────────────────────────────────
  dora_node.lddc_ptr_ = std::make_unique<LddcDora>(
      xfer_format, multi_topic, data_src, output_type,
      publish_freq, frame_id, &dora_node);

  if (data_src != kSourceRawLidar) {
    std::cerr << "Invalid data src (" << data_src << "), only raw lidar is supported" << std::endl;
    free_dora_context(dora_context);
    return -1;
  }

  std::cout << "Data Source is raw lidar." << std::endl;

  // ── /2 source mode: bind before the SDK starts, so nothing is acquired before activation ────────────────
  // The lidar and its built-in IMU are two sources of one bound node (the manifest's first and second source IDs),
  // so the binding (NAV_SOURCE_BINDING) is required; a failure here needs a graph restart. The binding and config are
  // checked before the handshake, so a node that could not serve them never reports itself activated.
  if (execution_mode) {
    try {
      const char* binding_path = std::getenv("NAV_SOURCE_BINDING");
      if (!binding_path || !*binding_path) {
        throw std::invalid_argument("NAV_SOURCE_BINDING required: the lidar and its IMU are two sources of one bound node");
      }
      livox_dora::check_source_files(dora_nav::source::source_file(binding_path),
                                     dora_nav::source::source_file(source_config), frame_id);
      source_bootstrap = dora_nav::source::bootstrap_dora_from_env(dora_context);
      if (!source_bootstrap) {
        throw std::invalid_argument("NAV_SOURCE_BINDING required: the lidar and its IMU are two sources of one bound node");
      }
      std::vector<std::string> source_ids;
      for (const auto& id : source_bootstrap->source_ids()) source_ids.push_back(id.get<std::string>());
      source_streams = std::make_unique<livox_dora::SourceStreams>(source_bootstrap->take_leaf_config(), source_ids);
      source_streams->activate(livox_dora::receipt_now_ns());
    } catch (const std::exception& error) {
      std::cerr << "Livox /2 source startup failed (graph restart required): " << error.what() << std::endl;
      free_dora_context(dora_context);
      return -1;
    }
    dora_node.lddc_ptr_->SetExecutionOutputs(source_streams.get(), &execution_outbox);
    std::cout << "/2 source mode: bound and active; outputs are sent on Dora events (tick)" << std::endl;
  }

  // LIVOX_CONFIG (Plan 7 M5) selects the lidar / host IP config; default: the path relative to apps/ as before
  const char* env_cfg = std::getenv("LIVOX_CONFIG");
  std::string user_config_path = env_cfg && *env_cfg ? std::string(env_cfg)
      : std::string("../modules/drivers/livox_driver/config/MID360_config.json");
  std::cout << "Config file: " << user_config_path << std::endl;

  LdsLidar *read_lidar = LdsLidar::GetInstance(publish_freq);
  dora_node.lddc_ptr_->RegisterLds(static_cast<Lds *>(read_lidar));

  if (!read_lidar->InitLdsLidar(user_config_path)) {
    std::cerr << "Init lds lidar failed!" << std::endl;
    free_dora_context(dora_context);
    return -1;
  }
  std::cout << "Init lds lidar successfully!" << std::endl;

  // ── Start hardware-driven poll threads (mirrors official ROS driver) ──────
  //
  //   PcdPollThread:  blocks on pcd_semaphore_, wakes when the SDK has a
  //                   complete point-cloud frame ready (~10 Hz for MID360).
  //
  //   ImuPollThread:  blocks on imu_semaphore_, wakes when the SDK has new
  //                   IMU samples ready (200 Hz for MID360).
  //
  //   No Dora timer is involved — both threads are fully hardware-triggered.
  //   /2 source mode: they only queue outputs, which this (main) thread sends on its Dora events.
  //
  dora_node.lddc_ptr_->StartPollThreads();

  // ── Dora event loop ───────────────────────────────────────────────────────
  //
  // Legacy: the two background threads publish, so the main loop only keeps the process alive and reacts to the Dora
  // stop signal. /2: the main thread alone uses the Dora context; on each event (the /2 wiring's tick) it sends what
  // the threads queued.
  //
  std::cout << "Entering Dora event loop (waiting for Stop event)..." << std::endl;

  while (true) {
    void *event = execution_mode ? dora_nav::source::next_source_event(dora_context, source_bootstrap.get())
                                 : dora_next_event(dora_context);
    if (event == nullptr) {
      if (execution_mode && source_bootstrap->reason() == "source_input_closed_or_stopped") {  // Dora's stop, or a closed input
        std::cout << "/2 source event stream ended (stop or closed input) — shutting down." << std::endl;
      } else if (execution_mode) {
        std::cerr << "ERROR: /2 source binding ended: " << source_bootstrap->reason() << std::endl;
      } else {
        std::cerr << "ERROR: unexpected end of event" << std::endl;
      }
      break;
    }

    enum DoraEventType ty = read_dora_event_type(event);
    free_dora_event(event);
    
    if (ty == DoraEventType_Stop) {
      std::cout << "Received Dora stop event — shutting down." << std::endl;
      break;
    }
    // Legacy: any other event type (none expected since we have no inputs) is ignored. /2: this thread owns the
    // context, so it sends what the poll threads queued (the /2 wiring gives this node a tick input).
    if (execution_mode) {
      execution_outbox.flush([&](const livox_dora::Output& output) {
        if (dora_send_output(dora_context, output.port.data(), output.port.size(), output.data.data(), output.data.size()) != 0) {
          std::cerr << "Failed to send /2 output " << output.port << std::endl;
        }
      });
    }
  }
  execution_outbox.stop();  // late pushes from the poll threads (joined when dora_node goes) are refused

  // ── Cleanup ───────────────────────────────────────────────────────────────
  // ~LddcDora() will signal the poll threads to exit and join them.
  // The Dora context is not freed on this path (~DoraNode only logs), as before: the process is exiting.
  std::cout << "Livox Dora Driver finished successfully." << std::endl;
  return 0;
}
