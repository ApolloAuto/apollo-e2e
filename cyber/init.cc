/******************************************************************************
 * Copyright 2018 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

#include "cyber/init.h"

#include <libgen.h>
#include <sys/types.h>
#include <unistd.h>

#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <memory>
#include <string>

#include "fastdds/dds/domain/DomainParticipantFactory.hpp"
#include "gflags/gflags.h"

#include "cyber/proto/clock.pb.h"

#include "cyber/binary.h"
#include "cyber/common/file.h"
#include "cyber/common/global_data.h"
#include "cyber/data/data_dispatcher.h"
#include "cyber/logger/async_logger.h"
#include "cyber/metrics/metrics.h"
#include "cyber/node/node.h"
#include "cyber/scheduler/scheduler.h"
#include "cyber/service_discovery/topology_manager.h"
#include "cyber/statistics/statistics.h"
#include "cyber/sysmo/sysmo.h"
#include "cyber/task/task.h"
#include "cyber/time/clock.h"
#include "cyber/timer/timing_wheel.h"
#include "cyber/transport/transport.h"

namespace apollo {
namespace cyber {

namespace {

const std::string& kClockChannel = "/clock";
const std::string& kClockNode = "clock";

bool g_atexit_registered = false;
std::mutex g_mutex;
std::unique_ptr<Node> clock_node;

logger::AsyncLogger* async_logger = nullptr;
google::base::Logger* sync_logger = nullptr;
int async_log_level = 0;

void InitLogger(const char* binary_name) {
  const char* slash = strrchr(binary_name, '/');
  if (slash) {
    ::apollo::cyber::binary::SetName(slash + 1);
  } else {
    ::apollo::cyber::binary::SetName(binary_name);
  }

  // Init glog
  google::InitGoogleLogging(binary_name);
  google::SetLogDestination(google::ERROR, "");
  google::SetLogDestination(google::WARNING, "");
  google::SetLogDestination(google::FATAL, "");

  // Init async logger
  async_log_level = FLAGS_minloglevel;
  sync_logger = google::base::GetLogger(async_log_level);
  async_logger = new ::apollo::cyber::logger::AsyncLogger(sync_logger);
  async_logger->Start();
  google::base::SetLogger(async_log_level, async_logger);
}

void StopLogger() {
  // Destructors can still log after Clear(), including Python endpoint
  // wrappers. Unregister the async logger before destroying it.
  google::base::SetLogger(async_log_level, sync_logger);
  delete async_logger;
  async_logger = nullptr;
}

// Runtime metrics are off unless CYBER_METRICS_MODE is basic or detailed.
// Must run before any Node exists: endpoints register only while enabled.
// Snapshots go to CYBER_METRICS_EXPORT_DIR (default <workroot>/dumps/metrics),
// one JSON file per process, rewritten every second.
void InitRuntimeMetrics(const std::string& dag_info) {
  const std::string mode = common::GetEnv("CYBER_METRICS_MODE", "off");
  if (mode == "off" || mode.empty()) {
    return;
  }
  auto& registry = metrics::Registry::Instance();
  if (mode == "basic") {
    registry.Configure(metrics::Mode::Basic);
  } else if (mode == "detailed") {
    registry.Configure(metrics::Mode::Detailed);
  } else {
    AWARN << "Unknown CYBER_METRICS_MODE=" << mode << ", metrics stay off";
    return;
  }

  const std::string dir = common::GetEnv(
      "CYBER_METRICS_EXPORT_DIR",
      common::GetEnv("APOLLO_ENV_WORKROOT", "/apollo") + "/dumps/metrics");
  std::error_code ec;
  std::filesystem::create_directories(dir, ec);
  if (!ec) {
    // StartExport refuses a directory that group/other can access.
    std::filesystem::permissions(dir, std::filesystem::perms::owner_all,
                                 std::filesystem::perm_options::replace, ec);
  }
  std::string name = dag_info.empty() ? binary::GetName() : dag_info;
  for (auto& c : name) {
    if (c == '/') c = '_';
  }
  if (name.size() > 128) {
    name.resize(128);
  }
  const std::string path = std::filesystem::absolute(dir).string() + "/" +
                           name + "." + std::to_string(getpid()) + ".json";
  if (ec || !registry.StartExport(path)) {
    AWARN << "Runtime metrics enabled (" << mode
          << ") but export failed for " << path
          << ": the directory must be owned by this user with mode 0700";
    return;
  }
  AINFO << "Runtime metrics " << mode << " exporting to " << path;
}

}  // namespace

void OnShutdown(int sig) {
  (void)sig;
  if (GetState() != STATE_SHUTDOWN) {
    SetState(STATE_SHUTTING_DOWN);
  }
}

void ExitHandle() { Clear(); }

bool Init(const char* binary_name, const std::string& dag_info) {
  const char* apollo_runtime_path = std::getenv("APOLLO_RUNTIME_PATH");
  if (apollo_runtime_path != nullptr) {
    if (std::filesystem::is_directory(
            std::filesystem::status(apollo_runtime_path))) {
      std::filesystem::current_path(apollo_runtime_path);
    }
  }

  std::lock_guard<std::mutex> lg(g_mutex);
  if (GetState() != STATE_UNINITIALIZED) {
    return false;
  }

  InitLogger(binary_name);
  InitRuntimeMetrics(dag_info);
  auto thread = const_cast<std::thread*>(async_logger->LogThread());
  scheduler::Instance()->SetInnerThreadAttr("async_log", thread);
  SysMo::Instance();
  std::signal(SIGINT, OnShutdown);
  // Register DDS cleanup first so the Cyber exit handler runs while the
  // factory and its participants are still alive.
  eprosima::fastdds::dds::DomainParticipantFactory::get_instance();
  // Register exit handlers
  if (!g_atexit_registered) {
    if (std::atexit(ExitHandle) != 0) {
      AERROR << "Register exit handle failed";
      return false;
    }
    AINFO << "Register exit handle succ.";
    g_atexit_registered = true;
  }
  SetState(STATE_INITIALIZED);

  auto global_data = GlobalData::Instance();
  if (global_data->IsMockTimeMode()) {
    auto node_name = kClockNode + std::to_string(getpid());
    clock_node = std::unique_ptr<Node>(new Node(node_name));
    auto cb =
        [](const std::shared_ptr<const apollo::cyber::proto::Clock>& msg) {
          if (msg->has_clock()) {
            Clock::Instance()->SetNow(Time(msg->clock()));
          }
        };
    clock_node->CreateReader<apollo::cyber::proto::Clock>(kClockChannel, cb);
  }

  if (dag_info.empty()) {
    statistics::Statistics::Instance()->DisableChanVar();
  }
  // bvar's default file is the relative path dumps/bvar.<process>.data.
  // mkdir of that path uses the process cwd and logs EIO (-5) when the
  // directory cannot be created. Always use an absolute directory instead.
  const std::string dump_dir =
      common::GetEnv("APOLLO_ENV_WORKROOT", "/apollo") + "/dumps";
  std::error_code ec;
  std::filesystem::create_directories(dump_dir, ec);
  if (ec) {
    AERROR << "Skip bvar dump, cannot create directory " << dump_dir << ": "
           << ec.message();
  } else {
    std::string dump_name = dag_info;
    if (dump_name.empty()) {
      dump_name = "bvar." + binary::GetName() + ".data";
    } else if (dump_name.size() > 200) {
      dump_name.resize(200);
    }
    const std::string dump_path = dump_dir + "/" + dump_name;
    google::SetCommandLineOption("bvar_dump_file", dump_path.c_str());
    google::SetCommandLineOption("bvar_dump_exclude", "*qps");
    google::SetCommandLineOption("bvar_dump", "true");
  }

  return true;
}

void Clear() {
  std::lock_guard<std::mutex> lg(g_mutex);
  if (GetState() == STATE_SHUTDOWN || GetState() == STATE_UNINITIALIZED) {
    return;
  }
  SysMo::CleanUp();
  TaskManager::CleanUp();
  TimingWheel::CleanUp();
  scheduler::CleanUp();
  service_discovery::TopologyManager::CleanUp();
  transport::Transport::CleanUp();
  // Writes the final snapshot while the endpoints still exist.
  metrics::Registry::Instance().StopExport();
  StopLogger();
  SetState(STATE_SHUTDOWN);
}

}  // namespace cyber
}  // namespace apollo
