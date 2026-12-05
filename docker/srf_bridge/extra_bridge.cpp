// srf ↔ ROS 2 읽기 전용 검증 하네스.
//
// srf-recycling-ws 소스는 수정하지 않는다. 독립 프로세스로 srf 로봇(:9000)에
// TCP(PeerNetwork)로 붙고, 기본 토픽에 더해 미션 상태/진실/추적 토픽을 ROS 2로 낸다.
//
//   /srf/scan, /srf/odom, /srf/tf, /srf/joint_states, /srf/map, /srf/cmd_vel
//   /srf/recycle/status        (std_msgs/String, latched)
//   /srf/recycling/truth       (std_msgs/String)
//   /srf/objects/tracked       (std_msgs/String)
//   /srf/recycle/stop          (std_srvs/Trigger, ROS → srf)
//
// 사용:
//   srf_extra_bridge --robot host.docker.internal:9000 --namespace /srf

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>

#include "srf/app.hpp"
#include "srf/bridges/ros2/ros2_bridge.hpp"

namespace {

std::atomic<bool> running{true};

void usage(const char* program) {
  std::fprintf(stderr,
               "usage: %s --robot HOST:PORT [--namespace NS] [--name NODE] [--token TOKEN]\n",
               program);
}

}  // namespace

int main(int argc, char** argv) {
  std::string robot;
  std::string token;
  srf::ros2::Ros2BridgeOptions bridge;
  for (int i = 1; i < argc; ++i) {
    const std::string argument = argv[i];
    const bool has_value = i + 1 < argc;
    if (argument == "--robot" && has_value) {
      robot = argv[++i];
    } else if (argument == "--namespace" && has_value) {
      bridge.ros_namespace = argv[++i];
    } else if (argument == "--name" && has_value) {
      bridge.node_name = argv[++i];
    } else if (argument == "--token" && has_value) {
      token = argv[++i];
    } else if (argument == "--help" || argument == "-h") {
      usage(argv[0]);
      return 0;
    } else {
      usage(argv[0]);
      return 2;
    }
  }
  if (robot.empty()) {
    usage(argv[0]);
    return 2;
  }

  bridge.topics.push_back({"recycle/status", "std_msgs/String",
                           srf::ros2::Direction::SrfToRos, srf::QOS_LATCHED});
  bridge.topics.push_back({"recycling/truth", "std_msgs/String",
                           srf::ros2::Direction::SrfToRos, srf::QOS_DEFAULT});
  bridge.topics.push_back({"objects/tracked", "std_msgs/String",
                           srf::ros2::Direction::SrfToRos, srf::QOS_DEFAULT});
  bridge.services.push_back(
      {"recycle/stop", "std_srvs/Trigger", srf::ros2::Direction::RosToSrf});

  std::signal(SIGINT, [](int) { running = false; });
  std::signal(SIGTERM, [](int) { running = false; });

  srf::Context::Options options;
  options.name = bridge.node_name;
  options.network.name = bridge.node_name;
  options.network.servers = {robot};
  options.network.token = token;

  srf::App app(nullptr, std::move(options),
               srf::extensions(std::make_unique<srf::ros2::Ros2Bridge>(bridge)));
  std::printf("[srf_extra_bridge] robot=%s namespace='%s'\n", robot.c_str(),
              bridge.ros_namespace.c_str());
  while (running) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  std::printf("[srf_extra_bridge] 종료\n");
  return 0;
}
