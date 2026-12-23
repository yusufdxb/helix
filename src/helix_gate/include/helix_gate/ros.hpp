// What the gate and its watcher share: clock, single instance, pacing, and the way to the driver.
#pragma once

#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "helix_gate/gate.hpp"
#include "helix_gate/sport.hpp"
#include "rclcpp/rclcpp.hpp"
#ifdef HELIX_GATE_UNITREE
#include "unitree_api/msg/request.hpp"
#endif

namespace helix_gate {

inline Ns boot_ns() {  // never steps, and counts the time the computer was suspended
  timespec t{};
  clock_gettime(CLOCK_BOOTTIME, &t);
  return static_cast<Ns>(t.tv_sec) * 1'000'000'000 + t.tv_nsec;
}

inline uint64_t random_epoch() {
  std::random_device r;
  return (static_cast<uint64_t>(r()) << 32) | r();
}

template <class Info>
uint64_t source_of(const Info& info) {  // FNV-1a over the writer's id
  uint64_t h = 1469598103934665603ull;
  for (const auto b : info.get_rmw_message_info().publisher_gid.data) h = (h ^ static_cast<uint8_t>(b)) * 1099511628211ull;
  return h;
}

// Everything that belongs to one output is named after it, so that gates for different outputs cannot be confused.
// Relative names and remappings are resolved first: "cmd_vel" and "/cmd_vel" are one output.
inline std::string resolved(rclcpp::Node& n, const std::string& topic) {
  return n.get_node_topics_interface()->resolve_topic_name(topic);
}
inline std::string own(const std::string& output, const char* what) { return output + "/helix_gate/" + what; }

// One gate and one watcher per output, on this computer. The kernel frees the name when the process
// dies, however it dies, so there is no lock file to go stale.
class SingleInstance {
 public:
  explicit SingleInstance(const std::string& what) {
    const char* d = std::getenv("ROS_DOMAIN_ID");
    const std::string name = "helix_gate:" + std::string(d && *d ? d : "0") + ":" + what;
    sockaddr_un a{};
    a.sun_family = AF_UNIX;
    if (name.size() + 1 > sizeof a.sun_path) throw std::runtime_error("output topic name too long");
    std::memcpy(a.sun_path + 1, name.data(), name.size());  // leading 0: a name, not a file
    fd_ = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd_ < 0 || bind(fd_, reinterpret_cast<sockaddr*>(&a), static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) + 1 + name.size())))
      throw std::runtime_error("another instance already runs for " + what);
  }
  ~SingleInstance() { if (fd_ >= 0) close(fd_); }
  SingleInstance(const SingleInstance&) = delete;
  SingleInstance& operator=(const SingleInstance&) = delete;

 private:
  int fd_ = -1;
};

// Fixed-rate loop on the monotonic clock. The nodes poll instead of using an executor: Cyclone DDS 0.10
// waits with wall-clock deadlines, and a waiting executor sleeps through a step back of the clock.
class Pace {
 public:
  explicit Pace(double hz) : period_(static_cast<long>(1e9 / hz)) { clock_gettime(CLOCK_MONOTONIC, &next_); }
  void wait() {
    next_.tv_nsec += period_;
    if (next_.tv_nsec >= 1'000'000'000) next_.tv_nsec -= 1'000'000'000, ++next_.tv_sec;
    timespec now{};
    clock_gettime(CLOCK_MONOTONIC, &now);
    if (now.tv_sec > next_.tv_sec || (now.tv_sec == next_.tv_sec && now.tv_nsec > next_.tv_nsec)) next_ = now;
    else clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_, nullptr);
  }

 private:
  const long period_;
  timespec next_{};
};

// The only code that writes to the driver.
class Output {
 public:
  Output(rclcpp::Node& n, const std::string& type, const std::string& topic) {
    // Depth 1: after an outage only the newest message is sent again, never an older command.
    const auto qos = rclcpp::QoS(1).reliable();
    if (type == "twist") {
      twist_ = n.create_publisher<geometry_msgs::msg::Twist>(topic, qos);
#ifdef HELIX_GATE_UNITREE
    } else if (type == "unitree_sport") {
      sport_ = n.create_publisher<unitree_api::msg::Request>(topic, qos);
#endif
    } else {
      throw std::runtime_error("output_type '" + type + "' is unknown, or was not built in (unitree_api missing)");
    }
  }
  void motion(const geometry_msgs::msg::Twist& t) {
    if (twist_) twist_->publish(t);
    else if (const auto r = to_sport(t.linear.x, t.linear.y, t.angular.z); r.api == SportApi::Move) sport(r), zeros_ = 0;
    else if (zeros_ < 3) sport(r), ++zeros_;  // a planner that idles at zero must not fight the remote control
  }
  void stop() {
    if (twist_) twist_->publish(geometry_msgs::msg::Twist());
    else sport({});
  }
  size_t receivers() const {
#ifdef HELIX_GATE_UNITREE
    if (sport_) return sport_->get_subscription_count();
#endif
    return twist_->get_subscription_count();
  }

 private:
  int zeros_ = 0;
  void sport([[maybe_unused]] const SportRequest& r) {
#ifdef HELIX_GATE_UNITREE
    unitree_api::msg::Request m;
    m.header.identity.id = boot_ns();
    m.header.identity.api_id = static_cast<int64_t>(r.api);
    m.parameter = r.parameter;
    if (sport_allowed(m.header.identity.api_id)) sport_->publish(m);
#endif
  }
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twist_;
#ifdef HELIX_GATE_UNITREE
  rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr sport_;
#endif
};

// Parameters are read once. No parameter service exists, so nothing can change a limit at runtime.
inline rclcpp::NodeOptions fixed_options() {
  return rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false).use_intra_process_comms(false);
}

}  // namespace helix_gate
