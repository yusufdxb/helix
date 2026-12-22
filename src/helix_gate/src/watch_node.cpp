// helix_gate_watch: tells the driver to stop when the gate dies or freezes. It can never send motion.
//   in:  /helix_gate/state       out: ~output (stops only), /helix_gate/watch
#include "helix_gate/ros.hpp"
#include "helix_msgs/msg/gate_state.hpp"
#include "helix_msgs/msg/gate_watch.hpp"

using namespace helix_gate;

int main(int argc, char** argv) try {
  rclcpp::init(argc, argv);
  auto n = std::make_shared<rclcpp::Node>("helix_gate_watch", fixed_options());
  const auto output = n->declare_parameter<std::string>("output", "/cmd_vel");
  const auto type = n->declare_parameter<std::string>("output_type", "twist");
  const double timeout = n->declare_parameter("gate_timeout_s", 0.3);
  if (!(timeout >= 0.1 && timeout <= 5)) throw std::invalid_argument("gate_timeout_s must be between 0.1 and 5");
  const SingleInstance only("watch" + output);

  Output out(*n, type, output);
  auto state = n->create_subscription<helix_msgs::msg::GateState>("/helix_gate/state", rclcpp::QoS(5).best_effort(), [](helix_msgs::msg::GateState::ConstSharedPtr) {});
  auto beat = n->create_publisher<helix_msgs::msg::GateWatch>("/helix_gate/watch", rclcpp::QoS(5).reliable());
  Watch w(boot_ns(), static_cast<Ns>(timeout * 1e9));
  StopBurst burst;
  helix_msgs::msg::GateWatch b;
  b.epoch = random_epoch();
  uint64_t stops = 0;
  size_t receivers = 0;
  Ns next = 0;
  bool shown = false;
  rclcpp::MessageInfo info;
  Pace pace(100);
  while (rclcpp::ok()) {
    for (helix_msgs::msg::GateState s; state->take(s, info);) w.gate(boot_ns(), s.boot_ns, s.latched);
    w.tick(boot_ns());
    const size_t count = out.receivers();
    if (w.stops() != stops || (w.fired() && count > receivers)) stops = w.stops(), burst.start(boot_ns());
    receivers = count;
    if (burst.due(boot_ns())) out.stop();
    if (w.fired() != shown) {
      shown = w.fired();
      if (shown) RCLCPP_ERROR(n->get_logger(), "the gate is gone: sending stops");
      else RCLCPP_WARN(n->get_logger(), "the gate is back, and latched");
    }
    if (const Ns now = boot_ns(); now >= next) {
      next = now + 50 * kMs;
      ++b.seq, b.boot_ns = now, b.fired = w.fired();
      beat->publish(b);
    }
    pace.wait();
  }
  return 0;
} catch (const std::exception& e) {
  fprintf(stderr, "helix_gate_watch: %s\n", e.what());
  return 1;
}
