// helix_gate: the last process before the driver (docs/v3/stop_enforcement.md).
//   in:  INPUT (Twist), /helix/stop (Bool heartbeat), OUTPUT/helix_gate/watch
//   out: OUTPUT (Twist, or Unitree sport requests), OUTPUT/helix_gate/state
//   services: OUTPUT/helix_gate/release (ReleaseStop), OUTPUT/helix_gate/stop (Trigger)
#include <algorithm>
#include <cmath>

#include "helix_gate/ros.hpp"
#include "helix_msgs/msg/gate_state.hpp"
#include "helix_msgs/msg/gate_watch.hpp"
#include "helix_msgs/srv/release_stop.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace helix_gate;
using geometry_msgs::msg::Twist;

int main(int argc, char** argv) try {
  rclcpp::init(argc, argv);
  auto n = std::make_shared<rclcpp::Node>("helix_gate", fixed_options());
  const auto ms = [&](const char* name, Ns def) {
    const double s = n->declare_parameter(name, static_cast<double>(def) / 1e9);
    if (!std::isfinite(s) || std::fabs(s) > 1e6) throw std::invalid_argument(std::string(name) + " is not a usable number");
    return static_cast<Ns>(s * 1e9);
  };
  Config c;
  c.command_timeout = ms("command_timeout_s", c.command_timeout);
  c.supervisor_timeout = ms("supervisor_timeout_s", c.supervisor_timeout);
  c.watch_timeout = ms("watch_timeout_s", c.watch_timeout);
  c.max_pause = ms("max_pause_s", c.max_pause);
  c.settle = ms("settle_s", c.settle);
  const auto input = resolved(*n, n->declare_parameter<std::string>("input", "/cmd_vel_in"));
  const auto output = resolved(*n, n->declare_parameter<std::string>("output", "/cmd_vel"));
  const auto type = n->declare_parameter<std::string>("output_type", "twist");
  // Required: without it a restarted driver would get motion that nobody released for it. "none" gives that up knowingly,
  // for a driver that has no ROS node name, such as the robot itself.
  auto driver_node = n->declare_parameter<std::string>("driver_node", "");
  if (driver_node.empty()) throw std::invalid_argument("driver_node must name the driver's node, or be \"none\"");
  if (driver_node == "none") driver_node.clear();
  c.validate();
  if (input == output) throw std::invalid_argument("input and output must differ");
  const SingleInstance only("gate" + output);

  const uint64_t epoch = random_epoch();
  Gate gate(c, epoch, boot_ns());
  Output out(*n, type, output);
  // Best effort: a lost command must not be sent again later. It also matches every kind of publisher.
  auto cmd = n->create_subscription<Twist>(input, rclcpp::QoS(1).best_effort(), [](Twist::ConstSharedPtr) {});
  // Deeper than 1 on purpose: a "stop" must not be overwritten by a later "no stop" before it was read.
  auto sup = n->create_subscription<std_msgs::msg::Bool>("/helix/stop", rclcpp::QoS(10).reliable(), [](std_msgs::msg::Bool::ConstSharedPtr) {});
  auto wat = n->create_subscription<helix_msgs::msg::GateWatch>(own(output, "watch"), rclcpp::QoS(1).best_effort(), [](helix_msgs::msg::GateWatch::ConstSharedPtr) {});
  auto state = n->create_publisher<helix_msgs::msg::GateState>(own(output, "state"), rclcpp::QoS(5).reliable());
  using Release = helix_msgs::srv::ReleaseStop;
  using Trigger = std_srvs::srv::Trigger;
  auto release = n->create_service<Release>(own(output, "release"), [](Release::Request::SharedPtr, Release::Response::SharedPtr) {});
  auto stop = n->create_service<Trigger>(own(output, "stop"), [](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr) {});
  if (driver_node.empty())
    RCLCPP_WARN(n->get_logger(), "driver_node is none: a restarted driver will not be noticed");

  uint64_t stops = 0, seq = 0, driver_id = 0;
  size_t receivers = 0;
  Ns next_state = 0, next_graph = 0, unknown_since = -1;
  bool known = false;  // every reader of the output has a name
  std::string shown;
  StopBurst burst;
  rclcpp::MessageInfo info;
  Pace pace(200);
  while (rclcpp::ok()) {
    gate.tick(boot_ns());

    // Everything that can stop goes before the commands.
    for (std_msgs::msg::Bool m; sup->take(m, info);) gate.supervisor(boot_ns(), source_of(info), m.data);
    for (helix_msgs::msg::GateWatch m; wat->take(m, info);) gate.watch(boot_ns(), m.epoch, m.gate, m.boot_ns, m.fired);
    rmw_request_id_t id;
    for (Trigger::Request q; stop->take_request(q, id);) {
      gate.operator_stop(boot_ns());
      Trigger::Response r;
      r.success = true;
      r.message = "latched";
      stop->send_response(id, r);
    }
    const size_t count = out.receivers();
    const bool more = count > receivers;
    if (count != receivers) receivers = count, next_graph = 0;
    if (const Ns now = boot_ns(); now >= next_graph) {
      next_graph = now + 200 * kMs;
      known = true;
      if (driver_node.empty() || count == 0) {
        driver_id = count ? 1 : 0;
      } else {
        uint64_t sum = 0;  // the set of the driver's readers
        size_t named = 0;
        for (const auto& e : n->get_subscriptions_info_by_topic(output)) {
          if (e.node_name() == "_NODE_NAME_UNKNOWN_") continue;
          ++named;
          if (e.node_name() != driver_node) continue;
          uint64_t h = 1469598103934665603ull;
          for (const auto b : e.endpoint_gid()) h = (h ^ b) * 1099511628211ull;
          sum += h | 1;
        }
        known = named >= count;
        if (known) driver_id = sum;
        else if (unknown_since < 0) unknown_since = now;
      }
      if (known) unknown_since = -1;
      else next_graph = now + 10 * kMs;
      // Someone has connected and nobody can say who: it may be a new driver.
      if (!known && now - unknown_since > 300 * kMs) driver_id = ~driver_id, unknown_since = now;
      gate.driver(boot_ns(), driver_id);
    }
    if (more && !gate.passing()) burst.start(boot_ns());  // whoever just connected must hear the stop too
    for (Release::Request q; release->take_request(q, id);) {
      Release::Response r;
      r.message = gate.release(boot_ns(), q.token);
      r.released = r.message.empty();
      RCLCPP_WARN(n->get_logger(), "release %s", r.released ? "accepted" : ("refused: " + r.message).c_str());
      release->send_response(id, r);
    }

    Twist last;
    bool pass = false;
    for (Twist m; cmd->take(m, info);) {
      const double v[] = {m.linear.x, m.linear.y, m.linear.z, m.angular.x, m.angular.y, m.angular.z};
      const bool finite = std::all_of(std::begin(v), std::end(v), [](double d) { return std::isfinite(d); });
      const bool neutral = m.linear.x == 0 && m.linear.y == 0 && m.angular.z == 0;
      pass = gate.command(boot_ns(), source_of(info), finite, neutral);
      last = m;
    }
    if (pass) burst.cancel();
    // The last look at the clock is as close to the sending as it can be. A freeze between these two lines still lets
    // this one command out on waking; the next round latches and sends the stop.
    gate.tick(boot_ns());
    if (pass && known && gate.passing()) out.motion(last);
    if (gate.stops() != stops) stops = gate.stops(), burst.start(boot_ns());
    if (burst.due(boot_ns())) out.stop();

    const auto causes = names(gate.causes());
    if (causes != shown) {
      if (causes.empty()) RCLCPP_INFO(n->get_logger(), "released");
      else RCLCPP_ERROR(n->get_logger(), "STOP LATCHED: %s", causes.c_str());
      shown = causes, next_state = 0;
    }
    if (const Ns now = boot_ns(); now >= next_state) {
      next_state = now + 50 * kMs;
      helix_msgs::msg::GateState s;
      s.epoch = epoch, s.seq = ++seq, s.boot_ns = now;
      s.latched = gate.latched(), s.passing = gate.passing();
      s.causes = causes, s.blocking = gate.blocking(now), s.token = gate.token();
      state->publish(s);
    }
    pace.wait();
  }
  return 0;
} catch (const std::exception& e) {
  fprintf(stderr, "helix_gate: %s\n", e.what());
  return 1;
}
