// Stand-ins for the processes around the gate, for tests and the fault matrix. No robot, no driver code.
//   gate_standin nav TOPIC VX LOG     20 Hz Twist. SIGUSR1: zero, SIGUSR2: VX, SIGHUP: silent. Starts at zero, or moving if VX_NOW=1
//   gate_standin sup TOPIC LOG [stop] /helix/stop as helix_healer sends it. SIGUSR1: stop, SIGUSR2: no stop,
//                                     SIGHUP: alive but inactive, sends nothing
//   gate_standin recover TOPIC LOG    zeros at 20 Hz while stopped (HELIX on main). Same signals; forgets on restart
//   gate_standin replay TOPIC VX HZ N N old commands, HZ=0: all at once
//   gate_standin relay twist|bool IN OUT  passes messages on. SIGUSR1: keeps them back, SIGUSR2: delivers all of
//                                     them at once and goes on, SIGHUP: loses them,
//                                     SIGURG: delays them, by 1 s more for every second, up to 2 s
//   gate_standin listen TOPIC         one more subscriber, such as a recorder
//   gate_standin driver TOPIC LOG [STATE]  STATE: the gate's state topic. If TOPIC ends in "request", the driver is a Unitree
//                                     robot and every api id other than Move and StopMove is logged as X. It what a driver receives, and the gate's state.
// Every Twist carries its send time (CLOCK_BOOTTIME, s) in linear.z and its process id in angular.x, so the
// receiver can tell the age and origin of the command it acts on. Zeros of the gate carry neither.
#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "helix_gate/ros.hpp"
#include "helix_msgs/msg/gate_state.hpp"
#include "std_msgs/msg/bool.hpp"

using geometry_msgs::msg::Twist;
using helix_gate::boot_ns;

static volatile std::sig_atomic_t g_sig = 0;

template <class M>
static void relay(rclcpp::Node& n, const std::string& in, const std::string& out) {
  auto p = n.create_publisher<M>(out, rclcpp::QoS(200).reliable().transient_local());
  auto s = n.create_subscription<M>(in, rclcpp::QoS(200).reliable(), [](typename M::ConstSharedPtr) {});
  rclcpp::MessageInfo info;
  std::vector<M> kept;
  std::vector<helix_gate::Ns> due;  // only for SIGURG
  helix_gate::Ns since = 0;
  for (helix_gate::Pace pace(500); rclcpp::ok(); pace.wait()) {
    for (M m; s->take(m, info);)
      if (g_sig != 3) {
        const auto now = boot_ns();
        if (g_sig == 4 && !since) since = now;
        kept.push_back(m);
        due.push_back(g_sig == 4 ? now + std::min<helix_gate::Ns>(now - since, 2000 * helix_gate::kMs) : now);
      }
    if (g_sig == 1) continue;
    if (g_sig == 4) {
      while (!due.empty() && due.front() <= boot_ns()) p->publish(kept.front()), kept.erase(kept.begin()), due.erase(due.begin());
      continue;
    }
    for (const auto& m : kept) p->publish(m);
    kept.clear(), due.clear();
  }
}

int main(int argc, char** argv) {
  const std::string role = argc > 1 ? argv[1] : "";
  const auto arg = [&](int i) { return std::string(argc > i ? argv[i] : ""); };
  std::signal(SIGUSR1, [](int) { g_sig = 1; });
  std::signal(SIGUSR2, [](int) { g_sig = 2; });
  std::signal(SIGHUP, [](int) { g_sig = 3; });
  std::signal(SIGURG, [](int) { g_sig = 4; });
  rclcpp::init(1, argv);
  auto n = std::make_shared<rclcpp::Node>("standin_" + role, helix_gate::fixed_options());
  const auto open_log = [&](const std::string& p) {
    FILE* f = p.empty() ? nullptr : std::fopen(p.c_str(), "a");
    if (f) std::setvbuf(f, nullptr, _IOLBF, 0);
    return f;
  };
  const auto sec = [] { return static_cast<double>(boot_ns()) / 1e9; };
  const auto stamp = [&](double vx) {
    Twist t;
    t.linear.x = vx, t.linear.z = sec(), t.angular.x = getpid();
    return t;
  };

  if (role == "nav") {
    FILE* log = open_log(arg(4));
    auto p = n->create_publisher<Twist>(arg(2), 10);
    const double vx = std::stod(arg(3));
    g_sig = std::getenv("VX_NOW") ? 2 : 1;
    for (helix_gate::Pace pace(20); rclcpp::ok(); pace.wait()) {
      if (g_sig == 3) continue;
      const auto t = stamp(g_sig == 2 ? vx : 0);
      p->publish(t);
      if (log) std::fprintf(log, "%.6f %g\n", t.linear.z, t.linear.x);
    }
  } else if (role == "sup") {
    FILE* log = open_log(arg(3));
    auto p = n->create_publisher<std_msgs::msg::Bool>(arg(2), rclcpp::QoS(1).reliable().transient_local());
    g_sig = arg(4) == "stop" ? 1 : 2;
    for (helix_gate::Pace pace(10); rclcpp::ok(); pace.wait()) {
      if (g_sig == 3) continue;
      std_msgs::msg::Bool b;
      b.data = g_sig == 1;
      p->publish(b);
      if (log) std::fprintf(log, "%.6f %d\n", sec(), b.data);
    }
  } else if (role == "recover") {
    FILE* log = open_log(arg(3));
    auto p = n->create_publisher<Twist>(arg(2), 10);
    g_sig = 2;
    for (helix_gate::Pace pace(20); rclcpp::ok(); pace.wait())
      if (g_sig == 1) {
        p->publish(Twist());
        if (log) std::fprintf(log, "%.6f 1\n", sec());
      }
  } else if (role == "replay") {
    auto p = n->create_publisher<Twist>(arg(2), 50);
    const double hz = std::stod(arg(4));
    auto t = stamp(std::stod(arg(3)));
    t.linear.z -= 10;  // recorded 10 s ago
    helix_gate::Pace wait(100), pace(hz > 0 ? hz : 1);
    while (rclcpp::ok() && p->get_subscription_count() == 0) wait.wait();
    for (int i = 0; i < 10; ++i) wait.wait();
    for (int i = std::stoi(arg(5)); i > 0 && rclcpp::ok(); --i) {
      p->publish(t);
      if (hz > 0) pace.wait();
    }
    for (int i = 0; i < 30; ++i) wait.wait();
  } else if (role == "relay") {
    if (arg(2) == "bool") relay<std_msgs::msg::Bool>(*n, arg(3), arg(4));
    else relay<Twist>(*n, arg(3), arg(4));
  } else if (role == "listen") {
    auto s = n->create_subscription<Twist>(arg(2), 10, [](Twist::ConstSharedPtr) {});
    for (helix_gate::Pace pace(20); rclcpp::ok();) pace.wait();
  } else if (role == "driver") {
    FILE* log = open_log(arg(3));
    if (!log) return 2;
    const bool robot = arg(2).ends_with("request");
    auto s = robot ? nullptr : n->create_subscription<Twist>(arg(2), 10, [](Twist::ConstSharedPtr) {});
#ifdef HELIX_GATE_UNITREE
    auto q = robot ? n->create_subscription<unitree_api::msg::Request>(arg(2), 10, [](unitree_api::msg::Request::ConstSharedPtr) {}) : nullptr;
#else
    if (robot) return 2;
#endif
    auto g = n->create_subscription<helix_msgs::msg::GateState>(arg(4).empty() ? helix_gate::own(arg(2), "state") : arg(4), rclcpp::QoS(10).best_effort(), [](helix_msgs::msg::GateState::ConstSharedPtr) {});
    rclcpp::MessageInfo info;
    std::string shown;
    double last = sec();
    std::fprintf(log, "B %.6f\n", last);  // a new process
    for (helix_gate::Pace pace(500); rclcpp::ok(); pace.wait()) {
      const double now = sec();
      if (now - last > 0.05) std::fprintf(log, "P %.6f %.3f\n", now, now - last);  // this process did not run
      last = now;
#ifdef HELIX_GATE_UNITREE
      // No room for navigation's stamp here: the age is counted from the gate, which puts its own time into the id.
      for (unitree_api::msg::Request r; q && q->take(r, info);) {
        const auto id = r.header.identity.api_id;
        double vx = 0;
        if (id == 1008 && std::sscanf(r.parameter.c_str(), "{\"x\":%lf", &vx) != 1) vx = NAN;
        if (id == 1008 || id == 1003) std::fprintf(log, "M %.6f %g %.6f 0\n", sec(), vx, static_cast<double>(r.header.identity.id) / 1e9);
        else std::fprintf(log, "X %.6f %ld\n", sec(), static_cast<long>(id));
      }
#endif
      for (Twist t; s && s->take(t, info);) std::fprintf(log, "M %.6f %g %.6f %.0f\n", sec(), t.linear.x, t.linear.z, t.angular.x);
      for (helix_msgs::msg::GateState m; g->take(m, info);) {
        const auto text = std::string(m.latched ? "latched" : "open") + "|" + m.causes + "|" + m.blocking + "|" + m.token;
        if (text != shown) std::fprintf(log, "G %.6f %s\n", sec(), text.c_str());
        shown = text;
      }
    }
  } else {
    return 2;
  }
  return 0;
}
