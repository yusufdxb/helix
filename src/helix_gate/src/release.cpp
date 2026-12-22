// helix_gate_release: shows why the gate is latched, asks, and releases it.
//   ros2 run helix_gate helix_gate_release [--yes] [OUTPUT]      OUTPUT: the gate's output, default /cmd_vel
// Exit status: 0 released, 1 refused or not confirmed, 2 no gate.
#include <iostream>

#include "helix_gate/ros.hpp"
#include "helix_msgs/msg/gate_state.hpp"
#include "helix_msgs/srv/release_stop.hpp"

// 0 released, 1 refused or not confirmed, 2 no answer, 3 no gate found
static int release(bool yes, const std::string& topic) {
  using namespace std::chrono_literals;
  auto n = std::make_shared<rclcpp::Node>("helix_gate_release", helix_gate::fixed_options());
  const std::string output = helix_gate::resolved(*n, topic);
  helix_msgs::msg::GateState s;
  auto sub = n->create_subscription<helix_msgs::msg::GateState>(helix_gate::own(output, "state"), rclcpp::QoS(1).best_effort(), [](helix_msgs::msg::GateState::ConstSharedPtr) {});
  auto client = n->create_client<helix_msgs::srv::ReleaseStop>(helix_gate::own(output, "release"));
  rclcpp::MessageInfo info;
  helix_gate::Pace pace(100);
  const auto newest = [&](double seconds) {
    bool got = false;
    for (const auto end = helix_gate::boot_ns() + static_cast<helix_gate::Ns>(seconds * 1e9); !got && helix_gate::boot_ns() < end; pace.wait())
      while (sub->take(s, info)) got = true;
    return got;
  };
  if (!newest(10)) return 3;
  std::cout << "latched: " << (s.latched ? s.causes : "no") << "\nblocking: " << (s.blocking.empty() ? "nothing" : s.blocking) << "\n";
  if (!s.latched) return 0;
  if (!yes) {
    std::cout << "The robot can move after this. Release? Type yes: " << std::flush;
    std::string a;
    // The token is the one shown with the causes above, not a newer one: what the operator did not see is not released.
    if (!std::getline(std::cin, a) || a != "yes") return std::cout << "not released\n", 1;
  }
  for (int i = 0; i < 1000 && !client->service_is_ready(); ++i) pace.wait();
  auto q = std::make_shared<helix_msgs::srv::ReleaseStop::Request>();
  q->token = s.token;
  auto f = client->async_send_request(q);
  if (rclcpp::spin_until_future_complete(n, f, 5s) != rclcpp::FutureReturnCode::SUCCESS) return std::cerr << "no answer\n", 2;
  const auto r = f.get();
  std::cout << (r->released ? "released" : "refused: " + r->message) << "\n";
  return r->released ? 0 : 1;
}

int main(int argc, char** argv) {
  bool yes = false;
  std::string output = "/cmd_vel";
  for (int i = 1; i < argc && std::string(argv[i]) != "--ros-args"; ++i)
    if (std::string(argv[i]) == "--yes") yes = true;
    else output = argv[i];
  // With Cyclone DDS, after the wall clock was stepped back, a new participant sometimes never finds the gate, and
  // the next one does. So a new one is made instead of waiting longer.
  for (int i = 0; i < 4; ++i) {
    rclcpp::init(argc, argv);
    const int r = release(yes, output);
    rclcpp::shutdown();
    if (r != 3) return r;
    std::cerr << "no word from a gate yet\n";
  }
  std::cerr << "no gate\n";
  return 2;
}
