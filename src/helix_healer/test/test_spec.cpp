#include <gtest/gtest.h>

#include "helix_healer/spec.hpp"

using namespace helix_healer;

TEST(Spec, ParsesNodesOutputsAndParams) {
  const auto s = parse_spec(R"(
healer tick_hz=50 max_attempts=2   # comment
node cam lifecycle=1 fallback=cam_b cpu_max=0.5
out cam /image 30
exec cam @helix_demo/demo_node --ros-args -p rate_hz:=30.0
node cam_b autostart=0
out cam_b /image
exec cam_b @helix_demo/demo_node
node det critical=0 ros_node=/perception/detector
in det /image
exec det /bin/true
)");
  EXPECT_DOUBLE_EQ(s.p.tick_hz, 50);
  EXPECT_EQ(s.p.max_attempts, 2);
  ASSERT_EQ(s.nodes.size(), 3u);
  const NodeSpec* cam = s.find("cam");
  ASSERT_NE(cam, nullptr);
  EXPECT_TRUE(cam->lifecycle);
  EXPECT_EQ(cam->fallback, "cam_b");
  EXPECT_DOUBLE_EQ(cam->cpu_max, 0.5);
  ASSERT_EQ(cam->outputs.size(), 1u);
  EXPECT_DOUBLE_EQ(cam->outputs[0].hz, 30);
  EXPECT_EQ(cam->argv.size(), 4u);
  EXPECT_DOUBLE_EQ(s.find("cam_b")->outputs[0].hz, 0);
  EXPECT_FALSE(s.find("det")->critical);
  EXPECT_EQ(s.find("det")->ros_node, "/perception/detector");
  EXPECT_TRUE(cam->ros_node.empty());
  EXPECT_EQ(s.find("det")->inputs.at(0), "/image");
}

TEST(Spec, ActDefaultsOnAndParsesObserveOnly) {
  const auto s = parse_spec("node a\nexec a x\nnode b act=0 attach=go2_bridge\nexec b x\n");
  EXPECT_TRUE(s.find("a")->act);
  EXPECT_FALSE(s.find("b")->act);
  EXPECT_EQ(s.find("b")->attach, "go2_bridge");
  EXPECT_THROW(parse_spec("node a act=maybe\nexec a x\n"), std::runtime_error);
}

TEST(Spec, RejectsBadInput) {
  EXPECT_THROW(parse_spec("frobnicate x"), std::runtime_error);
  EXPECT_THROW(parse_spec("node a\n"), std::runtime_error);                       // no exec
  EXPECT_THROW(parse_spec("out a /x\n"), std::runtime_error);                     // before node
  EXPECT_THROW(parse_spec("node a fallback=b\nexec a x\nnode b\nexec b y\n"), std::runtime_error);  // autostart backup
  EXPECT_THROW(parse_spec("node a fallback=zz\nexec a x\n"), std::runtime_error);
  EXPECT_THROW(parse_spec("healer max_attempts=0\n"), std::runtime_error);
  EXPECT_THROW(parse_spec("healer bogus=1\n"), std::runtime_error);
  EXPECT_THROW(parse_spec("node a restart=maybe\nexec a x\n"), std::runtime_error);
  try {
    parse_spec("\n\nnode a cpu_max=lots\n");
    FAIL();
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find("line 3"), std::string::npos);
  }
}

namespace {
std::string why(const std::string& text) {
  try {
    parse_spec(text);
  } catch (const std::runtime_error& e) {
    return e.what();
  }
  return "";
}
}  // namespace

// Before: std::stod accepts "nan" and "inf", and a comparison with NaN is always false, so each of
// these started normally with a check or a budget switched off.
TEST(Spec, RejectsNonFiniteAndOutOfRangeLimits) {
  for (const char* k : {"tick_hz", "stale_periods", "stale_min_s", "degraded_ratio", "rate_window_s", "confirm_s", "verify_s",
                        "startup_grace_s", "backoff_s", "backoff_max_s", "window_s", "loop_s", "cpu_sustain_s",
                        "leak_horizon_s", "leak_min_growth_mb", "victim_grace_s", "common_window_s", "common_hold_s",
                        "lifecycle_timeout_s", "term_grace_s", "learn_s", "resource_period_s", "fast_repair", "core_wait_s",
                        "adaptive", "adaptive_floor_s", "adaptive_stale_mult", "adaptive_min_gaps", "adaptive_min_s",
                        "adaptive_tau_s", "adaptive_cusum_h_min", "adaptive_cusum_mult", "adaptive_confirm_s",
                        "max_attempts", "loop_deaths"})
    for (const char* v : {"nan", "inf", "-inf", "-1", "1e300"})
      EXPECT_NE(why(std::string("healer ") + k + "=" + v + "\n"), "") << k << "=" << v;
  for (const char* v : {"0", "2.5", "1e12"}) EXPECT_NE(why(std::string("healer max_attempts=") + v + "\n"), "") << v;
  for (const char* v : {"nan", "inf", "0", "-1"}) {
    EXPECT_NE(why(std::string("node a cpu_max=") + v + "\nexec a x\n"), "") << v;
    EXPECT_NE(why(std::string("node a rss_max_mb=") + v + "\nexec a x\n"), "") << v;
  }
  for (const char* v : {"nan", "inf", "-20", "0.001"})
    EXPECT_NE(why(std::string("node a\nout a /x ") + v + "\nexec a x\n"), "") << v;
}

TEST(Spec, RejectsABudgetThatNeverRunsOut) {
  EXPECT_NE(why("healer verify_s=30\n").find("budget"), std::string::npos);
  EXPECT_NE(why("healer window_s=5\n").find("budget"), std::string::npos);
  EXPECT_NE(why("healer max_attempts=10\n").find("budget"), std::string::npos);
  EXPECT_EQ(why("healer verify_s=30 window_s=200\n"), "");
}

TEST(Spec, RejectsContradictions) {
  const std::string b = "\nnode b autostart=0\nexec b y\n";
  EXPECT_NE(why("healer backoff_s=5 backoff_max_s=1\n"), "");
  EXPECT_NE(why("node a\nout a /x 0.1\nexec a x\n"), "");                                     // 10 s period, verify_s=5
  EXPECT_NE(why("node a fallback=b\nexec a x\nnode b autostart=0 act=0\nexec b y\n"), "");     // would start an act=0 node
  EXPECT_NE(why("node a fallback=b\nexec a x\nnode b autostart=0 critical=0\nexec b y\n"), "");
  EXPECT_NE(why("node a fallback=b\nexec a x\nnode c fallback=b\nexec c x" + b), "");          // one backup, two copies
  EXPECT_NE(why("node a fallback=b\nexec a x\nnode b autostart=0 fallback=c\nexec b y\n"
                "node c autostart=0 fallback=b\nexec c y\n"), "");                              // endless hand-over
  EXPECT_NE(why("node b autostart=0 fallback=b\nexec b y\n"), "");
  EXPECT_EQ(why("node a fallback=b\nexec a x" + b), "");
}

TEST(Spec, CommandOwners) {
  const std::string n = "node ctl\nout ctl /cmd_vel 20\nexec ctl x\n";
  const auto s = parse_spec(n + "command /cmd_vel ctl /ns/mux\n");
  ASSERT_EQ(s.commands.size(), 1u);
  EXPECT_TRUE(s.commands[0].allows("/ctl"));
  EXPECT_TRUE(s.commands[0].allows("/any/ctl"));
  EXPECT_TRUE(s.commands[0].allows("/ns/mux"));
  EXPECT_FALSE(s.commands[0].allows("/mux"));
  EXPECT_FALSE(s.commands[0].allows("/teleop"));
  EXPECT_NE(why(n + "command /cmd_vel twist_mux\n"), "");  // a managed node bypasses the declared owner
  EXPECT_NE(why("command /cmd_vel\n"), "");
  EXPECT_NE(why("command cmd_vel a\n"), "");
  EXPECT_NE(why("command /cmd_vel a\ncommand /cmd_vel b\n"), "");
}

TEST(Spec, ShippedSpecsParse) {
  for (const char* f : {"nav.spec", "manip.spec", "go2_orin.spec", "twist_mux.spec"})
    EXPECT_NO_THROW(load_spec(std::string(HELIX_SPEC_DIR) + "/" + f)) << f;
}
