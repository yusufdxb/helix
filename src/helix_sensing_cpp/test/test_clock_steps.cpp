// Copyright 2026 Yusuf Guenena
//
// Use of this source code is governed by an MIT-style license.
//
// Wall-clock steps must not change what AnomalyDetectorNode reports.
//
// This binary interposes clock_gettime(), so the node under test and rclcpp
// read a CLOCK_REALTIME that can be stepped and a CLOCK_MONOTONIC that can be
// moved forward without sleeping. Nothing in the node is mocked. Each scenario
// must emit at exactly the samples at which the unstepped control emits.

#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "helix_sensing_cpp/anomaly_detector_node.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
constexpr int64_t kNsPerSec = 1000000000LL;
std::atomic<int64_t> g_wall_step_ns{0};
std::atomic<int64_t> g_advance_ns{0};
}  // namespace

extern "C" int clock_gettime(clockid_t id, struct timespec * ts) noexcept
{
  const int rc = static_cast<int>(syscall(SYS_clock_gettime, id, ts));
  if (rc != 0 || (id != CLOCK_REALTIME && id != CLOCK_MONOTONIC)) {
    return rc;
  }
  int64_t ns = ts->tv_sec * kNsPerSec + ts->tv_nsec + g_advance_ns.load();
  if (id == CLOCK_REALTIME) {
    ns += g_wall_step_ns.load();
  }
  ts->tv_sec = ns / kNsPerSec;
  ts->tv_nsec = ns % kNsPerSec;
  return 0;
}

namespace
{
using helix_sensing_cpp::AnomalyDetectorNode;

struct Step
{
  double at_s;           // scenario time
  double wall_offset_s;  // wall clock offset from then on
};

constexpr double kHour = 3600.0;
constexpr double kSampleDt = 0.25;

enum class Fault { kStale, kRunaway };

// A runaway value grows tenfold per sample: a constant one would enter the
// window and stop looking anomalous before the 2 s duration gate opens.
double fault_sample(Fault fault, int n)
{
  return fault == Fault::kStale ? std::nan("") : 1000.0 * std::pow(10.0, n);
}

// Emission times of the unstepped scenario: from 2 s into each fault, at 1 Hz.
const std::vector<double> kExpected{
  22, 23, 24, 25, 26, 27, 28, 29, 42, 43, 44, 45, 46, 47, 48, 49};

// Healthy 0-20 s, fault 20-30 s, healthy 30-40 s, fault from 40 s to the end.
// Returns the scenario times at which a FaultEvent was emitted.
std::vector<double> run(
  const std::vector<Step> & steps, Fault fault, double end_s = 50.0)
{
  g_wall_step_ns = 0;
  rclcpp::NodeOptions opts;
  opts.parameter_overrides(
    {
      rclcpp::Parameter("window_size", 20),
      rclcpp::Parameter("emit_cooldown_s", 1.0),
      rclcpp::Parameter("min_anomaly_duration_s", 2.0),
    });
  auto node = std::make_shared<AnomalyDetectorNode>(opts);
  node->configure();
  node->activate();

  std::vector<double> emitted;
  std::size_t seen = 0;
  int fault_samples = 0;
  const int samples = static_cast<int>(end_s / kSampleDt);
  for (int i = 0; i < samples; ++i) {
    const double t = i * kSampleDt;
    for (const auto & step : steps) {
      if (t >= step.at_s) {
        g_wall_step_ns = static_cast<int64_t>(step.wall_offset_s * kNsPerSec);
      }
    }
    const bool in_fault = (t >= 20.0 && t < 30.0) || t >= 40.0;
    fault_samples = in_fault ? fault_samples + 1 : 0;
    node->process_sample_for_test(
      "rate", in_fault ? fault_sample(fault, fault_samples) : 10.0 + (i % 3) * 0.1);
    if (node->fault_count_for_test() != seen) {
      seen = node->fault_count_for_test();
      emitted.push_back(t);
    }
    g_advance_ns += static_cast<int64_t>(kSampleDt * kNsPerSec);
  }
  g_wall_step_ns = 0;
  return emitted;
}

class ClockSteps : public ::testing::TestWithParam<std::vector<Step>> {};
}  // namespace

// Guards the harness: without interposition every test below is vacuous.
TEST(ClockHarness, StepsWallButNotSteadyTime)
{
  rclcpp::Clock wall(RCL_SYSTEM_TIME);
  const double wall_before = wall.now().seconds();
  const auto steady_before = std::chrono::steady_clock::now();
  g_wall_step_ns = static_cast<int64_t>(-kHour * kNsPerSec);
  g_advance_ns += 10 * kNsPerSec;
  const double wall_delta = wall.now().seconds() - wall_before;
  const std::chrono::duration<double> steady_delta =
    std::chrono::steady_clock::now() - steady_before;
  g_wall_step_ns = 0;
  EXPECT_NEAR(wall_delta, 10.0 - kHour, 1.0);
  EXPECT_NEAR(steady_delta.count(), 10.0, 1.0);
}

TEST_P(ClockSteps, StaleFaultsMatchControl)
{
  ASSERT_EQ(run({}, Fault::kStale), kExpected);
  EXPECT_EQ(run(GetParam(), Fault::kStale), kExpected);
}

TEST_P(ClockSteps, ZScoreFaultsMatchControl)
{
  ASSERT_EQ(run({}, Fault::kRunaway), kExpected);
  EXPECT_EQ(run(GetParam(), Fault::kRunaway), kExpected);
}

INSTANTIATE_TEST_SUITE_P(
  Profiles, ClockSteps,
  ::testing::Values(
    std::vector<Step>{{35.0, -kHour}},                    // back, between faults
    std::vector<Step>{{41.0, -kHour}},                    // back, active fault
    std::vector<Step>{{22.5, -kHour}},                    // back, in cooldown
    std::vector<Step>{{22.5, kHour}},                     // forward, in cooldown
    std::vector<Step>{{22.5, -2.0}},                      // small back
    std::vector<Step>{{22.5, -kHour}, {24.5, kHour}, {35.0, -2 * kHour}, {43.5, 0.0}}));

// The case that found the bug: fault, recovery, one hour back, 300 s fault.
TEST(ClockRollback, SecondFaultIsNotMuted)
{
  const auto count_second = [](const std::vector<Step> & steps) {
      int n = 0;
      for (double t : run(steps, Fault::kStale, 340.0)) {
        n += t >= 40.0;
      }
      return n;
    };
  const int control = count_second({});
  EXPECT_EQ(control, 298);
  EXPECT_EQ(count_second({{35.0, -kHour}}), control);
}

// The same cases as in helix_core/test/test_clock_steps.py. The node is not spun:
// the kernel's waits do not follow the clock that this file moves forward.
class AfterAFreeze : public ::testing::TestWithParam<std::vector<double>>
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<AnomalyDetectorNode>(rclcpp::NodeOptions());
    node_->configure();
    node_->activate();
  }
  void pass(double seconds)
  {
    g_advance_ns += static_cast<int64_t>(seconds * kNsPerSec);
    node_->note_alive_for_test();
  }
  // Time in which the node ran, in steps short enough not to look like a pause.
  void run_for(double seconds)
  {
    for (double t = 0.0; t < seconds; t += 0.1) {
      pass(0.1);
    }
  }
  void bad() {node_->process_sample_for_test("rate", std::nan(""));}

  std::shared_ptr<AnomalyDetectorNode> node_;
};

TEST_P(AfterAFreeze, LateRedeliveryDoesNotLengthenAnAnomaly)
{
  bad();
  for (double seconds : GetParam()) {
    run_for(0.3);
    pass(seconds);
  }
  run_for(3.0);
  bad();
  bad();
  EXPECT_EQ(node_->fault_count_for_test(), 0u);
}

INSTANTIATE_TEST_SUITE_P(
  Freezes, AfterAFreeze,
  ::testing::Values(std::vector<double>{7.0}, std::vector<double>{7.0, 0.4}));

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
