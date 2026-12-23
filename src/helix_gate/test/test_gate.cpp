#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <random>
#include <regex>
#include <stdexcept>
#include <string>
#include <vector>

#include "helix_gate/gate.hpp"
#include "helix_gate/sport.hpp"

using namespace helix_gate;

namespace {

// A gate in a world where every partner behaves, until told otherwise. Time moves in 10 ms steps.
struct World {
  Config cfg;
  Ns now = 1000 * kMs;
  Gate g{cfg, 7, now};
  bool sup = true, stop = false, watch = true, fired = false, nav = true, motion = false;
  uint64_t sup_id = 1, nav_id = 10, driver = 5, watch_id = 20;
  int passed = 0;

  void run(int ms) {
    for (const Ns end = now + ms * kMs; now < end;) {
      now += 10 * kMs;
      const Ns t = now / (10 * kMs);
      g.tick(now);
      if (sup && t % 10 == 0) g.supervisor(now, sup_id, stop);
      if (watch && t % 5 == 0) g.watch(now, watch_id, 7, now, fired);
      if (t % 20 == 0) g.driver(now, driver);
      if (nav && t % 5 == 0) passed += g.command(now, nav_id, true, !motion) && motion;
    }
  }
  std::string release() { return g.release(now, g.token()); }
  void arm() {
    motion = false;
    run(1300);
    ASSERT_EQ(release(), "");
    motion = true;
    run(1000);
    ASSERT_TRUE(g.passing());
    passed = 0;
  }
  // Once the next message of every partner has arrived, nothing passes for 3 s, whatever navigation wants.
  void expect_shut(uint32_t cause) {
    run(200);
    passed = 0;
    run(3000);
    EXPECT_EQ(passed, 0);
    EXPECT_TRUE(g.causes() & cause) << names(g.causes());
  }
};

TEST(Gate, StartsLatchedAndNeedsARelease) {
  World w;
  w.motion = true;
  w.expect_shut(kStart);
  w.arm();
  w.run(1000);
  EXPECT_EQ(w.passed, 20);  // 20 Hz, none lost
}

TEST(Gate, SupervisorStopStaysAfterTheSupervisorClearsItOrVanishes) {
  World w;
  w.arm();
  w.stop = true;
  w.run(110);
  const int at = w.passed;
  w.run(1000);
  EXPECT_EQ(w.passed, at);
  w.stop = false;
  w.expect_shut(kSupervisorStop);
  w.sup = false;
  w.expect_shut(kSupervisorStop | kSupervisorLost);
}

TEST(Gate, SilenceOfSupervisorOrWatcherLatches) {
  for (bool which : {true, false}) {
    World w;
    w.arm();
    (which ? w.sup : w.watch) = false;
    w.run(620);
    EXPECT_TRUE(w.g.latched());
    (which ? w.sup : w.watch) = true;
    w.expect_shut(which ? kSupervisorLost : kWatchLost);
    w.arm();
  }
}

TEST(Gate, RestartedSupervisorIsNotTrusted) {
  World w;
  w.arm();
  w.sup_id = 2;  // at once, without a gap
  w.expect_shut(kSupervisorChanged);
  w.arm();
}

TEST(Gate, AReplacedWatcherLatchesAndTheNewOneWorksAfterARelease) {
  World w;
  w.arm();
  w.watch_id = 21;  // at once, without a gap
  w.expect_shut(kWatchChanged);
  w.arm();
  w.run(3000);
  EXPECT_FALSE(w.g.latched());
}

TEST(Gate, TwoWatchersCanNeverBeReleased) {
  World w;
  w.arm();
  w.motion = false;
  for (int i = 0; i < 30; ++i) w.watch_id = 20 + i % 2, w.run(100);
  EXPECT_NE(w.release().find("not steady"), std::string::npos);
}

TEST(Gate, TwoSupervisorsCanNeverBeReleased) {
  World w;
  w.arm();
  w.motion = false;
  for (int i = 0; i < 30; ++i) w.sup_id = 1 + i % 2, w.run(100);
  EXPECT_TRUE(w.g.latched());
  EXPECT_NE(w.release().find("not steady"), std::string::npos);
}

TEST(Gate, SilenceInMotionLatchesAndSilenceAfterZeroOnlyCloses) {
  World w;
  w.arm();
  w.nav = false;
  w.run(290);
  EXPECT_FALSE(w.g.latched());
  w.run(40);
  w.nav = true, w.nav_id = 11;
  w.expect_shut(kCommandsLost);

  w.arm();
  w.motion = false;
  w.run(100);
  const auto stops = w.g.stops();
  w.nav = false;
  w.run(1000);
  EXPECT_FALSE(w.g.passing());
  EXPECT_FALSE(w.g.latched());
  EXPECT_EQ(w.g.stops(), stops + 1);
  w.nav = w.motion = true, w.nav_id = 12;
  w.passed = 0;
  w.run(90);
  EXPECT_EQ(w.passed, 0);
  w.run(400);
  EXPECT_TRUE(w.g.passing());
}

TEST(Gate, ABacklogDeliveredAtOnceDoesNotOpen) {
  World w;
  w.arm();
  w.motion = false;
  w.run(100);
  w.nav = false;
  w.run(1000);
  ASSERT_FALSE(w.g.latched());
  for (int i = 0; i < 100; ++i) EXPECT_FALSE(w.g.command(w.now, 10, true, false));
}

TEST(Gate, OwnFreezeLatchesBeforeAnythingThatWaitedIsRead) {
  World w;
  w.arm();
  w.now += 400 * kMs;
  EXPECT_FALSE(w.g.command(w.now, 10, true, false));
  w.g.supervisor(w.now, 1, false);
  w.expect_shut(kPaused);
}

// Woken after a freeze, a process finds messages that look new. If their senders died meanwhile, nothing may follow.
TEST(Gate, FreezeWithFullQueuesAndDeadSourcesCannotBeReleased) {
  World w;
  w.arm();
  w.now += 2000 * kMs;
  for (int i = 0; i < 10; ++i) {
    w.g.supervisor(w.now, 1, false);
    EXPECT_FALSE(w.g.command(w.now, 10, true, false));
  }
  EXPECT_TRUE(w.g.causes() & kPaused);
  w.sup = w.nav = false;
  w.expect_shut(kPaused);
  EXPECT_NE(w.release().find("supervisor_lost"), std::string::npos);
}

// A timeout runs from the arrival, so a delay shorter than the timeout adds to it. That is the bound: never twice as long.
TEST(Gate, ADelayedHeartbeatExtendsTheTimeoutByItsDelayAtMost) {
  World w;
  w.arm();
  w.sup = false;
  const Ns died = w.now;
  w.run(450);
  w.g.supervisor(w.now, 1, false);  // sent before the supervisor died
  while (!w.g.latched()) w.run(10);
  EXPECT_LE(w.now - died, 2 * w.cfg.supervisor_timeout);
  EXPECT_GT(w.now - died, w.cfg.supervisor_timeout);
}

TEST(Gate, AWatcherOfAnotherGateDoesNotCount) {
  World w;
  w.arm();
  w.watch = false;
  for (int i = 0; i < 100; ++i) w.run(10), w.g.watch(w.now, 20, 8, w.now, false), w.g.watch(w.now, 20, 0, w.now, false);
  w.expect_shut(kWatchLost);
}

TEST(Gate, TwoCommandSourcesLatch) {
  World w;
  w.arm();
  w.g.command(w.now, 99, true, false);
  w.expect_shut(kCommandConflict);
}

TEST(Gate, NonFiniteCommandLatches) {
  World w;
  w.arm();
  EXPECT_FALSE(w.g.command(w.now, 10, false, false));
  w.expect_shut(kBadCommand);
}

TEST(Gate, DriverGoneOrReplacedLatches) {
  World w;
  w.arm();
  w.driver = 6;
  w.expect_shut(kDriverChanged);
  w.arm();
  w.driver = 0;
  w.expect_shut(kNoDriver);
  w.motion = false;
  w.run(1000);
  EXPECT_NE(w.release().find("no_driver"), std::string::npos);
}

TEST(Gate, WatcherThatFiredLatches) {
  World w;
  w.arm();
  w.fired = true;
  w.run(60);
  w.fired = false;
  w.expect_shut(kWatchFired);
}

TEST(Gate, OldWatcherHeartbeatsDoNotCount) {
  World w;
  w.arm();
  w.watch = false;
  const Ns sent = w.now;
  for (int i = 0; i < 100; ++i) w.run(10), w.g.watch(w.now, 20, 7, sent, false);
  w.expect_shut(kWatchLost);
}

TEST(Release, RefusedWhileSomethingCommandsMotion) {
  World w;
  w.arm();
  w.g.operator_stop(w.now);
  w.run(1300);
  EXPECT_NE(w.release().find("commands motion"), std::string::npos);
  EXPECT_TRUE(w.g.latched());
  w.motion = false;
  w.run(1100);
  EXPECT_EQ(w.release(), "");
}

TEST(Release, TokenWorksOnceAndNotAfterANewCause) {
  World w;
  w.motion = false;
  w.run(1300);
  const auto t = w.g.token();
  EXPECT_NE(w.g.release(w.now, ""), "");
  ASSERT_EQ(w.g.release(w.now, t), "");
  w.g.operator_stop(w.now);
  w.run(1000);
  EXPECT_NE(w.g.release(w.now, t).find("stale token"), std::string::npos);  // replayed
  const auto seen = w.g.token();
  w.g.operator_stop(w.now);  // a second stop the operator has not seen
  w.run(1300);
  EXPECT_NE(w.g.release(w.now, seen).find("stale token"), std::string::npos);
  EXPECT_EQ(w.release(), "");
}

TEST(Release, TokenOfAnEarlierGateProcessIsRefused) {
  World a;
  World b;
  Gate other(b.cfg, 8, b.now);
  EXPECT_NE(a.g.token(), other.token());
}

TEST(Release, RefusedUntilEverythingIsSteady) {
  World w;
  w.motion = false;
  w.stop = true;
  w.run(2000);
  EXPECT_NE(w.release().find("supervisor_stop"), std::string::npos);
  w.stop = false;
  w.run(900);
  EXPECT_NE(w.release().find("not steady"), std::string::npos);
  w.run(300);
  EXPECT_EQ(w.release(), "");
}

// Random faults for a simulated hour: motion passes only if there was a release since the last fault.
TEST(Gate, RandomFaultsNeverPassWithoutARelease) {
  std::mt19937 r(1);
  World w;
  w.arm();
  for (int i = 0; i < 2000; ++i) {
    switch (r() % 9) {
      case 0: w.stop = true, w.run(150), w.stop = false; break;
      case 1: w.sup = false, w.run(700), w.sup = true; break;
      case 2: w.watch = false, w.run(700), w.watch = true; break;
      case 3: ++w.sup_id, w.run(150); break;
      case 4: w.now += (301 + r() % 3000) * kMs, w.g.tick(w.now); break;
      case 5: w.g.operator_stop(w.now); break;
      case 6: ++w.driver, w.run(250); break;
      case 7: w.g.command(w.now, 10, false, false); break;
      case 8: ++w.watch_id, w.run(100); break;
    }
    ASSERT_TRUE(w.g.latched());
    w.passed = 0;
    w.run(static_cast<int>(r() % 1500));
    ASSERT_EQ(w.passed, 0) << i;
    w.arm();
  }
}

TEST(Gate, BadLimitsAreRefused) {
  for (Ns bad : {Ns{0}, Ns{-1}, 6000 * kMs, std::numeric_limits<Ns>::max()}) {
    for (auto member : {&Config::command_timeout, &Config::supervisor_timeout, &Config::watch_timeout, &Config::max_pause, &Config::settle}) {
      Config c;
      c.*member = bad;
      EXPECT_THROW(Gate(c, 1, 0), std::invalid_argument);
    }
  }
}

TEST(Gate, SettleShorterThanAHeartbeatTimeoutIsRefused) {
  Config c;
  c.settle = c.supervisor_timeout + 99 * kMs;
  EXPECT_THROW(c.validate(), std::invalid_argument);
}

struct Watched {
  Ns now = 0;
  Watch w{0};
  void run(int ms, uint64_t epoch, bool latched) {
    for (const Ns end = now + ms * kMs; now < end;) {
      now += 10 * kMs;
      if (epoch && now % (50 * kMs) == 0) w.gate(now, epoch, now, latched);
      w.tick(now);
    }
  }
};

TEST(Watch, FiresOncePerLossAndUntilTheGateIsBackAndLatched) {
  Watched x;
  x.run(1000, 1, false);
  EXPECT_FALSE(x.w.fired());
  x.run(290, 0, false);
  EXPECT_FALSE(x.w.fired());
  x.run(60, 0, false);
  EXPECT_TRUE(x.w.fired());
  x.run(5000, 0, false);
  EXPECT_EQ(x.w.stops(), 1u);
  x.run(200, 1, false);
  EXPECT_TRUE(x.w.fired());  // back, but not latched yet: the gate must be told
  x.run(100, 1, true);
  EXPECT_FALSE(x.w.fired());
}

TEST(Watch, ActsWhenItHearsNoGateAfterItsOwnStart) {
  Watched x;
  x.run(990, 0, false);
  EXPECT_FALSE(x.w.fired());
  x.run(60, 0, false);
  EXPECT_TRUE(x.w.fired());
  x.run(500, 1, false);
  EXPECT_TRUE(x.w.fired());  // it may have been driving all the time
  x.run(100, 1, true);
  EXPECT_FALSE(x.w.fired());
  EXPECT_EQ(x.w.stops(), 1u);
}

TEST(Watch, AnotherGateDoesNotStandInForItsOwn) {
  Watched x;
  x.run(1000, 1, false);
  x.run(200, 2, true);
  EXPECT_EQ(x.w.bound(), 1u);
  x.run(200, 2, false);
  EXPECT_TRUE(x.w.fired());
  EXPECT_EQ(x.w.bound(), 1u);
  x.run(100, 2, true);  // a latched successor may take over
  EXPECT_FALSE(x.w.fired());
  EXPECT_EQ(x.w.bound(), 2u);
}

TEST(Watch, OldStateDoesNotKeepItQuiet) {
  Watched x;
  x.run(500, 1, false);
  const Ns sent = x.now;
  for (int i = 0; i < 100; ++i) x.w.gate(x.now, 1, sent, false), x.run(10, 0, false);
  EXPECT_TRUE(x.w.fired());
}

TEST(Watch, WokenWithOldStateInItsQueueItFires) {
  Watched x;
  x.run(1000, 1, false);
  const Ns sent = x.now;
  x.now += 2000 * kMs;
  x.w.gate(x.now, 1, sent, false);  // what waited
  x.run(100, 0, false);
  EXPECT_TRUE(x.w.fired());
}

TEST(StopBurst, RepeatsThenFallsSilent) {
  StopBurst b;
  EXPECT_FALSE(b.due(5));
  b.start(0);
  int sent = 0;
  for (Ns t = 0; t < 10'000 * kMs; t += 5 * kMs) sent += b.due(t);
  EXPECT_EQ(sent, 20);
}

TEST(Sport, OnlyMoveAndStopMoveNeverDamp) {
  EXPECT_FALSE(sport_allowed(1001));
  EXPECT_EQ(static_cast<int64_t>(SportApi::StopMove), 1003);
  const double inf = std::numeric_limits<double>::infinity(), nan = std::nan("");
  std::vector<double> v{0, -0.0, 1e-9, 0.3, -0.3, 1e300, -1e300, inf, -inf, nan, 1001, 1e-4};
  std::mt19937_64 r(2);
  for (int i = 0; i < 20; ++i) {
    const uint64_t bits = r();
    double d;
    static_assert(sizeof d == sizeof bits);
    std::memcpy(&d, &bits, sizeof d);
    v.push_back(d);
  }
  const std::regex json(R"(\{"x":-?\d+\.\d{4},"y":-?\d+\.\d{4},"z":-?\d+\.\d{4}\})");
  for (double x : v)
    for (double y : v)
      for (double z : v) {
        const auto q = to_sport(x, y, z);
        const auto id = static_cast<int64_t>(q.api);
        ASSERT_TRUE(id == 1003 || id == 1008);
        ASSERT_EQ(id == 1008, std::regex_match(q.parameter, json)) << q.parameter;
        if (!(std::isfinite(x) && std::isfinite(y) && std::isfinite(z))) {
          ASSERT_EQ(id, 1003);
        }
      }
  EXPECT_EQ(static_cast<int64_t>(to_sport(0, 0, 0).api), 1003);
  EXPECT_EQ(to_sport(0.3, 0, -0.25).parameter, R"({"x":0.3000,"y":0.0000,"z":-0.2500})");
}

}  // namespace
