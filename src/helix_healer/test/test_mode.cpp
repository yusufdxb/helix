#include <gtest/gtest.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>

#include "helix_healer/mode.hpp"

using namespace helix_healer;
namespace fs = std::filesystem;

namespace {
struct TmpDir {
  fs::path p;
  TmpDir() {
    char b[] = "/tmp/helix_mode_XXXXXX";
    p = mkdtemp(b);
  }
  ~TmpDir() { fs::remove_all(p); }
  std::string file(const std::string& n = "stop.latch") const { return (p / n).string(); }
};
}  // namespace

TEST(Mode, AssertsStopUntilThereIsEvidence) {
  Mode m(false, "");
  EXPECT_TRUE(m.stop_asserted());
  EXPECT_EQ(m.text(), "STARTING");
  m.waiting("a,b");
  EXPECT_EQ(m.text(), "STARTING waiting for a,b");
  m.ready();
  EXPECT_EQ(m.text(), "OK");
  EXPECT_FALSE(m.stop_asserted());
  m.lost();
  EXPECT_TRUE(m.stop_asserted());
}

TEST(Mode, NothingMilderReplacesAStop) {
  Mode m(false, "");
  m.ready();
  m.stop("a");
  m.degraded("b->b2");
  m.ready();
  EXPECT_EQ(m.text(), "SAFE_STOP a");
  m.stop("c");
  m.stop("a");
  EXPECT_EQ(m.text(), "SAFE_STOP a,c");
  EXPECT_TRUE(m.stop_asserted());
}

TEST(Mode, DegradedKeepsEveryHandOver) {
  Mode m(false, "");
  m.ready();
  m.degraded("a->a2");
  m.degraded("b->b2");
  EXPECT_EQ(m.text(), "DEGRADED a->a2,b->b2");
  EXPECT_FALSE(m.stop_asserted());
}

TEST(Mode, StopSurvivesARestartUntilTheFileIsDeleted) {
  TmpDir d;
  {
    Mode m(false, d.file("sub/stop.latch"));
    EXPECT_FALSE(m.stopped());
    m.ready();
    EXPECT_EQ(m.stop("a"), "");
    m.stop("b->b2");
  }
  {
    Mode m(false, d.file("sub/stop.latch"));
    m.ready();
    EXPECT_EQ(m.text(), "SAFE_STOP a,b->b2");
  }
  fs::remove(d.file("sub/stop.latch"));
  Mode m(false, d.file("sub/stop.latch"));
  EXPECT_FALSE(m.stopped());
}

TEST(Mode, AnyExistingLatchFileIsAStop) {
  TmpDir d;
  std::ofstream(d.file()).flush();  // empty, e.g. a crash between create and write
  Mode m(false, d.file());
  EXPECT_TRUE(m.stopped());
  EXPECT_EQ(m.text(), "SAFE_STOP unknown");
}

TEST(Mode, RefusesAnUnusableLatchFile) {
  TmpDir d;
  fs::create_directory(d.file("dir"));
  EXPECT_THROW(Mode(false, d.file("dir")), std::runtime_error);
  std::ofstream(d.file("plain")) << "x";
  EXPECT_THROW(Mode(false, d.file("plain/stop.latch")), std::runtime_error);  // parent is a file
}

TEST(Mode, FailedLatchWriteStillStops) {
  TmpDir d;
  Mode m(false, d.file("gone/stop.latch"));
  m.ready();
  fs::remove_all(d.p / "gone");
  EXPECT_NE(m.stop("a"), "");
  EXPECT_TRUE(m.stop_asserted());
}

TEST(Mode, ObservingNeverStopsNorWrites) {
  TmpDir d;
  Mode m(true, d.file());
  m.ready();
  m.stop("a");
  EXPECT_EQ(m.text(), "OBSERVE");
  EXPECT_FALSE(m.stopped());
  EXPECT_FALSE(fs::exists(d.file()));
}

TEST(PauseClock, LeavesOutOnlyLongGaps) {
  PauseClock c(0.5);
  EXPECT_DOUBLE_EQ(c.now(0.1), 0.1);
  EXPECT_DOUBLE_EQ(c.now(0.5), 0.5);
  EXPECT_DOUBLE_EQ(c.now(10.5), 0.5);  // stopped for 10 s
  EXPECT_DOUBLE_EQ(c.now(10.6), 0.6);
  EXPECT_DOUBLE_EQ(c.now(10.55), 0.6);  // another thread with a slightly older reading
  EXPECT_DOUBLE_EQ(c.paused(), 10.0);
}
