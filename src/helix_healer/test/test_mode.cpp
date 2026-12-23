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

// Two healers may share a file. Read only at startup, the other one's stop was lost when it died.
TEST(Mode, FindsAStopAnotherHealerWrote) {
  TmpDir d;
  Mode a(false, d.file()), b(false, d.file());
  b.ready();
  EXPECT_EQ(b.refresh(), "");
  EXPECT_FALSE(b.stop_asserted());
  a.stop("controller");
  EXPECT_NE(b.refresh(), "");
  EXPECT_EQ(b.text(), "SAFE_STOP controller");
  EXPECT_EQ(b.refresh(), "");  // reported once
  fs::remove(d.file());
  b.refresh();
  EXPECT_TRUE(b.stopped());  // deleting the file releases nothing in a running healer
}

TEST(Mode, ReadyLooksAtTheFileFirst) {
  TmpDir d;
  Mode m(false, d.file());
  std::ofstream(d.file()) << "x\n";
  m.ready();
  EXPECT_TRUE(m.stop_asserted());
}

TEST(Mode, AFileThatCannotBeCheckedIsAStop) {
  for (const bool replaced : {false, true}) {
    TmpDir d;
    Mode m(false, d.file("sub/stop.latch"));
    m.ready();
    fs::remove_all(d.p / "sub");
    if (replaced) std::ofstream(d.file("sub")) << "x";  // the parent is a file now: ENOTDIR
    EXPECT_NE(m.refresh(), "");
    EXPECT_EQ(m.text(), "SAFE_STOP stop_latch_file");
  }
}

TEST(Mode, ADirectoryThatCannotTakeAFileIsAStopForEveryHealer) {
  // /sys takes no new files: not from a user, and not from root in a container, where it is mounted read-only.
  const auto base = std::filesystem::temp_directory_path() / ("helix_mode_ro_" + std::to_string(::getpid()));
  std::filesystem::create_directories(base / "real");
  std::filesystem::create_directory_symlink(base / "real", base / "dir");
  Mode a(false, (base / "dir/latch").string()), b(false, (base / "dir/latch").string());
  a.ready(), b.ready();
  EXPECT_EQ(a.refresh(), "");
  EXPECT_FALSE(b.stop_asserted());
  std::filesystem::remove(base / "dir");
  std::filesystem::create_directory_symlink("/sys", base / "dir");
  if (::access("/sys", W_OK) == 0) {
    std::filesystem::remove_all(base);
    GTEST_SKIP() << "/sys is writable here";
  }
  EXPECT_NE(b.refresh(), "");  // before any stop had to be written
  EXPECT_TRUE(b.stop_asserted());
  EXPECT_EQ(b.text(), "SAFE_STOP stop_latch_file");
  std::filesystem::remove_all(base);
}

TEST(PauseClock, LeavesOutShortStallsButKeepsTheirInput) {
  PauseClock c(0.1);
  EXPECT_DOUBLE_EQ(c.now(0.1), 0.1);
  EXPECT_DOUBLE_EQ(c.now(0.4), 0.1);  // 0.3 s stall
  EXPECT_FALSE(c.settling(0.4));
  EXPECT_DOUBLE_EQ(c.now(0.45), 0.15);
  EXPECT_EQ(c.freezes(), 0);
}

TEST(PauseClock, StandsStillAfterAFreezeUntilQueuesAreEmpty) {
  PauseClock c(0.1);
  EXPECT_DOUBLE_EQ(c.now(0.1), 0.1);
  EXPECT_NEAR(c.now(10.1), 0.1, 1e-9);
  EXPECT_EQ(c.freezes(), 1);
  EXPECT_DOUBLE_EQ(c.last_freeze_s(), 10.0);
  double t = 0;
  for (double raw = 10.1; raw < 11.08; raw += 0.05) {
    EXPECT_TRUE(c.settling(raw));
    t = c.now(raw);
  }
  EXPECT_NEAR(t, 0.1, 1e-9);
  EXPECT_FALSE(c.settling(11.11));
  EXPECT_NEAR(c.now(11.2), 0.2, 1e-9);
  EXPECT_NEAR(c.now(11.15), 0.2, 1e-9);  // another thread with a slightly older reading
}
