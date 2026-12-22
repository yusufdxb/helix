// What HELIX tells the rest of the system: /helix/mode (text) and /helix/stop (a heartbeat).
// Pure C++, no ROS. Thread-safe.
//
//   OBSERVE            HELIX may act on nothing, so it makes no statement about the system
//   STARTING ...       no evidence yet that the critical nodes work: stop is asserted
//   OK                 stop is not asserted
//   DEGRADED a->b,...  a backup took over: stop is not asserted
//   SAFE_STOP a,...    latched. Nothing in the running healer clears it, and with a latch file it
//                      also survives a restart. Release = stop HELIX, delete the file, start HELIX.
#pragma once

#include <mutex>
#include <string>
#include <vector>

namespace helix_healer {

class Mode {
 public:
  // latch_file empty: a stop is lost when the healer process ends. Otherwise the file must be
  // usable; an existing file, whatever it holds, means a stop is latched. Throws std::runtime_error.
  Mode(bool observe, std::string latch_file);

  // Looks at the latch file again. Another healer may have written it, so this runs before every "no
  // stop". A file that appeared, or can no longer be checked or created, latches the stop: returns why, else "".
  std::string refresh();
  // Returns the error of writing the latch file, or "" (the stop is latched in memory either way).
  std::string stop(const std::string& what);
  void degraded(const std::string& what);
  void ready();                   // the critical nodes were all seen working
  void lost();                    // that evidence is gone (launcher exited, healer frozen): back to STARTING
  void waiting(std::string who);  // shown while STARTING

  std::string text() const;
  bool observing() const { return observe_; }
  bool persistent() const { return !file_.empty(); }
  bool stopped() const;
  bool starting() const;
  bool stop_asserted() const;  // value of /helix/stop: true unless OK or DEGRADED

 private:
  std::string refresh_locked();
  const bool observe_;
  const std::string file_;
  mutable std::mutex mu_;
  bool ready_ = false;
  bool stopped_ = false;
  std::string waiting_;
  std::vector<std::string> stops_, degraded_;
};

// Time base that advances only while this process observes. `raw` must come from a monotonic clock.
//
// A gap between two calls longer than max_gap means the process did not run (SIGSTOP, a stalled host).
// That time is left out: it is neither evidence against a node nor healthy time. After a freeze, a gap of
// kFreezeS or more, time also stands still for kSettleS more: whatever arrives then may have waited in a
// queue, and must be dropped. No sender's clock is involved, because it may be another computer's.
class PauseClock {
 public:
  static constexpr double kFreezeS = 0.5;  // a queued message is accepted when it is at most this old
  static constexpr double kSettleS = 1.0;  // enough to empty queues of a running process
  explicit PauseClock(double max_gap_s = 0.5) : max_gap_(max_gap_s) {}
  double now(double raw);
  bool settling(double raw);     // drop input
  int freezes() const;           // how many so far
  double last_freeze_s() const;  // length of the latest one
  void set_max_gap(double s);

 private:
  double max_gap_;
  mutable std::mutex mu_;
  double last_ = 0, paused_ = 0, settle_until_ = -1, last_freeze_ = 0;
  int freezes_ = 0;
};

}  // namespace helix_healer
