// Decides whether a motion command may reach the driver. Pure C++, no ROS, no threads, no clock:
// the caller passes the time, in ns, from a clock that never steps (the nodes use CLOCK_BOOTTIME).
//
// The gate starts latched. It passes a command only while all of these hold:
//   - it is not latched
//   - the supervisor's stop signal is fresh and says "no stop"
//   - its watcher is alive (see Watch)
//   - commands arrive as a steady stream from one source
// Losing the command stream only closes the gate: a new steady stream opens it again.
// Everything else latches it, and only release() with the current token opens it.
#pragma once

#include <cstdint>
#include <string>

namespace helix_gate {

using Ns = int64_t;
constexpr Ns kMs = 1'000'000;

struct Config {
  Ns command_timeout = 300 * kMs;
  Ns supervisor_timeout = 500 * kMs;  // /helix/stop is sent at 10 Hz
  Ns watch_timeout = 500 * kMs;       // the watcher beats at 20 Hz
  Ns max_pause = 300 * kMs;           // the gate itself did not run for this long
  Ns settle = 500 * kMs;              // how long all must be well, and the command neutral, before a release
  Ns stream_span = 100 * kMs;         // a stream is at least stream_count commands over this time;
  int stream_count = 3;               // a backlog delivered at once is not a stream
  bool need_watch = true;
  // Throws std::invalid_argument for values that would switch a check off.
  void validate() const;
};

// Whether a message is young enough to act on, from its age since it was SENT. Both times are read from the same wall
// clock, so a step of that clock only spoils the messages that were under way at that moment.
// A negative age means that the clocks do not agree: not usable either.
constexpr bool recent(Ns age, Ns limit) { return age >= -20 * kMs && age <= limit; }

enum Cause : uint32_t {
  kStart = 1u << 0,              // this gate process has not been released yet
  kSupervisorStop = 1u << 1,     // the supervisor asks for a stop
  kSupervisorLost = 1u << 2,     // no stop signal within supervisor_timeout
  kSupervisorChanged = 1u << 3,  // another process sends the stop signal
  kWatchLost = 1u << 4,
  kWatchFired = 1u << 5,         // the watcher missed the gate and stopped the robot itself
  kNoDriver = 1u << 6,           // nothing receives the gate's output
  kDriverChanged = 1u << 7,
  kPaused = 1u << 8,             // the gate was frozen or starved: its input queues cannot be trusted
  kBadCommand = 1u << 9,         // not a finite number
  kCommandConflict = 1u << 10,   // two sources command at once
  kOperator = 1u << 11,
};
std::string names(uint32_t causes);

class Gate {
 public:
  Gate(const Config& cfg, uint64_t epoch, Ns now);

  // Inputs. Feed stops before commands. `source` identifies the sending process (its DDS writer).
  void supervisor(Ns now, uint64_t source, bool stop);
  void watch(Ns now, Ns sent, bool fired);
  void driver(Ns now, uint64_t identity);  // 0 = nobody receives the output
  void operator_stop(Ns now);
  // True: pass this command on now.
  bool command(Ns now, uint64_t source, bool finite, bool neutral);
  // Call often, and first after every wait. Applies the timeouts.
  void tick(Ns now);

  // Empty string: released. Otherwise the reason why not.
  std::string release(Ns now, const std::string& token);

  bool latched() const { return causes_ != 0; }
  bool passing() const { return passing_; }
  uint32_t causes() const { return causes_; }
  std::string token() const;
  std::string blocking(Ns now) const;
  // Counts every event after which the driver must be told to stop.
  uint64_t stops() const { return stops_; }

 private:
  void pause_check(Ns now);
  void set(Cause c, bool active);  // a condition that lasts
  void event(Cause c);             // something that happened
  void close();

  const Config cfg_;
  const uint64_t epoch_;
  uint32_t causes_ = 0, active_ = 0;
  uint64_t latch_id_ = 0, stops_ = 0;
  bool passing_ = false;
  Ns last_run_;
  uint64_t sup_source_ = 0, driver_ = 0, cmd_source_ = 0;
  bool sup_seen_ = false, watch_seen_ = false, driver_known_ = false;
  Ns sup_last_ = 0, sup_ok_since_ = -1, watch_last_ = 0, watch_ok_since_ = -1;
  Ns cmd_last_ = 0, run_start_ = 0, motion_last_ = 0;
  int run_ = 0;
  bool cmd_seen_ = false, motion_seen_ = false;
};

// The second process: it hears the gate's state and tells the driver to stop when the gate is gone.
// It can only stop. It fires once per loss, and says so until the gate is back and latched.
class Watch {
 public:
  explicit Watch(Ns now, Ns timeout = 300 * kMs) : timeout_(timeout), last_run_(now) {}
  void gate(Ns now, Ns sent, bool latched);
  void tick(Ns now);  // call after all waiting gate messages were fed
  bool fired() const { return fired_; }
  uint64_t stops() const { return stops_; }

 private:
  const Ns timeout_;
  Ns last_run_, grace_until_ = 0, last_ = 0;
  bool seen_ = false, fired_ = false;
  uint64_t stops_ = 0;
};

// Repeats a stop for a while, then is silent. Silence matters: requests repeated for ever would
// fight a person who drives the robot with its own remote control.
class StopBurst {
 public:
  explicit StopBurst(Ns length = 1000 * kMs, Ns period = 50 * kMs) : length_(length), period_(period) {}
  void start(Ns now) { until_ = now + length_, next_ = now; }
  void cancel() { until_ = 0; }
  bool due(Ns now);

 private:
  const Ns length_, period_;
  Ns until_ = 0, next_ = 0;
};

}  // namespace helix_gate
