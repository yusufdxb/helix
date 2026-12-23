#include "helix_gate/gate.hpp"

#include <cstdio>
#include <stdexcept>

namespace helix_gate {

void Config::validate() const {
  for (Ns t : {command_timeout, supervisor_timeout, watch_timeout, max_pause, settle, stream_span})
    if (t < 20 * kMs || t > 5000 * kMs) throw std::invalid_argument("gate: every time must be between 0.02 and 5 s");
  // Otherwise one message, from before its sender died, could satisfy a release on its own.
  for (Ns t : {command_timeout, supervisor_timeout, watch_timeout})
    if (settle < t + 100 * kMs) throw std::invalid_argument("gate: settle must exceed every timeout by 0.1 s");
  if (stream_count < 2) throw std::invalid_argument("gate: stream_count must be at least 2");
  if (stream_span >= command_timeout * (stream_count - 1))
    throw std::invalid_argument("gate: no stream could ever satisfy stream_span");
}

std::string names(uint32_t c) {
  static constexpr const char* kNames[] = {"start", "supervisor_stop", "supervisor_lost", "supervisor_changed",
      "watch_lost", "watch_fired", "no_driver", "driver_changed", "paused", "bad_command", "command_conflict", "operator",
      "commands_lost", "watch_changed"};
  std::string out;
  for (size_t i = 0; i < std::size(kNames); ++i)
    if (c & (1u << i)) out += (out.empty() ? "" : ",") + std::string(kNames[i]);
  return out;
}

Gate::Gate(const Config& cfg, uint64_t epoch, Ns now) : cfg_(cfg), epoch_(epoch), last_run_(now) {
  cfg_.validate();
  event(kStart);
  set(kSupervisorLost, true);
  set(kNoDriver, true);
  if (cfg_.need_watch) set(kWatchLost, true);
}

void Gate::close() {
  passing_ = moving_ = false;
  run_ = 0;
  ++stops_;
}

void Gate::event(Cause c) {
  causes_ |= c;
  ++latch_id_;  // a token handed out before this does not count any more
  close();
}

void Gate::set(Cause c, bool on) {
  if (on && !(active_ & c)) event(c);
  active_ = on ? active_ | c : active_ & ~c;
}

void Gate::pause_check(Ns now) {
  // Whatever arrived while this process did not run is of unknown age, however fresh it looks now.
  if (now - last_run_ > cfg_.max_pause) {
    event(kPaused);
    sup_ok_since_ = watch_ok_since_ = -1;
    motion_seen_ = true, motion_last_ = now;
  }
  if (now > last_run_) last_run_ = now;
}

void Gate::tick(Ns now) {
  pause_check(now);
  if (!sup_seen_ || now - sup_last_ > cfg_.supervisor_timeout) sup_ok_since_ = -1, set(kSupervisorLost, true);
  if (cfg_.need_watch && (!watch_seen_ || now - watch_last_ > cfg_.watch_timeout))
    watch_ok_since_ = -1, set(kWatchLost, true);
  if (passing_ && now - cmd_last_ > cfg_.command_timeout) {
    if (moving_) event(kCommandsLost);
    else close();
  }
}

void Gate::supervisor(Ns now, uint64_t source, bool stop) {
  tick(now);
  if (sup_seen_ && source != sup_source_) event(kSupervisorChanged), sup_ok_since_ = -1;
  sup_source_ = source, sup_seen_ = true, sup_last_ = now;
  set(kSupervisorLost, false);
  set(kSupervisorStop, stop);
  if (stop) sup_ok_since_ = -1;
  else if (sup_ok_since_ < 0) sup_ok_since_ = now;
}

void Gate::watch(Ns now, uint64_t source, uint64_t gate, Ns sent, bool fired) {
  tick(now);
  if (gate != epoch_) return;
  if (!cfg_.need_watch || now - sent > cfg_.watch_timeout || sent > now) return;  // old, or not from this computer
  if (watch_seen_ && source != watch_source_) event(kWatchChanged), watch_ok_since_ = -1;
  if (source != watch_source_ || sent > watch_last_) watch_last_ = sent;
  watch_source_ = source;
  watch_seen_ = true;
  set(kWatchLost, false);
  set(kWatchFired, fired);
  if (fired) watch_ok_since_ = -1;
  else if (watch_ok_since_ < 0) watch_ok_since_ = now;
}

void Gate::driver(Ns now, uint64_t identity) {
  tick(now);
  if (driver_known_ && identity != driver_ && identity != 0 && driver_ != 0) event(kDriverChanged);
  driver_ = identity, driver_known_ = true;
  set(kNoDriver, identity == 0);
}

void Gate::operator_stop(Ns now) {
  tick(now);
  event(kOperator);
}

bool Gate::command(Ns now, uint64_t source, bool finite, bool neutral) {
  tick(now);
  if (!finite) {
    event(kBadCommand);
    motion_seen_ = true, motion_last_ = now;
    return false;
  }
  if (!neutral) motion_seen_ = true, motion_last_ = now;
  const bool fresh = cmd_seen_ && now - cmd_last_ <= cfg_.command_timeout;
  if (fresh && source != cmd_source_) {
    event(kCommandConflict);
  }
  if (!fresh || source != cmd_source_) run_ = 0;
  cmd_source_ = source, cmd_seen_ = true, cmd_last_ = now;
  if (latched()) return false;
  if (run_++ == 0) run_start_ = now;
  if (!passing_ && (run_ < cfg_.stream_count || now - run_start_ < cfg_.stream_span)) return false;
  passing_ = true, moving_ = !neutral;
  return true;
}

std::string Gate::token() const {
  char b[48];
  std::snprintf(b, sizeof b, "%016llx-%llu", static_cast<unsigned long long>(epoch_), static_cast<unsigned long long>(latch_id_));
  return b;
}

std::string Gate::blocking(Ns now) const {
  std::string out;
  const auto add = [&](const std::string& s) { out += (out.empty() ? "" : ", ") + s; };
  if (active_) add(names(active_));
  if (!(active_ & (kSupervisorLost | kSupervisorStop)) && (sup_ok_since_ < 0 || now - sup_ok_since_ < cfg_.settle))
    add("supervisor not steady yet");
  if (cfg_.need_watch && !(active_ & (kWatchLost | kWatchFired)) && (watch_ok_since_ < 0 || now - watch_ok_since_ < cfg_.settle))
    add("watcher not steady yet");
  // A release permits motion; it must not start it. So nothing may be asking for motion now.
  if (motion_seen_ && now - motion_last_ < cfg_.settle) add("something still commands motion");
  return out;
}

std::string Gate::release(Ns now, const std::string& t) {
  tick(now);
  if (!latched()) return "not latched";
  if (t != token()) return "stale token: the gate restarted, or something new happened since it was read";
  const auto why = blocking(now);
  if (!why.empty()) return why;
  causes_ = 0;
  ++latch_id_;
  run_ = 0;
  return "";
}

void Watch::gate(Ns now, uint64_t epoch, Ns sent, bool latched) {
  if (epoch == 0 || sent > now || now - sent > timeout_) return;
  if (epoch != bound_) {
    // Never heard one: take the first. Lost ours: a successor counts once it is latched. Otherwise it is none of ours.
    if (fired_ ? !latched : bound_ != 0) return;
    bound_ = epoch, last_ = sent;
  }
  if (sent > last_) last_ = sent;
  if (latched) fired_ = false;  // the gate has taken over, and stays shut
}

void Watch::tick(Ns now) {
  // After a pause of its own the watcher first reads what waited for it.
  if (now - last_run_ > 100 * kMs) grace_until_ = now + 50 * kMs;
  if (now > last_run_) last_run_ = now;
  const bool lost = bound_ ? now - last_ > timeout_ : now - start_ > start_timeout_;
  if (lost && !fired_ && now > grace_until_) fired_ = true, ++stops_;
}

bool StopBurst::due(Ns now) {
  if (now >= until_ || now < next_) return false;
  next_ = now + period_;
  return true;
}

}  // namespace helix_gate
