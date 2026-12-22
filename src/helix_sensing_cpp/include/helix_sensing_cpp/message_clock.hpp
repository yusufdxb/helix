// Copyright 2026 Yusuf Guenena
//
// Use of this source code is governed by an MIT-style license.
//
// When was this message sent? The C++ counterpart of sent_at() and spin() in
// helix_core/timebase.py; keep the two in step.
//
// A node that was frozen (SIGSTOP, a starved CPU) finds a queue of messages
// when it runs again. By callback time they all look fresh, so a one-second
// fault can look as long as the freeze, and a long one brief.

#ifndef HELIX_SENSING_CPP__MESSAGE_CLOCK_HPP_
#define HELIX_SENSING_CPP__MESSAGE_CLOCK_HPP_

#include <algorithm>
#include <deque>

namespace helix_sensing_cpp
{

class MessageClock
{
public:
  static constexpr double kPauseSec = 0.25;         // longer without a call: a pause
  static constexpr double kPauseMemorySec = 10.0;   // redelivery can take seconds

  /// Call at least every 0.1 s and before handling a message. Returns the
  /// length of a pause that just ended, or 0. ``now`` is monotonic seconds.
  double alive(double now)
  {
    double pause = 0.0;
    if (alive_at_ > 0.0 && now - alive_at_ > kPauseSec) {
      pause = now - alive_at_;
      pauses_.push_back({alive_at_, now});
    }
    alive_at_ = now;
    while (!pauses_.empty() && now - pauses_.front().end > kPauseMemorySec) {
      pauses_.pop_front();
    }
    return pause;
  }

  /// Monotonic time at which a message was sent. ``offset`` is the wall clock
  /// now minus the middleware's source timestamp, perhaps from another
  /// computer: the offset before the pause removes a constant difference, and
  /// the result stays within the pause. ``stamped`` is false if unknown.
  double sent_at(double now, double offset, bool stamped)
  {
    if (!stamped) {
      return now;
    }
    if (pauses_.empty()) {
      offset_ = offset;
      return now;
    }
    return std::max(pauses_.front().begin, now - std::max(0.0, offset - offset_));
  }

private:
  double alive_at_ = 0.0;
  // Recent pauses, oldest first. All count, not only the last: messages from
  // before a long one can still arrive after a short one.
  struct Pause
  {
    double begin;
    double end;
  };
  std::deque<Pause> pauses_;
  double offset_ = 0.0;
};

}  // namespace helix_sensing_cpp

#endif  // HELIX_SENSING_CPP__MESSAGE_CLOCK_HPP_
