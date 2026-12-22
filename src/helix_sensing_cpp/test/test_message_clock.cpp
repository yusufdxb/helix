// Copyright 2026 Yusuf Guenena
//
// Use of this source code is governed by an MIT-style license.
//
// The same cases as in helix_core/test/test_timebase.py.

#include "gtest/gtest.h"

#include "helix_sensing_cpp/message_clock.hpp"

using helix_sensing_cpp::MessageClock;

namespace
{
// Frozen from 100 s to 107 s; the wall clock reads ``offset`` more than the
// publisher's clock before the freeze.
MessageClock frozen(double offset)
{
  MessageClock clock;
  clock.alive(100.0);
  clock.sent_at(100.0, offset, true);
  EXPECT_DOUBLE_EQ(clock.alive(107.0), 7.0);
  return clock;
}
}  // namespace

TEST(MessageClock, WithoutAPauseAMessageIsAsOldAsItsCallback)
{
  MessageClock clock;
  clock.alive(100.0);
  EXPECT_DOUBLE_EQ(clock.sent_at(100.1, 1000.0, true), 100.1);
  EXPECT_DOUBLE_EQ(clock.alive(100.2), 0.0);
}

TEST(MessageClock, RecoversSendTimesDuringAPause)
{
  auto clock = frozen(0.0);
  EXPECT_DOUBLE_EQ(clock.sent_at(107.0, 5.0, true), 102.0);
  EXPECT_DOUBLE_EQ(clock.sent_at(107.0, 0.0, true), 107.0);
  EXPECT_DOUBLE_EQ(clock.sent_at(107.0, 0.0, false), 107.0);
}

TEST(MessageClock, RemovesAnotherComputersOffset)
{
  auto clock = frozen(900.0);
  EXPECT_DOUBLE_EQ(clock.sent_at(107.0, 905.0, true), 102.0);
}

TEST(MessageClock, AWallClockStepStaysWithinThePause)
{
  for (double step : {-3600.0, 3600.0}) {
    auto clock = frozen(0.0);
    const double sent = clock.sent_at(107.0, 5.0 + step, true);
    EXPECT_GE(sent, 100.0);
    EXPECT_LE(sent, 107.0);
  }
}

TEST(MessageClock, ASecondPauseDoesNotHideTheFirst)
{
  auto clock = frozen(0.0);
  EXPECT_DOUBLE_EQ(clock.alive(107.5), 0.5);
  EXPECT_DOUBLE_EQ(clock.sent_at(107.5, 5.5, true), 102.0);
}

TEST(MessageClock, ForgetsThePause)
{
  auto clock = frozen(0.0);
  for (double now = 107.1; now < 118.0; now += 0.1) {
    clock.alive(now);
  }
  EXPECT_DOUBLE_EQ(clock.sent_at(118.0, 5.0, true), 118.0);
}
