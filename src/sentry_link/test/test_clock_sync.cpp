#include "clock_sync.hpp"

#include <gtest/gtest.h>

using sentry_link::ClockSync;

namespace
{
// The board clock runs 1 000 000 us ahead of the PC's. A request leaves at T1 = 10 000, reaches the
// board 400 us later, the board replies after 100 us, and the reply takes 400 us back.
constexpr int64_t kOffset = 1000000;
constexpr int64_t kT1 = 10000;
constexpr uint64_t kT2 = kT1 + 400 + kOffset;
constexpr uint64_t kT3 = kT2 + 100;
constexpr int64_t kT4 = kT1 + 900;
}  // namespace

TEST(ClockSync, ASymmetricExchangeRecoversTheOffset)
{
  ClockSync sync;
  sync.requestSent(3, kT1);
  const auto exchange = sync.response(3, kT2, kT3, kT4);
  ASSERT_TRUE(exchange.has_value());
  EXPECT_EQ(exchange->round_trip_us, 800);
  ASSERT_TRUE(exchange->offset_us.has_value());
  EXPECT_EQ(*exchange->offset_us, kOffset);
  EXPECT_EQ(sync.boardTimeUs(kT4, kT4), static_cast<uint64_t>(kT4 + kOffset));
  EXPECT_EQ(sync.hostTimeUs(kT3, kT4), static_cast<int64_t>(kT3) - kOffset);
}

TEST(ClockSync, OnlyTheReplyToThePendingRequestCounts)
{
  ClockSync sync;
  EXPECT_FALSE(sync.response(3, kT2, kT3, kT4).has_value());
  sync.requestSent(3, kT1);
  EXPECT_FALSE(sync.response(4, kT2, kT3, kT4).has_value());
  EXPECT_FALSE(sync.response(3, kT3, kT2, kT4).has_value());
  EXPECT_FALSE(sync.fresh(kT4));
}

TEST(ClockSync, ASlowRoundTripIsReportedButNotUsed)
{
  ClockSync sync;
  sync.requestSent(1, kT1);
  const auto exchange = sync.response(1, kT2, kT3, kT1 + 6000);
  ASSERT_TRUE(exchange.has_value());
  EXPECT_EQ(exchange->round_trip_us, 5900);
  EXPECT_FALSE(exchange->offset_us.has_value());
  EXPECT_FALSE(sync.boardTimeUs(kT1, kT1 + 6000).has_value());
}

TEST(ClockSync, TheEstimateExpiresAfterOneSecond)
{
  ClockSync sync;
  sync.requestSent(1, kT1);
  ASSERT_TRUE(sync.response(1, kT2, kT3, kT4).has_value());
  EXPECT_TRUE(sync.boardTimeUs(kT4, kT4 + ClockSync::kTimeoutUs).has_value());
  EXPECT_FALSE(sync.boardTimeUs(kT4, kT4 + ClockSync::kTimeoutUs + 1).has_value());
  sync.reset();
  EXPECT_FALSE(sync.fresh(kT4));
}

TEST(ClockSync, ABoardSampleFromThePcFutureIsNotAged)
{
  ClockSync sync;
  sync.requestSent(1, kT1);
  ASSERT_TRUE(sync.response(1, kT2, kT3, kT4).has_value());
  EXPECT_FALSE(sync.hostTimeUs(static_cast<uint64_t>(kT4 + kOffset + 50), kT4).has_value());
}
