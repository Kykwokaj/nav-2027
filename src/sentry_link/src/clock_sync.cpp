#include "clock_sync.hpp"

#include <algorithm>

namespace sentry_link
{
void ClockSync::requestSent(uint8_t id, int64_t sent_us)
{
  pending_id_ = id;
  pending_sent_us_ = sent_us;
}

std::optional<ClockSync::Exchange> ClockSync::response(
  uint8_t id, uint64_t received_us, uint64_t sent_us, int64_t now_us)
{
  if (!pending_id_ || id != *pending_id_ || sent_us < received_us) return std::nullopt;
  Exchange exchange;
  exchange.round_trip_us = (now_us - pending_sent_us_) - static_cast<int64_t>(sent_us - received_us);
  if (exchange.round_trip_us < 0 || exchange.round_trip_us > kMaxRoundTripUs) return exchange;
  // Halve the sum rather than each term so an odd total rounds once.
  const int64_t offset = (static_cast<int64_t>(received_us) - pending_sent_us_ +
    static_cast<int64_t>(sent_us) - now_us) / 2;
  offset_us_ = offset;
  updated_us_ = now_us;
  pending_id_.reset();
  exchange.offset_us = offset;
  return exchange;
}

bool ClockSync::fresh(int64_t now_us) const
{
  return offset_us_.has_value() && now_us - updated_us_ <= kTimeoutUs;
}

std::optional<uint64_t> ClockSync::boardTimeUs(int64_t host_us, int64_t now_us) const
{
  if (!fresh(now_us)) return std::nullopt;
  const int64_t board = host_us + *offset_us_;
  if (board < 0) return std::nullopt;
  return static_cast<uint64_t>(board);
}

std::optional<int64_t> ClockSync::hostTimeUs(uint64_t board_us, int64_t now_us) const
{
  if (!fresh(now_us)) return std::nullopt;
  const int64_t host = static_cast<int64_t>(board_us) - *offset_us_;
  if (host > now_us) return std::nullopt;
  return host;
}

void ClockSync::reset()
{
  *this = ClockSync{};
}
}  // namespace sentry_link
