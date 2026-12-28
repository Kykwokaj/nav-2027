#pragma once
// Offset between the PC's steady clock and the chassis board's clock, from SyncRequest/SyncResponse.
//
// The PC records T1 when it sends a request and T4 when the reply arrives; the board reports T2 and T3.
// The offset (board minus PC) is ((T2 - T1) + (T3 - T4)) / 2. An exchange whose round trip, less the
// board's own processing, is outside 0-5 ms is too skewed by USB scheduling and is not used.

#include <cstdint>
#include <optional>

namespace sentry_link
{
class ClockSync
{
public:
  static constexpr int64_t kMaxRoundTripUs = 5000;
  // An estimate older than this is not trusted: the clocks drift and the board may have rebooted.
  static constexpr int64_t kTimeoutUs = 1000000;

  struct Exchange
  {
    int64_t round_trip_us{};
    std::optional<int64_t> offset_us;  // empty when the round trip was rejected
  };

  void requestSent(uint8_t id, int64_t sent_us);
  // Applies the reply to the pending request. Empty when it does not answer that request.
  std::optional<Exchange> response(uint8_t id, uint64_t received_us, uint64_t sent_us, int64_t now_us);
  // A PC time on the board clock, while the estimate is fresh.
  std::optional<uint64_t> boardTimeUs(int64_t host_us, int64_t now_us) const;
  // A board time on the PC clock, while the estimate is fresh. Never later than now: USB path
  // asymmetry can place a sample slightly in the future, and it must not then look zero seconds old.
  std::optional<int64_t> hostTimeUs(uint64_t board_us, int64_t now_us) const;
  bool fresh(int64_t now_us) const;
  void reset();

private:
  std::optional<uint8_t> pending_id_;
  int64_t pending_sent_us_{};
  std::optional<int64_t> offset_us_;
  int64_t updated_us_{};
};
}  // namespace sentry_link
