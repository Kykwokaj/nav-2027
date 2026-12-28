#include "protocol.hpp"

#include <cstring>

namespace sentry_link
{
namespace
{
// Bytes are assembled explicitly, so the layout does not depend on the host.
void putLe(std::vector<uint8_t>& out, uint64_t value, int count)
{
  for (int i = 0; i < count; ++i) out.push_back(static_cast<uint8_t>(value >> (8 * i)));
}

void putF32(std::vector<uint8_t>& out, float value)
{
  uint32_t bits{};
  std::memcpy(&bits, &value, sizeof(bits));
  putLe(out, bits, 4);
}

class Reader
{
public:
  explicit Reader(const uint8_t* body) : at_(body) {}
  uint8_t u8() { return *at_++; }
  uint16_t u16() { return static_cast<uint16_t>(le(2)); }
  uint64_t u64() { return le(8); }
  float f32()
  {
    const auto bits = static_cast<uint32_t>(le(4));
    float value{};
    std::memcpy(&value, &bits, sizeof(value));
    return value;
  }

private:
  uint64_t le(int count)
  {
    uint64_t value = 0;
    for (int i = 0; i < count; ++i) value |= static_cast<uint64_t>(at_[i]) << (8 * i);
    at_ += count;
    return value;
  }
  const uint8_t* at_;
};

void read(Reader in, SyncResponse& m)
{
  m.id = in.u8();
  m.received_time_us = in.u64();
  m.sent_time_us = in.u64();
}

void read(Reader in, Imu& m)
{
  m.sample_time_us = in.u64();
  for (auto& v : m.quaternion_wxyz) v = in.f32();
  for (auto& v : m.gyro_radps) v = in.f32();
  for (auto& v : m.accel_mps2) v = in.f32();
}

void read(Reader in, Gimbal& m)
{
  // Each pair is yaw then pitch.
  m.sample_time_us = in.u64();
  m.yaw_rad = in.f32();
  in.f32();
  m.yaw_rate_radps = in.f32();
}

void read(Reader in, NavAck& m)
{
  m.board_time_us = in.u64();
  m.last_sequence = in.u16();
  m.result = in.u8();
  m.chassis_owner = in.u8();
  m.protocol_version = in.u8();
  in.u16();  // status
  m.rotation_mode = in.u8();
}

void read(Reader in, ChassisOdometry& m)
{
  m.sample_time_us = in.u64();
  m.vx_mps = in.f32();
  m.vy_mps = in.f32();
  m.wz_radps = in.f32();
  m.valid = (in.u8() & 1U) != 0;
}

template<typename Message>
std::optional<FromBoard> readAs(const uint8_t* packet, std::size_t size)
{
  if (size != Message::kWireBytes) return std::nullopt;
  Message message;
  read(Reader(packet + 1), message);
  return message;
}
}  // namespace

std::vector<uint8_t> encode(const SyncRequest& m)
{
  return {SyncRequest::kKind, m.id};
}

std::vector<uint8_t> encode(const ChassisVelocity& m)
{
  std::vector<uint8_t> out{ChassisVelocity::kKind};
  putLe(out, m.sequence, 2);
  out.push_back(m.flags);
  out.push_back(static_cast<uint8_t>(m.rotation_mode));
  putF32(out, m.vx_mps);
  putF32(out, m.vy_mps);
  putF32(out, m.wz_radps);
  putLe(out, m.reference_time_us, 8);
  return out;
}

std::optional<FromBoard> decode(const uint8_t* packet, std::size_t size)
{
  if (size == 0) return std::nullopt;
  switch (packet[0]) {
    case SyncResponse::kKind: return readAs<SyncResponse>(packet, size);
    case Imu::kKind: return readAs<Imu>(packet, size);
    case Gimbal::kKind: return readAs<Gimbal>(packet, size);
    case NavAck::kKind: return readAs<NavAck>(packet, size);
    case ChassisOdometry::kKind: return readAs<ChassisOdometry>(packet, size);
    default: return std::nullopt;
  }
}
}  // namespace sentry_link
