#pragma once
// The chassis board's USB messages that navigation uses.
//
// One USB packet is one message: a kind byte, then fixed little-endian fields, with no length or
// checksum because USB delimits and checks each packet. Bit 7 of the kind marks PC to board.
// The layouts are fleet-2027's `shared/vision-link` and `robots/sentry/chassis-board/src/nav.rs`,
// and must match them byte for byte. Times are the board's clock, in microseconds since boot.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

namespace sentry_link
{
constexpr uint16_t kVendorId = 0xC0DE;
constexpr uint16_t kProductId = 0xCAFE;
// The oldest USB device release (bcdDevice) this build understands: major in the high byte, minor
// in the low one. Minor releases only add messages, so later 4.x is accepted.
constexpr uint16_t kLinkProtocolVersion = 0x0400;
constexpr bool releaseCompatible(uint16_t release, uint16_t oldest)
{
  return (release >> 8U) == (oldest >> 8U) && (release & 0xFFU) >= (oldest & 0xFFU);
}
// Full-speed bulk packet size. Every message is shorter, so each transfer ends in a short packet.
constexpr std::size_t kMaxPacketBytes = 64;
// NavAck carries it: a board on another version means something else by the 0xA0 fields.
constexpr uint8_t kNavProtocolVersion = 1;

// PC to board. The board timestamps its arrival as T2.
struct SyncRequest
{
  static constexpr uint8_t kKind = 0x80;
  uint8_t id{};
};

struct SyncResponse
{
  static constexpr uint8_t kKind = 0x01;
  static constexpr std::size_t kWireBytes = 18;
  uint8_t id{};
  uint64_t received_time_us{};  // T2
  uint64_t sent_time_us{};      // T3
};

// Board to PC at 1 kHz, from the BMI088 on the pitch stage. The axes are barrel forward, left, up.
struct Imu
{
  static constexpr uint8_t kKind = 0x10;
  static constexpr std::size_t kWireBytes = 49;
  uint64_t sample_time_us{};
  float quaternion_wxyz[4]{};  // body to the board's gravity-aligned reference
  float gyro_radps[3]{};
  float accel_mps2[3]{};  // specific force, including gravity
};

// Board to PC at 1 kHz. The pitch, torque and controller fields are not read.
struct Gimbal
{
  static constexpr uint8_t kKind = 0x11;
  static constexpr std::size_t kWireBytes = 34;
  uint64_t sample_time_us{};
  // The encoder: the gimbal relative to the chassis front, counterclockwise positive.
  float yaw_rad{};
  float yaw_rate_radps{};
};

enum class RotationMode : uint8_t
{
  kFollowCommand = 0,  // turn at the commanded wz
  kSpin = 1,           // the board spins at its own rate (4.7 rad/s) and ignores wz
  kFollowGimbal = 2,   // the chassis turns to face where the gimbal does
};

// PC to board at 50 Hz. The velocity is in base_link: at the chassis centre, x along the gimbal's
// heading at the reference time. wz is the chassis's own rate, counterclockwise.
struct ChassisVelocity
{
  static constexpr uint8_t kKind = 0xA0;
  // Without this bit the board reads the velocity as zero, but still counts the frame as fresh.
  static constexpr uint8_t kRequestEnable = 1U << 0U;
  static constexpr uint8_t kReferenceTimeValid = 1U << 1U;
  uint16_t sequence{};
  uint8_t flags{};
  RotationMode rotation_mode{RotationMode::kFollowCommand};
  float vx_mps{};
  float vy_mps{};
  float wz_radps{};
  uint64_t reference_time_us{};
};

// Board to PC, once per ChassisVelocity and at 20 Hz without commands. The status and tunnel fields
// at its end are always zero on this firmware and are not read.
struct NavAck
{
  static constexpr uint8_t kKind = 0x20;
  static constexpr std::size_t kWireBytes = 18;
  uint64_t board_time_us{};
  uint16_t last_sequence{};
  uint8_t result{};         // sentry_link_msgs/LinkStatus RESULT_*
  uint8_t chassis_owner{};  // sentry_link_msgs/LinkStatus OWNER_*
  uint8_t protocol_version{};
  uint8_t rotation_mode{};
};

// Board to PC at 200 Hz: the chassis velocity from the wheels, in chassis axes.
struct ChassisOdometry
{
  static constexpr uint8_t kKind = 0x21;
  static constexpr std::size_t kWireBytes = 22;
  uint64_t sample_time_us{};
  float vx_mps{};
  float vy_mps{};
  float wz_radps{};
  bool valid{};
};

using FromBoard = std::variant<SyncResponse, Imu, Gimbal, NavAck, ChassisOdometry>;

std::vector<uint8_t> encode(const SyncRequest& message);
std::vector<uint8_t> encode(const ChassisVelocity& message);

// Empty for a kind navigation does not use, or a length that is not the kind's own.
std::optional<FromBoard> decode(const uint8_t* packet, std::size_t size);
}  // namespace sentry_link
