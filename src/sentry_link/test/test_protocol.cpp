#include "protocol.hpp"

#include <gtest/gtest.h>

#include <vector>

using namespace sentry_link;
using Bytes = std::vector<uint8_t>;

namespace
{
template<typename Message>
Message decoded(const Bytes& bytes)
{
  return std::get<Message>(decode(bytes.data(), bytes.size()).value());
}
}  // namespace

// The golden bytes of nav.rs's own test, but for its flags, whose bit 2 this firmware ignores.
TEST(LinkProtocol, ChassisVelocityMatchesTheFirmwaresGoldenBytes)
{
  ChassisVelocity m;
  m.sequence = 0x1234;
  m.flags = ChassisVelocity::kRequestEnable | ChassisVelocity::kReferenceTimeValid;
  m.vx_mps = 1.25F;
  m.vy_mps = -0.5F;
  m.wz_radps = 2.0F;
  m.reference_time_us = 0x0102030405060708ULL;
  EXPECT_EQ(encode(m), (Bytes{0xa0, 0x34, 0x12, 0x03, 0x00, 0x00, 0x00, 0xa0, 0x3f, 0x00, 0x00, 0x00, 0xbf,
                              0x00, 0x00, 0x00, 0x40, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01}));
  m.rotation_mode = RotationMode::kFollowGimbal;
  EXPECT_EQ(encode(m)[4], 2);
}

// Also nav.rs's golden bytes.
TEST(LinkProtocol, NavAckReadsTheFirmwaresGoldenBytes)
{
  const auto ack = decoded<NavAck>({0x20, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0xef, 0xbe, 5, 2, 1, 0, 0, 2, 0});
  EXPECT_EQ(ack.board_time_us, 0x0102030405060708ULL);
  EXPECT_EQ(ack.last_sequence, 0xBEEF);
  EXPECT_EQ(ack.result, 5);
  EXPECT_EQ(ack.chassis_owner, 2);
  EXPECT_EQ(ack.protocol_version, kNavProtocolVersion);
  EXPECT_EQ(ack.rotation_mode, 2);
}

// The golden bytes in vision-2027's docs/protocol.md.
TEST(LinkProtocol, SyncAndGimbalMatchVisionsGoldenBytes)
{
  EXPECT_EQ(encode(SyncRequest{0x2A}), (Bytes{0x80, 0x2a}));

  const auto sync = decoded<SyncResponse>({0x01, 0x42, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x18, 0x17, 0x16,
                                           0x15, 0x14, 0x13, 0x12, 0x11});
  EXPECT_EQ(sync.id, 0x42);
  EXPECT_EQ(sync.received_time_us, 0x0102030405060708ULL);
  EXPECT_EQ(sync.sent_time_us, 0x1112131415161718ULL);

  const auto gimbal = decoded<Gimbal>({0x11, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                                       0x3f, 0x00, 0x00, 0x00, 0xbf, 0x00, 0x00, 0x40, 0x40, 0x00, 0x00, 0x80,
                                       0x3e, 0x00, 0x00, 0xc0, 0x3f, 0x00, 0x00, 0x80, 0xbe, 0x04});
  EXPECT_EQ(gimbal.sample_time_us, 5U);
  EXPECT_FLOAT_EQ(gimbal.yaw_rad, 0.5F);
  EXPECT_FLOAT_EQ(gimbal.yaw_rate_radps, 3.0F);
}

TEST(LinkProtocol, ImuAndChassisOdometryReadTheirFieldsInOrder)
{
  Bytes bytes{0x10, 9, 0, 0, 0, 0, 0, 0, 0};
  // 1, 2, 4, 8 ... as little-endian floats: each doubling adds 0x80 to the exponent's low byte.
  for (int i = 0; i < 10; ++i) {
    const uint32_t bits = 0x3f800000U + static_cast<uint32_t>(i) * 0x00800000U;
    for (int shift = 0; shift < 32; shift += 8) bytes.push_back(static_cast<uint8_t>(bits >> shift));
  }
  const auto imu = decoded<Imu>(bytes);
  EXPECT_EQ(imu.sample_time_us, 9U);
  EXPECT_FLOAT_EQ(imu.quaternion_wxyz[0], 1.0F);
  EXPECT_FLOAT_EQ(imu.quaternion_wxyz[3], 8.0F);
  EXPECT_FLOAT_EQ(imu.gyro_radps[0], 16.0F);
  EXPECT_FLOAT_EQ(imu.accel_mps2[0], 128.0F);
  EXPECT_FLOAT_EQ(imu.accel_mps2[2], 512.0F);

  // odometry_packet(5000, 1.0, -0.5, 0.25, true)
  bytes = {0x21, 0x88, 0x13, 0, 0, 0, 0, 0, 0, 0, 0, 0x80, 0x3f, 0, 0, 0, 0xbf, 0, 0, 0x80, 0x3e, 1};
  auto odometry = decoded<ChassisOdometry>(bytes);
  EXPECT_EQ(odometry.sample_time_us, 5000U);
  EXPECT_FLOAT_EQ(odometry.vx_mps, 1.0F);
  EXPECT_FLOAT_EQ(odometry.vy_mps, -0.5F);
  EXPECT_FLOAT_EQ(odometry.wz_radps, 0.25F);
  EXPECT_TRUE(odometry.valid);
  bytes.back() = 0;
  EXPECT_FALSE(decoded<ChassisOdometry>(bytes).valid);
}

TEST(LinkProtocol, OtherKindsAndWrongLengthsAreIgnored)
{
  EXPECT_FALSE(decode(nullptr, 0).has_value());
  const Bytes robot{0x12, 0xd8, 0x59, 0xff, 0x03};
  EXPECT_FALSE(decode(robot.data(), robot.size()).has_value());
  const auto command = encode(ChassisVelocity{});
  EXPECT_FALSE(decode(command.data(), command.size()).has_value());
  Bytes ack(19, 0);
  ack[0] = 0x20;
  EXPECT_TRUE(decode(ack.data(), 18).has_value());
  EXPECT_FALSE(decode(ack.data(), 17).has_value());
  EXPECT_FALSE(decode(ack.data(), 19).has_value());
}

TEST(LinkProtocol, AcceptsLaterMinorReleasesOfMajorFourOnly)
{
  for (const uint16_t release : {0x0400, 0x0401, 0x0403, 0x04FF}) {
    EXPECT_TRUE(releaseCompatible(release, kLinkProtocolVersion)) << release;
  }
  for (const uint16_t release : {0x0000, 0x0300, 0x03FF, 0x0500, 0x1400}) {
    EXPECT_FALSE(releaseCompatible(release, kLinkProtocolVersion)) << release;
  }
  EXPECT_FALSE(releaseCompatible(0x0400, 0x0401));
}
