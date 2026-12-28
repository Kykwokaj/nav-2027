// Bridges navigation to the chassis board over its USB vendor interface, or UDP to the fake board.
//
// The link also carries the gimbal yaw that chassis_odometry needs, so this node always runs.
// Velocity is the only thing that can move the chassis: without allow_motion_output the node never
// sends ChassisVelocity.
//
// One I/O thread owns the link: libusb only makes progress while someone handles its events, and
// keeping every read and write on that thread means the link needs no locking. The ROS callback only
// touches the command under `mutex_`; publishers are safe to call from the I/O thread.

#include "clock_sync.hpp"
#include "link.hpp"
#include "protocol.hpp"

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sentry_link_msgs/msg/link_status.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

namespace sentry_link
{
namespace
{
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

int64_t steadyUs(Clock::time_point time)
{
  return std::chrono::duration_cast<std::chrono::microseconds>(time.time_since_epoch()).count();
}

// The board sends nothing unless a packet reached it in the last 200 ms. The sync requests also keep
// that alive.
constexpr auto kSyncPeriod = 40ms;
// The board drops a command 100 ms after its frame arrived.
constexpr auto kCommandPeriod = 20ms;
// The board counts as gone when nothing arrives for this long, even though USB is still open.
constexpr auto kSilenceTimeout = 500ms;
// Longer for the first packet after opening; a link that never delivers one is reopened too.
constexpr auto kFirstPacketTimeout = 1s;
constexpr auto kReopenInterval = 1s;
constexpr auto kStatusPeriod = 100ms;
// Gimbal arrives at 1 kHz; chassis_odometry interpolates, so 200 Hz is enough.
constexpr uint64_t kJointStatePeriodUs = 4500;
}  // namespace

class SentryLinkNode final : public rclcpp::Node
{
public:
  SentryLinkNode() : Node("sentry_link")
  {
    allow_motion_output_ = declare_parameter<bool>("allow_motion_output", false);
    cmd_vel_timeout_ = std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(declare_parameter<double>("cmd_vel_timeout", 0.2)));
    const auto rotation_mode = declare_parameter<int>("rotation_mode", 0);
    if (rotation_mode < 0 || rotation_mode > 2) throw std::invalid_argument("rotation_mode must be 0, 1 or 2");
    rotation_mode_ = static_cast<RotationMode>(rotation_mode);
    fake_board_port_ = static_cast<uint16_t>(declare_parameter<int>("fake_board_port", 0));

    const auto reliable = rclcpp::QoS(10).reliable();
    status_pub_ = create_publisher<sentry_link_msgs::msg::LinkStatus>("/chassis/link_status", reliable);
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/gimbal/joint_states", rclcpp::SensorDataQoS());
    wheel_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/chassis/wheel_velocity", rclcpp::SensorDataQoS());
    // Reliable, as TriLIO asks of its IMU topic.
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/gimbal/imu", rclcpp::QoS(200).reliable());
    cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel", reliable, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr message) {
        const std::lock_guard<std::mutex> lock(mutex_);
        command_ = *message;
        command_time_ = Clock::now();
      });

    io_thread_ = std::thread([this] { run(); });
  }

  ~SentryLinkNode() override
  {
    stopping_ = true;
    if (io_thread_.joinable()) io_thread_.join();
  }

private:
  std::unique_ptr<Link> open() const
  {
    if (fake_board_port_ != 0) return std::make_unique<UdpLink>(fake_board_port_);
    return std::make_unique<UsbLink>(kVendorId, kProductId, kLinkProtocolVersion);
  }

  void run()
  {
    std::unique_ptr<Link> link;
    auto next_open = Clock::now();
    while (!stopping_ && rclcpp::ok()) {
      if (!link) {
        if (Clock::now() < next_open) {
          std::this_thread::sleep_for(10ms);
          publishStatusIfDue();
          continue;
        }
        next_open = Clock::now() + kReopenInterval;
        try {
          link = open();
          resetSession();
          RCLCPP_INFO(get_logger(), "chassis board link open%s; motion output is %s",
                      fake_board_port_ != 0 ? " to the FAKE board" : "", allow_motion_output_ ? "ON" : "off");
        } catch (const std::exception& error) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "chassis board link: %s", error.what());
          continue;
        }
      }
      try {
        serve(*link);
      } catch (const std::exception& error) {
        RCLCPP_ERROR(get_logger(), "chassis board link lost: %s", error.what());
        link.reset();
        resetSession();
        publishStatus();
      }
    }
    if (link && allow_motion_output_) {
      // Stop now rather than hold the last command until it expires.
      try {
        ChassisVelocity stop;
        stop.sequence = ++sequence_;
        link->send(encode(stop));
        link->drain(100ms);
      } catch (const std::exception&) {
      }
    }
  }

  void resetSession()
  {
    clock_.reset();
    last_packet_.reset();
    last_board_time_us_.reset();
    last_joint_us_.reset();
    ack_.reset();
    opened_at_ = next_sync_ = next_command_ = Clock::now();
  }

  // One pass: send what is due, then wait for one packet until the next thing is due.
  void serve(Link& link)
  {
    const auto now = Clock::now();
    if (now >= next_sync_) {
      next_sync_ = now + kSyncPeriod;
      ++sync_id_;
      clock_.requestSent(sync_id_, steadyUs(Clock::now()));
      link.send(encode(SyncRequest{sync_id_}));
    }
    if (allow_motion_output_ && now >= next_command_) {
      next_command_ += kCommandPeriod;
      if (next_command_ < now) next_command_ = now + kCommandPeriod;
      link.send(encode(command(now)));
    }
    publishStatusIfDue();

    const auto next_send = allow_motion_output_ ? std::min(next_sync_, next_command_) : next_sync_;
    const auto wait = std::chrono::duration_cast<std::chrono::milliseconds>(next_send - Clock::now());
    std::array<uint8_t, kMaxPacketBytes> packet{};
    const auto size = link.receive(std::max(wait, 0ms), packet.data(), packet.size());
    if (!size) {
      if (!last_packet_) {
        if (Clock::now() - opened_at_ > kFirstPacketTimeout) throw LinkError("no packet within 1 s of opening");
      } else if (Clock::now() - *last_packet_ > kSilenceTimeout) {
        throw LinkError("board silent for 0.5 s");
      }
      return;
    }
    const auto message = decode(packet.data(), *size);
    if (!message) return;
    last_packet_ = Clock::now();
    std::visit([this](const auto& m) { handle(m); }, *message);
  }

  // The frame due now. In battle the board spins the chassis when frames stop, so there always is
  // one: zero velocity, not asking for enable and not turning, when there is nothing to follow.
  ChassisVelocity command(Clock::time_point now)
  {
    ChassisVelocity out;
    out.sequence = ++sequence_;
    // 0xA0 carries no version. A board that has not confirmed ours could read the fields wrong.
    if (!ack_ || ack_->protocol_version != kNavProtocolVersion) return out;
    geometry_msgs::msg::TwistStamped twist;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      if (!command_time_ || now - *command_time_ > cmd_vel_timeout_) return out;
      twist = command_;
    }
    const auto& linear = twist.twist.linear;
    const double wz = twist.twist.angular.z;
    // The board discards a frame with a nonfinite velocity, which counts as no frame.
    if (!std::isfinite(linear.x) || !std::isfinite(linear.y) || !std::isfinite(wz)) return out;
    out.flags = ChassisVelocity::kRequestEnable;
    out.rotation_mode = rotation_mode_;
    out.vx_mps = static_cast<float>(linear.x);
    out.vy_mps = static_cast<float>(linear.y);
    out.wz_radps = static_cast<float>(wz);
    if (const auto reference = boardTime(twist.header.stamp, now)) {
      out.flags |= ChassisVelocity::kReferenceTimeValid;
      out.reference_time_us = *reference;
    }
    return out;
  }

  // The pose time the velocity was computed from, on the board clock, so the board can correct for
  // how far the gimbal has turned since. Empty for an unstamped command, a stamp from the future or
  // older than the 1 s of heading the board keeps, or without a fresh clock estimate. The board then
  // uses the heading at reception.
  std::optional<uint64_t> boardTime(const builtin_interfaces::msg::Time& stamp, Clock::time_point now)
  {
    const rclcpp::Time pose_time(stamp, get_clock()->get_clock_type());
    if (pose_time.nanoseconds() == 0) return std::nullopt;
    const auto age_ns = (get_clock()->now() - pose_time).nanoseconds();
    if (age_ns < 0 || age_ns > 1'000'000'000) return std::nullopt;
    const int64_t now_us = steadyUs(now);
    return clock_.boardTimeUs(now_us - age_ns / 1000, now_us);
  }

  // A board time well before the last one means the board rebooted and its clock restarted.
  void noteBoardTime(uint64_t board_us)
  {
    if (last_board_time_us_ && board_us + 1'000'000 < *last_board_time_us_) {
      RCLCPP_WARN(get_logger(), "chassis board clock went back; resynchronizing");
      clock_.reset();
      last_joint_us_.reset();
    }
    last_board_time_us_ = board_us;
  }

  std::optional<rclcpp::Time> rosTime(uint64_t board_us)
  {
    const auto now_us = steadyUs(Clock::now());
    const auto host_us = clock_.hostTimeUs(board_us, now_us);
    if (!host_us) return std::nullopt;
    return get_clock()->now() - rclcpp::Duration(std::chrono::microseconds(now_us - *host_us));
  }

  void handle(const SyncResponse& m)
  {
    noteBoardTime(m.sent_time_us);
    clock_.response(m.id, m.received_time_us, m.sent_time_us, steadyUs(Clock::now()));
  }

  void handle(const Imu& m)
  {
    noteBoardTime(m.sample_time_us);
    const auto stamp = rosTime(m.sample_time_us);
    if (!stamp) return;
    // A new clock estimate can step the stamps back by a fraction of a millisecond. Consumers of an
    // IMU need them to increase.
    if (last_imu_stamp_ && *stamp <= *last_imu_stamp_ && (*last_imu_stamp_ - *stamp).seconds() < 0.1) return;
    last_imu_stamp_ = stamp;
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = *stamp;
    imu.header.frame_id = "gimbal_imu";
    imu.orientation.w = m.quaternion_wxyz[0];
    imu.orientation.x = m.quaternion_wxyz[1];
    imu.orientation.y = m.quaternion_wxyz[2];
    imu.orientation.z = m.quaternion_wxyz[3];
    imu.angular_velocity.x = m.gyro_radps[0];
    imu.angular_velocity.y = m.gyro_radps[1];
    imu.angular_velocity.z = m.gyro_radps[2];
    imu.linear_acceleration.x = m.accel_mps2[0];
    imu.linear_acceleration.y = m.accel_mps2[1];
    imu.linear_acceleration.z = m.accel_mps2[2];
    imu_pub_->publish(imu);
  }

  void handle(const Gimbal& m)
  {
    noteBoardTime(m.sample_time_us);
    if (last_joint_us_ && m.sample_time_us < *last_joint_us_ + kJointStatePeriodUs) return;
    const auto stamp = rosTime(m.sample_time_us);
    if (!stamp) return;  // without a clock estimate the angle cannot be placed in time
    last_joint_us_ = m.sample_time_us;
    sensor_msgs::msg::JointState joint;
    joint.header.stamp = *stamp;
    joint.name = {"gimbal_yaw"};
    joint.position = {m.yaw_rad};
    joint.velocity = {m.yaw_rate_radps};
    joint_pub_->publish(joint);
  }

  void handle(const NavAck& m)
  {
    noteBoardTime(m.board_time_us);
    if (m.protocol_version != kNavProtocolVersion) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "the board speaks navigation protocol %u, this node %u; sending zero velocity",
                            m.protocol_version, kNavProtocolVersion);
    }
    ack_ = m;
    publishStatus();
  }

  void handle(const ChassisOdometry& m)
  {
    noteBoardTime(m.sample_time_us);
    if (!m.valid) return;
    const auto stamp = rosTime(m.sample_time_us);
    if (!stamp) return;
    geometry_msgs::msg::TwistStamped twist;
    twist.header.stamp = *stamp;
    twist.header.frame_id = "chassis";
    twist.twist.linear.x = m.vx_mps;
    twist.twist.linear.y = m.vy_mps;
    twist.twist.angular.z = m.wz_radps;
    wheel_pub_->publish(twist);
  }

  void publishStatusIfDue()
  {
    if (Clock::now() - last_status_ >= kStatusPeriod) publishStatus();
  }

  void publishStatus()
  {
    last_status_ = Clock::now();
    sentry_link_msgs::msg::LinkStatus status;
    status.header.stamp = get_clock()->now();
    status.connected = last_packet_ && last_status_ - *last_packet_ <= kSilenceTimeout;
    status.clock_synced = clock_.fresh(steadyUs(last_status_));
    status.ack_received = ack_.has_value();
    if (ack_) {
      status.result = ack_->result;
      status.chassis_owner = ack_->chassis_owner;
      status.rotation_mode = ack_->rotation_mode;
      status.last_sequence = ack_->last_sequence;
      status.protocol_version = ack_->protocol_version;
    }
    status_pub_->publish(status);
  }

  bool allow_motion_output_{false};
  Clock::duration cmd_vel_timeout_{};
  RotationMode rotation_mode_{RotationMode::kFollowCommand};
  uint16_t fake_board_port_{};

  std::mutex mutex_;
  geometry_msgs::msg::TwistStamped command_;
  std::optional<Clock::time_point> command_time_;

  // Only the I/O thread touches what follows.
  ClockSync clock_;
  uint8_t sync_id_{};
  uint16_t sequence_{};
  Clock::time_point next_sync_{}, next_command_{}, opened_at_{}, last_status_{};
  std::optional<Clock::time_point> last_packet_;
  std::optional<uint64_t> last_board_time_us_, last_joint_us_;
  std::optional<rclcpp::Time> last_imu_stamp_;
  std::optional<NavAck> ack_;

  std::atomic<bool> stopping_{false};
  std::thread io_thread_;
  rclcpp::Publisher<sentry_link_msgs::msg::LinkStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr wheel_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
};
}  // namespace sentry_link

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<sentry_link::SentryLinkNode>();
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
