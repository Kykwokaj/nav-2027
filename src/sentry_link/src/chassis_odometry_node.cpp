// Republishes TriLIO's odometry at the chassis centre, and odom -> base_link. The conversion and its
// frames are described in chassis_odometry.hpp.

#include "chassis_odometry.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace sentry_link
{
// Below TriLIO's LOST_VARIANCE (1e6), far above any variance of a usable pose.
constexpr double kLostVariance = 1e5;

class ChassisOdometryNode final : public rclcpp::Node
{
public:
  ChassisOdometryNode() : Node("chassis_odometry"), tf_(*this)
  {
    extrinsics_.yaw_axis_in_chassis = vector3("yaw_axis_in_chassis", {0.0, 0.0, 0.0});
    extrinsics_.imu_in_gimbal = vector3("imu_in_gimbal", {0.0, 0.0, 0.0});
    const auto rpy = vector3("imu_rpy_in_gimbal", {M_PI, 0.0, 0.0});
    extrinsics_.imu_rotation_in_gimbal = (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
                                          Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
                                          Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX())).toRotationMatrix();
    max_joint_age_ns_ = static_cast<int64_t>(declare_parameter<double>("max_joint_age", 0.02) * 1e9);
    if (max_joint_age_ns_ <= 0) throw std::invalid_argument("max_joint_age must be positive");

    output_ = create_publisher<nav_msgs::msg::Odometry>("/chassis/odometry", rclcpp::QoS(20).reliable());
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/gimbal/joint_states", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr m) { onJoint(*m); });
    odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/trilio/odometry", rclcpp::QoS(20).reliable(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { onOdometry(*m); });
  }

private:
  Eigen::Vector3d vector3(const char* name, std::vector<double> fallback)
  {
    const auto values = declare_parameter<std::vector<double>>(name, fallback);
    if (values.size() != 3) throw std::invalid_argument(std::string(name) + " needs three values");
    return {values[0], values[1], values[2]};
  }

  void onJoint(const sensor_msgs::msg::JointState& message)
  {
    const auto it = std::find(message.name.begin(), message.name.end(), "gimbal_yaw");
    const auto index = static_cast<std::size_t>(it - message.name.begin());
    if (index >= message.position.size() || index >= message.velocity.size()) return;
    history_.add({rclcpp::Time(message.header.stamp).nanoseconds(), message.position[index], message.velocity[index]});
  }

  void onOdometry(const nav_msgs::msg::Odometry& message)
  {
    // While it is lost, TriLIO keeps publishing, with a variance of 1e6. Silence tells the planner to stop.
    if (message.pose.covariance[0] >= kLostVariance) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TriLIO is lost; not publishing chassis odometry");
      return;
    }
    const auto yaw = history_.at(rclcpp::Time(message.header.stamp).nanoseconds(), max_joint_age_ns_);
    if (!yaw) {
      // Without the gimbal angle the chassis pose is unknown; publishing the IMU pose instead would
      // put the robot where it is not.
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "no gimbal_yaw within %.0f ms of the odometry stamp; not publishing chassis odometry",
                           static_cast<double>(max_joint_age_ns_) * 1e-6);
      return;
    }
    const auto& p = message.pose.pose.position;
    const auto& q = message.pose.pose.orientation;
    const auto& v = message.twist.twist.linear;
    const auto& w = message.twist.twist.angular;
    BodyOdometry imu;
    imu.position = {p.x, p.y, p.z};
    imu.orientation = Eigen::Quaterniond(q.w, q.x, q.y, q.z);
    imu.linear = {v.x, v.y, v.z};
    imu.angular = {w.x, w.y, w.z};
    const auto base = baseFromImu(imu, yaw->yaw_rad, yaw->yaw_rate_radps, extrinsics_);

    geometry_msgs::msg::TransformStamped transform;
    transform.header = message.header;
    transform.child_frame_id = "base_link";
    transform.transform.translation.x = base.position.x();
    transform.transform.translation.y = base.position.y();
    transform.transform.translation.z = base.position.z();
    transform.transform.rotation.w = base.orientation.w();
    transform.transform.rotation.x = base.orientation.x();
    transform.transform.rotation.y = base.orientation.y();
    transform.transform.rotation.z = base.orientation.z();

    // The covariances stay zero, which means unknown: TriLIO's are for the IMU's own frame.
    nav_msgs::msg::Odometry out;
    out.header = message.header;
    out.child_frame_id = transform.child_frame_id;
    out.pose.pose.position.x = base.position.x();
    out.pose.pose.position.y = base.position.y();
    out.pose.pose.position.z = base.position.z();
    out.pose.pose.orientation = transform.transform.rotation;
    out.twist.twist.linear.x = base.linear.x();
    out.twist.twist.linear.y = base.linear.y();
    out.twist.twist.linear.z = base.linear.z();
    out.twist.twist.angular.x = base.angular.x();
    out.twist.twist.angular.y = base.angular.y();
    out.twist.twist.angular.z = base.angular.z();
    // TF first, so a consumer of the odometry finds the transform at its stamp.
    tf_.sendTransform(transform);
    output_->publish(out);
  }

  int64_t max_joint_age_ns_{};
  Extrinsics extrinsics_;
  YawHistory history_;
  tf2_ros::TransformBroadcaster tf_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr output_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
};
}  // namespace sentry_link

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentry_link::ChassisOdometryNode>());
  rclcpp::shutdown();
  return 0;
}
