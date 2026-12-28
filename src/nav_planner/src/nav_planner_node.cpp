#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2/exceptions.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "nav_planner/live_map.hpp"
#include "nav_planner/navigator.hpp"

namespace nav_planner {
namespace {

constexpr char kMapFrame[] = "map";
constexpr char kOdomFrame[] = "odom";
constexpr auto kCostmapPeriod = std::chrono::milliseconds(500);
constexpr int kRepeatWarning = 5000;  // ms

double yawOf(const Eigen::Matrix3d& rotation) { return std::atan2(rotation(1, 0), rotation(0, 0)); }

Eigen::Isometry2d flat(const Eigen::Isometry3d& pose) {
  Eigen::Isometry2d result = Eigen::Isometry2d::Identity();
  result.translate(Eigen::Vector2d(pose.translation().head<2>()));
  result.rotate(yawOf(pose.linear()));
  return result;
}

}  // namespace

class NavPlannerNode : public rclcpp::Node {
 public:
  NavPlannerNode()
      : Node("nav_planner"),
        params_(navigatorParams()),
        navigator_(params_),
        live_map_(liveMapParams()),
        tf_buffer_(get_clock()),
        tf_listener_(tf_buffer_) {
    input_timeout_ = parameter("input_timeout");
    const double rate = parameter("control_rate");
    if (!(input_timeout_ > 0.0 && rate > 0.0)) {
      throw std::invalid_argument("input_timeout and control_rate must be positive");
    }

    const auto latched = rclcpp::QoS(1).transient_local();
    command_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 1);
    arrived_pub_ = create_publisher<std_msgs::msg::Bool>("/nav/arrived", latched);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/nav/path", 1);
    costmap_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/nav/costmap", 1);

    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", latched, [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) { onMap(*m); });
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/goal_pose", 1, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) { onGoal(*m); });
    odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/chassis/odometry", rclcpp::SensorDataQoS().keep_last(1),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { odometry_ = std::move(m); });
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/trilio/cloud_registered", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { onCloud(*m); });

    parameters_callback_ = add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& changed) { return onParameters(changed); });

    publishArrived(false);
    control_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate),
                                          [this, period = 1.0 / rate] {
                                            const auto start = std::chrono::steady_clock::now();
                                            control();
                                            const std::chrono::duration<double> took = std::chrono::steady_clock::now() - start;
                                            if (took.count() > period) {
                                              RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kRepeatWarning,
                                                                   "a control step took %.0f ms, longer than its period",
                                                                   1e3 * took.count());
                                            }
                                          });
    costmap_timer_ = create_wall_timer(kCostmapPeriod, [this] { publishCostmap(); });
  }

 private:
  // config/nav_planner.yaml is the only place with values, so a missing one is an error.
  double parameter(const std::string& name) {
    if (!has_parameter(name)) declare_parameter(name, rclcpp::PARAMETER_DOUBLE);
    return get_parameter(name).as_double();
  }

  /// Apply a change at the next control step, or refuse it with the reason.
  rcl_interfaces::msg::SetParametersResult onParameters(const std::vector<rclcpp::Parameter>& changed) {
    rcl_interfaces::msg::SetParametersResult result;
    try {
      Params p = params_;
      double input_timeout = input_timeout_;
      const std::map<std::string, double*> live = {
          {"robot_radius", &p.robot_radius}, {"safety_margin", &p.safety_margin},
          {"max_speed", &p.max_speed}, {"max_acceleration", &p.max_acceleration},
          {"braking_deceleration", &p.braking_deceleration}, {"latency", &p.latency},
          {"lookahead", &p.lookahead}, {"slow_down_distance", &p.slow_down_distance}, {"arrival_tolerance", &p.arrival_tolerance},
          {"velocity_kp", &p.velocity.p}, {"velocity_ki", &p.velocity.i}, {"velocity_kd", &p.velocity.d},
          {"input_timeout", &input_timeout}};
      for (const auto& parameter : changed) {
        const std::string& name = parameter.get_name();
        if (const auto it = live.find(name); it != live.end()) {
          if (!std::isfinite(parameter.as_double())) throw std::invalid_argument(name + " must be finite");
          *it->second = parameter.as_double();
        } else if (name == "control_rate" || name.rfind("rog_map.", 0) == 0) {
          throw std::invalid_argument(name + " needs a restart: change it in nav_planner.yaml");
        }
      }
      if (!(input_timeout > 0.0)) throw std::invalid_argument("input_timeout must be positive");
      navigator_.setParams(p);
      live_map_.setRobotRadius(p.robot_radius);
      params_ = p;
      input_timeout_ = input_timeout;
      result.successful = true;
    } catch (const std::invalid_argument& e) {
      result.successful = false;
      result.reason = e.what();
    }
    return result;
  }

  Params navigatorParams() {
    Params p;
    p.robot_radius = parameter("robot_radius");
    p.safety_margin = parameter("safety_margin");
    p.max_speed = parameter("max_speed");
    p.max_acceleration = parameter("max_acceleration");
    p.braking_deceleration = parameter("braking_deceleration");
    p.latency = parameter("latency");
    p.lookahead = parameter("lookahead");
    p.slow_down_distance = parameter("slow_down_distance");
    p.arrival_tolerance = parameter("arrival_tolerance");
    p.velocity = {parameter("velocity_kp"), parameter("velocity_ki"), parameter("velocity_kd")};
    return p;
  }

  LiveMap::Params liveMapParams() {
    LiveMap::Params p;
    p.lidar_height = parameter("rog_map.lidar_height");
    p.min_obstacle_height = parameter("rog_map.min_obstacle_height");
    p.max_obstacle_height = parameter("rog_map.max_obstacle_height");
    p.max_ramp_deg = parameter("rog_map.max_ramp_deg");
    p.forget_after = parameter("rog_map.forget_after");
    p.robot_radius = parameter("robot_radius");
    return p;
  }

  /// Fresh means stamped within the timeout. A stamp in the future is a clock fault, not fresh.
  bool fresh(const rclcpp::Time& stamp) {
    return std::abs((now() - stamp).seconds()) <= input_timeout_;
  }

  void onMap(const nav_msgs::msg::OccupancyGrid& m) {
    const auto& q = m.info.origin.orientation;
    if (std::abs(q.x) + std::abs(q.y) + std::abs(q.z) > 1e-6) {
      RCLCPP_ERROR(get_logger(), "ignoring /map: its origin is rotated");
      return;
    }
    try {
      navigator_.setMap({static_cast<int>(m.info.width), static_cast<int>(m.info.height), m.info.resolution,
                         {m.info.origin.position.x, m.info.origin.position.y}},
                        m.data);
      RCLCPP_INFO(get_logger(), "map: %u x %u cells of %.3f m", m.info.width, m.info.height, m.info.resolution);
    } catch (const std::invalid_argument& e) {
      RCLCPP_ERROR(get_logger(), "ignoring /map: %s", e.what());
    }
  }

  void onGoal(const geometry_msgs::msg::PoseStamped& m) {
    Eigen::Vector3d goal;
    tf2::fromMsg(m.pose.position, goal);
    if (m.header.frame_id != kMapFrame) {
      try {
        goal = tf2::transformToEigen(tf_buffer_.lookupTransform(kMapFrame, m.header.frame_id, tf2::TimePointZero)) * goal;
      } catch (const tf2::TransformException& e) {
        RCLCPP_ERROR(get_logger(), "ignoring /goal_pose: %s", e.what());
        return;
      }
    }
    if (!goal.allFinite()) {
      RCLCPP_ERROR(get_logger(), "ignoring /goal_pose: it is not a finite position");
      return;
    }
    RCLCPP_INFO(get_logger(), "goal: (%.2f, %.2f)", goal.x(), goal.y());
    navigator_.setGoal(goal.head<2>());
    publishArrived(false);
  }

  /// Keep the points for the next control step, which maps all of them at once.
  void onCloud(const sensor_msgs::msg::PointCloud2& m) {
    if (m.header.frame_id != kOdomFrame) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), kRepeatWarning,
                            "ignoring /trilio/cloud_registered: its frame is '%s', not odom", m.header.frame_id.c_str());
      return;
    }
    if (!fresh(m.header.stamp)) return;
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(m, "x"), y(m, "y"), z(m, "z");
      for (; x != x.end(); ++x, ++y, ++z) {
        pcl::PointXYZI p;
        p.x = *x;
        p.y = *y;
        p.z = *z;
        points_.push_back(p);
      }
    } catch (const std::runtime_error& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), kRepeatWarning, "ignoring /trilio/cloud_registered: %s", e.what());
      return;
    }
    points_stamp_ = m.header.stamp;
  }

  void control() {
    const auto odometry = odometry_;
    if (!odometry || !fresh(odometry->header.stamp)) {
      points_.clear();  // useless without the height of the ground
      return stop("stopped: /chassis/odometry is missing or old");
    }
    Eigen::Isometry3d odom_from_base;
    tf2::fromMsg(odometry->pose.pose, odom_from_base);
    const auto& twist = odometry->twist.twist.linear;
    if (!odom_from_base.matrix().allFinite() || !std::isfinite(twist.x) || !std::isfinite(twist.y)) {
      return stop("stopped: /chassis/odometry is not finite");
    }

    if (!points_.empty()) {
      if (live_map_.update(points_, odom_from_base.translation())) cloud_stamp_ = points_stamp_;
      points_.clear();
    }
    if (!cloud_stamp_ || !fresh(*cloud_stamp_)) {
      return stop("stopped: /trilio/cloud_registered is missing, empty or old");
    }

    Eigen::Isometry2d map_from_odom;
    try {
      map_from_odom = flat(tf2::transformToEigen(tf_buffer_.lookupTransform(kMapFrame, kOdomFrame, tf2::TimePointZero)));
    } catch (const tf2::TransformException&) {
      return stop("stopped: no transform from map to odom");
    }
    const Eigen::Isometry2d map_from_base = map_from_odom * flat(odom_from_base);

    navigator_.setLive(live_map_.field(), map_from_odom.inverse());
    const rclcpp::Time stamp = odometry->header.stamp;
    const auto step = navigator_.step(map_from_base.translation(),
                                      map_from_base.linear() * Eigen::Vector2d(twist.x, twist.y), stamp.seconds());
    report(describe(step.status), step.status == Status::kDriving || step.status == Status::kArrived ||
                                      step.status == Status::kIdle);
    publishArrived(step.status == Status::kArrived);
    publishCommand(stamp, map_from_base.linear().transpose() * step.velocity);
    publishPath(step.path);
  }

  void stop(const char* reason) {
    navigator_.stop();
    report(reason, false);
    publishArrived(false);  // without its inputs the planner cannot tell. It says so again once they return
    publishCommand(now(), Eigen::Vector2d::Zero());
    publishPath({});
  }

  /// Log a state once, and a bad one again every few seconds.
  void report(const char* state, bool good) {
    const bool changed = state != state_;
    state_ = state;
    if (good && changed) RCLCPP_INFO(get_logger(), "%s", state);
    if (good) return;
    const auto time = std::chrono::steady_clock::now();
    if (changed || time - reported_ > std::chrono::milliseconds(kRepeatWarning)) {
      RCLCPP_WARN(get_logger(), "%s", state);
      reported_ = time;
    }
  }

  void publishCommand(const rclcpp::Time& stamp, const Eigen::Vector2d& velocity) {
    geometry_msgs::msg::TwistStamped m;
    m.header.stamp = stamp;
    m.header.frame_id = "base_link";
    m.twist.linear.x = velocity.x();
    m.twist.linear.y = velocity.y();
    command_pub_->publish(m);
  }

  void publishArrived(bool arrived) {
    if (arrived_ == arrived) return;
    arrived_ = arrived;
    std_msgs::msg::Bool m;
    m.data = arrived;
    arrived_pub_->publish(m);
  }

  void publishPath(const std::vector<Eigen::Vector2d>& path) {
    nav_msgs::msg::Path m;
    m.header.stamp = now();
    m.header.frame_id = kMapFrame;
    for (const auto& p : path) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = m.header;
      pose.pose.position.x = p.x();
      pose.pose.position.y = p.y();
      m.poses.push_back(pose);
    }
    path_pub_->publish(m);
  }

  void publishCostmap() {
    if (!navigator_.hasMap() || costmap_pub_->get_subscription_count() == 0) return;
    const GridInfo& info = navigator_.info();
    nav_msgs::msg::OccupancyGrid m;
    m.header.stamp = now();
    m.header.frame_id = kMapFrame;
    m.info.width = info.width;
    m.info.height = info.height;
    m.info.resolution = static_cast<float>(info.resolution);
    m.info.origin.position.x = info.origin.x();
    m.info.origin.position.y = info.origin.y();
    m.data = navigator_.costmap();
    costmap_pub_->publish(m);
  }

  Params params_;
  Navigator navigator_;
  LiveMap live_map_;
  double input_timeout_ = 0.0;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  nav_msgs::msg::Odometry::ConstSharedPtr odometry_;
  rog_map::PointCloud points_;             // since the last control step
  rclcpp::Time points_stamp_;
  std::optional<rclcpp::Time> cloud_stamp_;  // of the last cloud that is in the live map
  std::optional<bool> arrived_;
  const char* state_ = nullptr;
  std::chrono::steady_clock::time_point reported_;

  OnSetParametersCallbackHandle::SharedPtr parameters_callback_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr command_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr arrived_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr costmap_timer_;
};

}  // namespace nav_planner

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<nav_planner::NavPlannerNode>());
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("nav_planner"), "%s", e.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
