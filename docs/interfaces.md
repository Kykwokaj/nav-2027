# Interfaces

Packages meet only at the topics and frames below. Change this file first, then the code.

## Robot

- One Livox MID360, mounted upside down.
- The gimbal board's IMU (BMI088, on the pitch stage) arrives over the chassis board's USB.
- The board protocol is fleet-2027 `feat/sentry-tuning` at `ccfc501b`,
  `robots/sentry/chassis-board/src/{nav,vision_transport}.rs`.
- The LiDAR turns with the gimbal's yaw. Whether it also pitches is not confirmed; these packages
  assume it does not.

TriLIO runs on the MID360's own IMU. It is rigid with the LiDAR and shares its clock. The gimbal
board's IMU pitches with the barrel, so it can only drive TriLIO if the LiDAR is on the pitch stage
too. `sentry_link` publishes it either way.

## Frames

```text
map → odom → base_link      chassis centre at ground height, X along the gimbal's heading
          └→ trilio_imu     the MID360's IMU, upside down
```

| Transform | Publisher |
|---|---|
| `map → odom` | TriLIO's localizer, or a static identity without a prior map |
| `odom → trilio_imu` | TriLIO |
| `odom → base_link` | `sentry_link`'s `chassis_odometry` |

X forward, Y left, Z up, in metres and radians. `odom` is gravity-aligned. Its origin is the
MID360's IMU at start, so the ground is below zero. Its X axis points in an arbitrary direction,
because the LiDAR is upside down. Never assume the robot starts facing `odom`'s X.

## Topics

| Topic | Type | From → to |
|---|---|---|
| `/livox/lidar`, `/livox/imu` | `livox_ros_driver2/CustomMsg`, `sensor_msgs/Imu` (g) | driver → TriLIO |
| `/trilio/odometry` | `nav_msgs/Odometry`, twist in the child frame | TriLIO → `chassis_odometry` |
| `/trilio/cloud_registered` | `sensor_msgs/PointCloud2` in `odom` | TriLIO → `nav_planner` |
| `/chassis/odometry` | `nav_msgs/Odometry`, `odom` → `base_link`, twist in `base_link` | `chassis_odometry` → `nav_planner` |
| `/gimbal/joint_states` | `sensor_msgs/JointState`, joint `gimbal_yaw` | `sentry_link` → `chassis_odometry` |
| `/gimbal/imu` | `sensor_msgs/Imu`, SI units | `sentry_link` → recording, optionally TriLIO |
| `/chassis/wheel_velocity` | `geometry_msgs/TwistStamped`, chassis axes | `sentry_link` → recording |
| `/chassis/link_status` | `sentry_link_msgs/LinkStatus` | `sentry_link` → operator |
| `/map` | `nav_msgs/OccupancyGrid`, latched | `map_server` → `nav_planner` |
| `/goal_pose` | `geometry_msgs/PoseStamped` | operator or decision → `nav_planner` |
| `/cmd_vel` | `geometry_msgs/TwistStamped` in `base_link` | `nav_planner` → `sentry_link` |
| `/nav/arrived` | `std_msgs/Bool`, latched | `nav_planner` → decision |

`/cmd_vel`'s stamp is the time of the pose used to turn the velocity into `base_link`, not the send
time. `sentry_link` sends it as the board's reference time. Its `angular.z` is the chassis's own turn
rate. It does not turn `base_link`, which follows the gimbal.

## Losing input

- `chassis_odometry` goes silent when TriLIO is lost or the gimbal yaw is stale.
- `nav_planner` publishes zero velocity when the pose or cloud is stale.
- `sentry_link` sends zero velocity when `/cmd_vel` is stale, and never stops sending. Once frames
  stop for 100 ms, the board spins the chassis at about 9.4 rad/s in battle and holds it still
  otherwise.
- Motion output is off by default (`allow_motion_output: false`).
