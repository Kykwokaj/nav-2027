# sentry_link

Two nodes:

- `sentry_link` owns the USB link to the sentry's gimbal board. It sends `/cmd_vel` to the board and
  publishes the gimbal yaw, the wheel velocity and the link status.
- `chassis_odometry` moves TriLIO's odometry from the LiDAR's IMU to the chassis centre, and
  publishes `/chassis/odometry` and `odom → base_link`.

`docs/interfaces.md` lists the topics and frames.

Ported from `sentry-nav-ros2`, branch `feat/20261226-final2`, commit `ac3cd25a`,
`ros2_ws/src/decision_node` (`cusz_*` and `gimbal_chassis_odometry_node`).

## Run

```bash
ros2 launch sentry_link sentry_link.launch.py                             # listens only
ros2 launch sentry_link sentry_link.launch.py allow_motion_output:=true   # can move the robot
ros2 topic echo /chassis/link_status
```

`config/sentry_link.yaml` holds the other parameters. The LiDAR's mounting there comes from
the CAD model, see [LiDAR mounting](#lidar-mounting).

Without a robot, run the fake board in one terminal and the nodes in another. It drives an ideal
chassis with the commands it receives. `--gimbal-rate` turns its gimbal, and `--in-battle` makes it
spin when commands stop.

```bash
ros2 run sentry_link fake_board.py
ros2 launch sentry_link sentry_link.launch.py fake_board_port:=47100 allow_motion_output:=true
```

## USB

The PC connects to the gimbal board, `C0DE:CAFE`. Interface 0 is for the vision program and interface
1 for navigation. The node opens interface 1 through libusb. A normal user needs a udev rule:

```text
SUBSYSTEM=="usb", ATTR{idVendor}=="c0de", ATTR{idProduct}=="cafe", MODE="0666"
```

Only one process can open an interface, so vision and navigation can run together. Neither may reset the
device: that would cut the other off. The node reopens the link when no packet arrives within 1 s of
opening, or for 0.5 s later on.

## Messages

The layouts are those of fleet-2027 `robots/sentry/gimbal-board/src/nav.rs`, read on 2026-12-28 as
uncommitted work on `feat/sentry-tuning` at `ccfc501b`. `src/protocol.hpp` has the fields. The node
accepts USB protocol 4.x (`bcdDevice`) and navigation protocol 1 (in `0x20`). Older firmware, with the
link on the chassis board, has no interface 1 and is refused.

| Kind | Message | Direction | Rate | Becomes |
|---|---|---|---|---|
| `0x80`, `0x01` | clock sync | PC ↔ board | 25 Hz | stamps on PC time |
| `0xA0` | velocity | PC → board | 50 Hz | from `/cmd_vel` |
| `0x11` | gimbal encoders | board → PC | 200 Hz | `/gimbal/joint_states` |
| `0x20` | command answer | board → PC | each `0xA0`, and 20 Hz | `/chassis/link_status` |
| `0x21` | wheel velocity | board → PC | 200 Hz | `/chassis/wheel_velocity`, when valid |

- The board sends nothing unless a packet reached it in the last 200 ms. Clock sync keeps it talking.
- The interface does not carry the gimbal board's IMU. Only vision's does.

## Motion

- With `allow_motion_output: false`, the default, the node never sends `0xA0`.
- The board follows `0xA0` only in the remote's navigation mode, and limits it to 1.5 m/s and
  4.7 rad/s. `angular.z` is the chassis's own turn rate. It does not turn `base_link`, which follows
  the gimbal.
- The board drops a command 100 ms after its last frame. **In battle it then spins the chassis at
  about 9.4 rad/s.** So the node keeps sending zero velocity when `/cmd_vel` is stale or not finite,
  and until the board confirms the protocol version. Stopping the node in battle starts the spin.
- The stamp of `/cmd_vel` becomes the reference time, and the board corrects for how far the gimbal
  has turned since. Without a stamp, with one from the future or more than 1 s old, or without clock
  sync, the board uses the heading at reception.

## Chassis odometry

- The LiDAR turns with the gimbal's yaw and does not pitch, so only the yaw encoder is used.
- The LiDAR's stamps must be on the PC's clock, because the gimbal yaw is looked up at the odometry's
  stamp. With no yaw within `max_joint_age` the node publishes nothing and warns.
- While TriLIO reports itself lost, the node publishes nothing, so the planner stops.
- The twist is in `base_link`. The covariances are zero, which means unknown.
- TriLIO starts `odom` at the LiDAR's IMU, so the floor is at minus the IMU's height in `odom`.

## Not verified

On the robot, on 2026-12-28, without motion output: the link opened three times in a row, the gimbal and
wheel messages came at 200 Hz and up to 2.3 ms old, and the board confirmed protocol 1. While the gimbal
turned 61 degrees, the computed chassis centre moved 12 mm, so the yaw's sign and the mounting are right.

Not checked yet: `0xA0` and the stop from the remote, the signs of the wheel velocities, and running
together with the vision program.

## LiDAR mounting

From `sentry_urdf_final/robot.urdf` (SHA-256 `9649bace...`) and its meshes. The URDF's `lidar_joint` is
not the LiDAR's position: the meshes hold it. In gimbal axes, from the yaw axis at ground level:

| | x forward | y left | z up |
|---|---|---|---|
| Point cloud origin | 0.080 | 0.111 | 0.478 |
| IMU (`imu_in_gimbal`) | 0.091 | 0.088 | 0.522 |

- The ground is the lowest point of the wheels, 0.109 m under the URDF's origin.
- The model's gimbal is turned: the barrel points to 194.4 degrees. Its LiDAR hangs upside down with
  the cable connector at the back. Livox's X axis points away from the connector, so along the barrel.
- The cloud origin is 47.0 mm from the mounting face, and the IMU is at (11.0, 23.29, -44.12) mm in the
  cloud's axes (Mid-360 user manual, 2024).
- Checked on the robot on 2026-12-28: the directions its own body blocks match the CAD best at a yaw of 0
  (correlation 0.72), and not at 90, 180 or 270 degrees (below 0). This is good to a few degrees.
- The yaw axis is at the chassis centre to within 0.1 mm.

On the robot, standing still, TriLIO's map put the floor 0.531 m under the IMU: 9 mm from the model.
