# nav_bringup

Launch files, robot configuration, a simulated robot and the tools that check a drive. Run the
commands from the repository root inside `pixi shell`, after `source install/setup.bash`.

## Simulation

```sh
ros2 launch nav_bringup sim.launch.py foxglove:=true     # Foxglove: ws://localhost:8766
ros2 run nav_bringup goal_tour src/nav_bringup/tours/test.yaml
```

`goal_tour` drives a list of goals and prints a line for each. It exits non-zero when a goal is missed
or the robot touches something. Run it after every planner change.

`sim_robot` replaces the robot, the LiDAR, TriLIO and `sentry_link`. Launch arguments:

| Argument | Meaning |
|---|---|
| `map` | A name in `maps/` or a path to a `.yaml` |
| `start` | `"x y yaw"` in the map |
| `gimbal_rate` | How fast `base_link` turns, in rad/s |
| `odometry_noise` | Standard deviation of the position, in m |
| `obstacles` | Discs that are not in the map: `"x y radius x y radius ..."` |

Move the discs or change the turning rate while it runs:

```sh
ros2 param set /sim_robot obstacles "[8.0, 1.5, 0.3]"
ros2 param set /sim_robot gimbal_rate 4.0
ros2 param set /sim_robot send_odometry false    # TriLIO is lost or the gimbal yaw is stale
ros2 param set /sim_robot send_cloud false
```

`goal_tour` cuts both outputs too, when the tour lists them under `cut`. The robot must stand still
within 1.5 s and drive on when the output returns.

`/sim/collision` is true while the robot touches something, and `/sim/clearance` is the free distance
around its 0.35 m disc. The robot starts at 2 rad in `odom`, because TriLIO's `odom` points anywhere. An obstacle holds the robot until a command leads away from it.

The command handling follows the board: 1.5 m/s at most, a stop after 100 ms of silence, and the
velocity turned into the world with the yaw at the message's stamp. **Not measured on the robot:** the
0.05 s delay and 3 m/s² acceleration in `nav_bringup/robot.py`, and the 0.5 m LiDAR height. The
simulator has no wheel slip, no slow odometry drift, no low or overhanging obstacles and no returns
from the robot itself.

Maps: `test` is drawn by `scripts/make_test_map.py`. `innowing` is last season's. Its tour starts at
`start:="-1.1 0.2 0"`.

## Simulation with TriLIO

`mujoco.launch.py` replaces only the Livox driver and the gimbal board. TriLIO, `chassis_odometry` and the
planner run as on the robot. Build TriLIO first, see [localization](../../localization/README.md).

```sh
source localization/.trilio/install/setup.bash
ros2 launch nav_bringup mujoco.launch.py foxglove:=true
ros2 run nav_bringup goal_tour src/nav_bringup/tours/open.yaml
ros2 launch nav_bringup mujoco.launch.py world:=test start:="1.5 1.5 0" people:="4 4 8 4 1.0"
```

| Argument | Meaning |
|---|---|
| `world` | A name in `worlds/` or `maps/`, or a path to an MJCF `.xml` or a map `.yaml` |
| `known_map` | `false` hides the map of a `.yaml` world from the planner. A scene never has one |
| `start` | `"x y yaw"` in the world |
| `gimbal_rate`, `spin_rate` | How fast the gimbal and the chassis turn, in rad/s. They start once TriLIO tracks, and `ros2 param set /sim_robot` changes them |
| `obstacles` | Extra cylinders: `"x y radius ..."` |
| `people` | People who walk there and back: `"x0 y0 x1 y1 speed ..."` |

- `/sim/localization_error` is the distance in m between TriLIO's position and the true one. The simulator
  puts `odom` in the world once, at TriLIO's first position, so this is TriLIO's drift.
- `ros2 param set /sim_robot send_cloud false` silences the LiDAR, and `send_odometry` the board.
- `/sim/pose` is the true pose, and `/sim/clearance` the free distance around the chassis' box.
- In a scene, geoms in group 2 are ground to drive on. The robot collides with everything else.
- It follows the wall clock and says so when it cannot keep up. `innowing` has 2,700 wall boxes and is only
  just fast enough on an M5 Max, alone.
- Use `sim.launch.py` for quick checks of the planner. It needs no TriLIO.

The scan pattern and the rays come from [mid360-sim](https://github.com/hxyulin/mid360-sim). On top of that:
1.5 cm of range noise, IMU noise and bias, and the turret that hides the area behind and to the right. The
hidden directions agree with a recording of 2026-12-28 to about 15 degrees. **From one drive and not measured
directly:** the chassis reaches a new speed with a lag of 0.25 s after 0.02 s. **Guesses:** 5 m/s² at most, a
grip of 6 m/s², and the weight. There is no wheel slip, no vibration and no suspension.

## Robot

`robot.sh` in the repo's root runs `ros2` with everything sourced, from any directory. With launch arguments
it starts this launch file, with Foxglove.

```sh
./robot.sh mode:=mapping
./robot.sh mode:=match                      # localization/maps/arena.yaml
./robot.sh run nav_bringup preflight        # in a second terminal
./robot.sh mode:=match motion:=true
```

- Keep the robot still until TriLIO tracks. It starts once the LiDAR has streamed for 5 s without a gap.
- The chassis stays still without `motion:=true`.
- Goals work in `mapping` too, within 15 m of the start. The map is empty there, so the robot avoids only
  what the LiDAR sees now.
- Stop with one Ctrl-C and wait. A second one skips TriLIO's last map save. Without a terminal, run
  `ros2 service call /trilio/save_map std_srvs/srv/Trigger` first, then send SIGINT once, to the
  `ros2 launch` process only. SIGTERM can leave nodes running.
- `foxglove:=true` adds the [operator view](../../foxglove/README.md).
- `preflight` only listens. It prints pass or fail lines and exits non-zero on a failure. Use
  `--mapping` when there is no prior map. `Scan on the map` fails when the walls that the LiDAR sees are not
  where the map has them. In a long corridor a wrong place can pass, so look at Foxglove too.
- `step_test` measures how the chassis starts and brakes, for `latency` and `braking_deceleration` in
  `nav_planner.yaml`. **It drives without looking:** out and back at 0.5, 1.0 and 1.5 m/s, and it asks
  before each speed. Keep 3.5 m ahead of the barrel free, and a hand on the remote.

  ```sh
  ./robot.sh mode:=mapping motion:=true planner:=false
  ./robot.sh run nav_bringup step_test                # then again with --sideways: to the barrel's left
  ```

- Every run is recorded to `~/nav_bags` as MCAP. Change it with `record_dir:=`.
- The LiDAR is `192.168.1.107` and the PC's port `192.168.1.50`. Change them with `lidar_ip:=` and
  `host_ip:=`. The ports are in `config/mid360.json`.
- `mode:=match` needs TriLIO's map and the grid made from it, see
  [localization](../../localization/README.md).

## Sources

- `maps/innowing.pgm`: `HKU_Astar_Nav_26`, `main` at `83b6d59`, `sim_nav/src/bot_sim/map`.
- The board's command handling: `fleet-2027`, `feat/sentry-tuning` at `ccfc501b`, `nav.rs`.
- The default LiDAR address: the MID360 on the sentry's PC, 28 December 2026.
- The preflight's delay check: `sentry-nav-ros2`, `feat/20261225-align` at `bc4df6b`,
  `sentry_web_nav`.
