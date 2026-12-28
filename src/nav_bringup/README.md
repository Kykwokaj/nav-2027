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
