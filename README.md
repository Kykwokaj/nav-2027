# nav-2027

Sentry navigation for RoboMaster 2027. It starts from last season's
[HKU_Astar_Nav_26](https://github.com/HKUAstar/HKU_Astar_Nav_26), moved to ROS 2 Jazzy, with
[TriLIO](https://github.com/trident-rm/trilio) in place of Point-LIO and HDL localization.

| Path | Holds |
|---|---|
| `src/sentry_link` | USB link to the gimbal board, and odometry at the chassis centre |
| `src/rog_map` | Local obstacle map |
| `src/nav_planner` | D*-Lite planner and velocity PID |
| `src/nav_bringup` | Launch files, robot configuration and a simulated robot |
| `localization` | TriLIO install, configuration and map tools |
| `foxglove` | Operator view: bridge and layout |

Topics and frames are in [docs/interfaces.md](docs/interfaces.md).

## Build

```sh
pixi install
pixi run build
pixi run test
```

## Start nav

```sh
ros2 launch nav_bringup robot.launch.py mode:=match motion:=true
```
## See data

```sh
rqt_graph
ros2 launch nav_bringup robot.launch.py mode:=mapping foxglove:=true
```
