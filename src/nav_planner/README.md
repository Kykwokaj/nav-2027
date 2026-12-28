# nav_planner

Plans a path on the map, keeps clear of what the LiDAR sees, and publishes `/cmd_vel`. The topics
are in `docs/interfaces.md`. For viewing it also publishes `/nav/path` and `/nav/costmap` (0 free,
100 forbidden).

Ported from `HKU_Astar_Nav_26`, branch `main`, commit `83b6d59`: `dstarlite_esdf.cpp`,
`velocity_pid_controller.hpp` and `dstarlite_esdf.launch`. Live obstacles come from `rog_map`, in
the same process.

```sh
ros2 run nav_planner nav_planner --ros-args --params-file src/nav_planner/config/nav_planner.yaml
```

Tune in `config/nav_planner.yaml`. Each parameter has one line there. Changes made while it runs, from
Foxglove or `ros2 param set`, apply at the next control step and are lost at the end, so copy the good
ones to the file. `control_rate` and `rog_map.*` refuse a change and need a restart.

## Rules

- A cell closer than `robot_radius` to an obstacle is forbidden. From there to `safety_margin`
  further out, it costs up to 11 times as much as free ground.
- If the robot itself is closer than that, it may move only where its clearance does not drop, until
  it is out.
- If the goal is closer than that, the robot goes to the nearest allowed place within
  `arrival_tolerance`. If there is none, or no path, it stops, logs why every 5 s, and goes on when
  the way opens.
- The command never exceeds the speed from which the robot can stop before the next forbidden cell,
  given `latency` and `braking_deceleration`.
- The robot stops when `/chassis/odometry` or the cloud is older than `input_timeout`. It publishes
  zeros at `control_rate` whenever it does not drive.
- Obstacle heights are above the ground under `base_link`. `lidar_height` only places the start of
  the rays that clear old obstacles.
- Unknown cells of `/map` count as free, as last season.
- A live obstacle that no return confirms for `forget_after` is gone. In two recordings from the robot, with
  people walking past, marks with nothing there covered 6 to 9% of the floor within 2 m without this, and
  0.5% with it. The gimbal blocks the LiDAR's view behind it and to its right, so real obstacles there
  are forgotten too, unless they are in `/map`.

## Code

| File | Contents |
|---|---|
| `grid`, `dstar_lite` | distance field, and the search |
| `velocity_pid` | speed control in the map frame |
| `navigator` | one control step: the rules above, without ROS |
| `live_map` | `rog_map` with its settings, and the 2D distance field made from it |
| `nav_planner_node` | topics, frames and timeouts |
