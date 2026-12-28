# Localization

TriLIO (`trident-rm/trilio`, `main` at `e0bf40d8`) runs on one upside-down MID360, with the one-line
`trilio.patch` that `install.sh` applies.
Run every command from the repo root inside `pixi shell`.

## Install

```sh
bash localization/install.sh
source localization/.trilio/install/setup.bash
```

TriLIO's repository is private, so git needs access to it (`gh auth setup-git`).
Run the installer again after the pixi environment moves or changes: the binary links to it.

## Record a map

1. Park the robot on level floor and keep it still. TriLIO starts after one quiet second.
2. Start TriLIO, then drive around the arena.

   ```sh
   ros2 launch trilio_ros trilio.launch.py config:=localization/mapping.toml
   ```

3. Press Ctrl-C once and keep the map under its own name. A second Ctrl-C quits without the final
   save. The next mapping run overwrites `session.tlmap`, even if it receives no data.
   If you started it without a terminal, save first with
   `ros2 service call /trilio/save_map std_srvs/srv/Trigger`.

   ```sh
   cp localization/maps/session.tlmap localization/maps/arena.tlmap
   ```

## Make the grid

```sh
python localization/make_grid.py localization/maps/arena.tlmap localization/maps/arena
```

This writes `arena.pgm` and `arena.yaml` for `map_server`. Cells without data are unknown. The tool
fits the floor below the IMU, slope included, and prints it: the constant should be minus the IMU's
height above the floor. If it picks the wrong surface, pass `--ground-z`. Anything 0.15 to 0.80 m
above that floor is an obstacle, so ramps and platforms are too. Clean the PGM in an image editor.
`--help` lists the options.

## Run a match

1. Set `start_zone` in `match.toml` to the box the robot starts in. X and Y are in the map frame.
2. Park the robot there, keep it still and start TriLIO.

   ```sh
   ros2 launch trilio_ros trilio.launch.py config:=localization/match.toml
   ```

3. Wait for `Tracking` in `/trilio/localization/status`. `map → odom` appears then, not before.

Keep the box small, about 2 x 2 m. If the robot starts from the other end of the arena, change
`start_zone`. **If the robot starts outside the box, TriLIO may not localize, or may report `Tracking` at a
wrong place.** That happened in a replay of 2026-12-28, 1.9 m off after 20 s. `preflight` compares the scan
with the walls of the map to catch it. `/trilio/localization/pose` gives the IMU's pose in the map once it
is tracking.

## Upside-down mounting

**Tilt needs no setting.** TriLIO takes "up" from the accelerometer and rotates it onto +Z
(`crates/trilio-core/src/init.rs`). Its `docs/sentry_stress.md` reports a real MID360 starting at
179.41°.

**`odom`'s X axis is arbitrary.** Near 180° there is no unique shortest rotation. The heading of the
IMU's X axis in `odom` starts at `180° + 2φ`, where φ is the direction of the small horizontal
acceleration left at rest. Changing that acceleration by 0.14 m/s² (0.8° of tilt) in synthetic data
moved the starting heading from 104° to -66°. This has three consequences:

- Do not assume the robot starts facing `odom`'s X. Take its heading from `trilio_imu`'s X axis.
- The recorded map is rotated by an arbitrary angle. That is harmless.
- Do not set `initial_pose`, which is `map → odom`. `start_zone` is safe: its yaw is the heading of
  the IMU's X axis in the map frame. Leave it at ±180° unless X and Y alone do not settle the start.

**`height_m` does not depend on the mounting.** It is the IMU's height in the map frame. That frame
starts at the IMU, so the value is 0 for the same robot on the same floor level. On another level,
use the height difference.

## Calibrate

- **LiDAR to IMU.** TriLIO's default is zero, so both configurations set
  `[-0.011, -0.02329, 0.04412]` m with no rotation, as FAST-LIO does for the MID360. Both sensors
  are in the same case, so mounting does not change it.
- **Livox driver.** Use `xfer_format: 1` (CustomMsg), and keep `extrinsic_parameter` at zero in its
  JSON. The driver applies that to the points only, which would break the value above.
- **`trilio_imu` on the robot.** `chassis_odometry` needs this mounting, not TriLIO.

## Tested

- **Synthetic data:** TriLIO's generated 14 x 9 m arena, an upside-down IMU at 200 Hz and up to
  19 rad/s of spin, on a Mac. Mapping, the grid, and localizing from the same start all work there.
- **Real data:** one 359 s recording from an upside-down MID360, replayed at 5x on a Mac with
  `mapping.toml`. The sensor is still for about 260 s, moves about 8 m, then stops. Tracking held and
  the grid's walls are straight. There was no ground truth.

- **On the robot,** 2026-12-28: mapping an 8 m corridor, then localizing in that map. With a `start_zone` of
  5 x 9 m it took 12 to 60 s, or never succeeded: a corridor fits almost as well turned round, and TriLIO
  rejects that as `Ambiguous`. With 2 x 2 m around the start, recordings of two failed starts localized in 4 s.

Not tested: fast spin on real data, and driving in match mode.

Known problems are in [TRILIO_ISSUES.md](TRILIO_ISSUES.md).
