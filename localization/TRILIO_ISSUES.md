# TriLIO issues to fix later

For TriLIO at `e0bf40d`, the version `install.sh` pins. "Docs" are files in TriLIO's `docs/`.

## Before a match

1. **It cannot start while the robot moves.** It waits for one second with the gyro under 0.1 rad/s
   (`init.rs`). A node that restarts mid-match, with the gimbal turning, gives no position until the
   robot holds still. Needed: a start from a saved state or in motion.
2. **Losing the LiDAR is not reported.** Health is published only with a correction, and corrections
   stop with the LiDAR. The last state stays `Ok` while the IMU carries the pose on alone
   (`trilio_node.rs`, `sensor_failures.md`). Our planner stops when the cloud is 0.3 s old, which
   covers driving. Needed: a freshness check in TriLIO.
3. **Some wrong positions look healthy.** In TriLIO's own fault tests on one recording, a 3 m jump
   and a sudden IMU bias were never flagged (`health_recovery.md`). Needed: a check against the
   prior map or the wheel speeds.
4. **Finding itself in the map takes several tries.** On two office recordings, one search with a
   start zone succeeded in 57 to 66% of tries, and in 24 to 31% without one (`relocalization.md`,
   round 2). It keeps searching, so a miss costs time. Measure the time to the first fix in a real
   arena.
5. **The start zone is fixed at launch.** The arena is symmetric, so the zone is what tells its ends
   apart. It cannot be changed for a restart elsewhere on the field.

6. **A pose click in Foxglove or RViz2 is upside down.** TriLIO takes `/initialpose` as the pose of its
   IMU, which is mounted upside down, and a click is upright: 180° off in roll. Read from the code, not
   run. Needed: take the click as `base_link`'s pose. Until then use `start_zone`.

## Accuracy

7. **Fast spin clips the accelerometer.** The recorded MID360 clips at 4 g, and at 25 rad/s in
   simulation the prediction error rises from 7 to 42 mm per 25 ms. The `output` model cuts that to
   6 mm, but it needs vibration data from our robot and ran away with its default setting
   (`m4_fast_spin.md`).
8. **Few points survive selection in small spaces.** With the 0.25 m selection voxel, now the
   default, 46 of 2,998 windows on a spinning sentry still had no correction (`m4_fast_spin.md`).
   Count them on our robot.
9. **The map can start slightly tilted or turned.** On a 273 m drive the path's shape was right to
   1 cm, but it was 17 cm off when lined up only at the start. The cause is not settled. The
   accelerometer's bias, about 9 mg, is one candidate (`init_tilt.md`, `eval_check.md`).
10. **Other robots and people.** Handling of moving objects was tested with one simulated robot, not a
   crowded arena (`m4c_map_maintenance.md`).

## Not tested yet

11. The live Livox driver at 40 Hz while driving. It ran on the sentry's PC with the robot still: 1% of
    windows uncorrected, none dropped, no late points.
12. A real recording that drives and spins, with a known return point to measure drift.

## Patched here

- **Rays without an echo made it Lost.** The live MID360 sends a zero point for each, 40% of the points
  on the robot indoors. TriLIO counts them as lost data (`pipeline.rs`, `points_invalid`), so its health
  went to `Lost` and the robot could not drive. `trilio.patch` stops counting them. TriLIO's `main` at
  `63d8ba2` still has it: fix it there, then drop the patch.

## Housekeeping

13. TriLIO has no licence file. Add one before anybody outside the team gets this stack.
14. A second Ctrl-C skips the last map save. It loses up to 30 s of mapping.
