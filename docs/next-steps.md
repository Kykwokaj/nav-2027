# Next steps

Written 2026-12-28, after the first autonomous drive. Everything here was measured offline on a Mac, in
simulation or on the recording of that drive. Nothing was tried on the robot. The prototypes and their
results are in [`experiments/`](../experiments/README.md).

## Recommendation

**Do not add MPC or MINCO now.** Two numbers in the planner we have give most of the smoothness and part of
the speed. What still goes wrong is people crossing the way, and neither MPC nor MINCO helps there.

1. **Now: steer for a point 0.6 m ahead instead of 0.3 m, and set `velocity_kp` to 0.3 instead of 0.8.**
   In the repo's ROS simulator the median change of the command per step fell from 108 to 32 mm/s, and the
   test tour took 26.7 s instead of 28.5 s (one run each).
2. **On the robot: a step and braking test.** The recording suggests that the chassis needs about 0.2 s to
   reach half of a commanded speed, not 60 ms. Every speed limit, and any MPC, depends on this.
3. **Then: predict moving obstacles.** In simulation, with their speed known exactly, the robot stopped
   driving into them: from 29 and 50 times to 0.
4. **If corners or narrow gaps are still too slow: a smoothed path with a speed profile.** About 45 lines, no
   library, and nearly the time of MINCO.
5. **TriLIO: move the pin to `2ebf14d`, once the user has pushed it.** It recovers from the driver's restart
   that left the robot lost, and our patch is no longer needed.

Consider MPC again only if stage 4 is in use, the step test is done, and the drive is still not smooth
enough. Do not take MINCO: it was 4% faster than the two-number change, for about 3,500 more lines.

## MPC and MINCO

### What each one fixes

Compared with the tuned baseline (`velocity_kd` 0, `arrival_tolerance` 0.10, `slow_down_distance` 1.0):

| Problem | Two numbers | Speed profile | MPC | MINCO |
|---|---|---|---|---|
| Jumping command | mostly | mostly | yes | yes |
| Time through corners | a little | yes | a little | yes |
| 0.80 m gap at 1.5 m/s, slow chassis | no | yes | yes | yes |
| People crossing | no | no | no | no |
| Delay of the chassis | no | yes, needs its model | yes, needs its model | yes, needs its model |
| Spinning while driving | not needed | not needed | not needed | not needed |

Spinning (read in the code, not tested): the planner works in the map frame and the board turns each command
by the heading at its stamp. So the turn does not disturb the path of an omni chassis. It does take wheel
speed and power away from driving, and none of the four accounts for that.

### Comparison

A C++ simulator ran the planner's own `Navigator` in every arm, at 20 Hz and up to 1.5 m/s, with the same
limits and the same last braking check. There were two chassis models:

- **sim:** the one in `sim_robot`, 50 ms of delay and 3 m/s².
- **fitted:** from the recording, 20 ms of delay and then a lag of 0.25 s.

"Hits" counts how often the robot drove into something. Each cell gives sim / fitted, over 3 seeds. The new
arms knew the chassis model, except in the row that says otherwise.

| | Tuned baseline | Two numbers | Speed profile | Small MPC | MINCO + tracker | Team's NMPC |
|---|---|---|---|---|---|---|
| Time per goal, 2 tours, s | 6.43 / 7.02 | 6.20 / 6.71 | 6.08 / 6.20 | 6.08 / 6.56 | 5.95 / 6.47 | 6.29 / 8.56 |
| Time per goal, gaps and slalom, s | 10.6 / 11.6 | 10.0 / 11.0 | 9.8 / 10.1 | 9.9 / 10.8 | 9.4 / 10.3 | 10.3 / 13.8 |
| Command change, tours, median mm/s | 148 / 104 | 47 / 53 | 46 / 43 | 39 / 38 | 34 / 28 | 39 / 37 |
| RMS jerk, tours, m/s³ | 48 / 8.0 | 29 / 4.5 | 23 / 4.2 | 13 / 3.7 | 12 / 3.6 | 12 / 2.3 |
| Least clearance, tours, m | 0.09 / 0.03 | 0.05 / 0.02 | 0.05 / 0.05 | 0.07 / 0.05 | 0.09 / 0.07 | 0.01 / -0.08 |
| Hits, gaps and slalom | 0 / 6 | 0 / 6 | 0 / 0 | 0 / 0 | 0 / 0 | 6 / 12 |
| Hits, obstacle appears 1.0 to 1.5 m ahead | 3 / 3 | 5 / 3 | 2 / 6 | 3 / 2 | 0 / 0 | 0 / 6 |
| Hits, people crossing | 12 / 17 | 15 / 25 | 17 / 18 | 20 / 22 | 20 / 21 | 24 / 21 |
| Hits with the wrong chassis model, 2 seeds, no people | - | - | 17 / 6 | 0 / 6 | 1 / 5 | not run |
| Longest solve on the Mac, ms | 0 | 0 | 0.1 | 0.1 | 1.3 | 10 |
| Its settings, without limits and chassis model | 3 | 4 | 3 | 5 | 8 | 13 |

All arms reached every goal at 1.5 m/s. In the scenes made from the recorded costmaps, the two numbers cut
the median command change from 232 to 65 mm/s (sim) and from 213 to 83 mm/s (fitted). Hits there went from
1 / 8 to 0 / 0. The MPC had 3 / 0, and the speed profile and MINCO none.

What the table does not say:

- **The new arms got a short tuning** on the tours and gaps. The other scenes were not used for it.
- **An obstacle that appears 1.0 to 1.2 m ahead cannot always be avoided** at 1.5 m/s. MINCO swerved best.
- **People in the scenes never give way,** and walk through a robot that stands still. The hits compare the
  arms. They do not forecast a match.
- **Clearance is good to 0.025 m,** half a cell. Six of the hits in the 0.80 m gap are touches of that size.
- **The solve times are from the Mac alone.** The live map takes about three times as long on the robot's
  PC, so expect about three times these values. The live map already uses 26 to 29 ms of the 50 ms.
- **The team's NMPC got the least work.** It has no model of the lag and kept its default weights.
- **The old drive is reproduced.** With the old settings at 0.5 m/s, the simulator gives a median command
  change of 216 to 250 mm/s on the recorded costmaps. The robot had 190 to 250.

### Existing code

| Source | Holds | Licence | Needs | Lines | Settings |
|---|---|---|---|---|---|
| `HKU_Astar_Nav_26`, all 4 branches | no MPC or MINCO, by file names | none stated | | | |
| `trident-nav-2027`, `omni-nmpc` | NMPC for an omni chassis | MIT | NLopt | 324, node 274 | 17 |
| `nav-planning-minco` | MINCO with topological search | imported parts: none given | Eigen | about 5,000 | not counted |
| GCOPTER at `e0444f6` | MINCO and L-BFGS | MIT | Eigen | 3,484 for the four headers used | ours: 8 |

The task named `trajectory_generation` and `trajectory_tracking` packages. They come from a team repository
that this account cannot open. `nav-planning-minco` holds a copy of the first. The second uses OCS2. I did
not check whether OCS2 is packaged for macOS in our channels.

The four GCOPTER headers and our MPC built with pixi's compiler on macOS. Linux was not tried.

### What the team already measured

From the reports in `trident-nav-2027`, October and November 2026, read and not repeated:

- **D\* path, smoothed spline and MPC,** which is the design we were asked about: all three reported drives
  timed out at 100 s. The first had slow time allocation. The other two had their start points rejected, 632
  and 834 times. A fourth version passed its unit tests, with no drive reported.
- **30 random goals for each of five original planners:** MINCO reached 0, TDT 8, Sentry 12, SUPER 16 and IPC
  22. The report says that this is no ranking of the algorithms, because their models differ.
- **MINCO on one goal** reached it. All 14 optimisations stopped at the iteration limit, and planning took
  up to 337 ms.

The optimiser itself was rarely the problem. The parts around it were: fallbacks, rejected starts, and new
plans that did not continue the old one. Our MINCO arm hit the same kind of trouble among crossing people,
with 227 and 290 fallbacks in 9 drives.

### Stages

| Stage | Files | Work items | If it fails |
|---|---|---|---|
| 1. Lookahead and gain | `navigator.cpp`, `nav_planner.yaml`, `test_navigator.cpp` | make the lookahead a parameter; set two values; run both tours; one drive | set the old values |
| 2. Step and braking test | new script in `nav_bringup`, `robot.py`, `nav_planner.yaml` | script; run on the robot; set `latency`, `braking_deceleration` and the simulator's chassis | keep the guesses |
| 3. Moving obstacles | `live_map`, `navigator`, new `tracker` files, tests | cluster and track live cells; mark where they will be in the next second; crossing scenes in the tour; limit for false tracks | mark nothing, as today |
| 4. Smoothed path and speed profile | new `speed_profile` files, `navigator.cpp`, tests | smoothing with a clearance check; speed for each point; chassis lag from stage 2 | use the raw path when a smoothed point is too close, as the prototype does |
| 5. MPC, only if needed | new `mpc` files | port of the 45-line prototype; its model comes from stage 2 | use the command of stage 4 when it has no finite result within 5 ms |

The speed profile suffers most from a wrong chassis model, so stage 4 needs stage 2 first.

The braking check in `Navigator::brake` stays the last step in every stage. A late or wrong optimiser can
then slow the robot down, but cannot pass that check.

Risk of stage 1: with a longer lookahead the robot cuts corners more. The least clearance on the tours fell
from 0.09 to 0.05 m (sim). It still touched the 0.80 m gap with the slow chassis, as the baseline does.

## Other improvements

Ranked by benefit against effort. Those with a star are measured here.

| | Improvement | Why | Effort |
|---|---|---|---|
| 1 | Lookahead 0.6 m, `velocity_kp` 0.3 ★ | see above | small |
| 2 | Step and braking test | `latency` and `braking_deceleration` are guesses. The fit from the drive comes from a jumping command in closed loop, so it can be off | small, needs the robot |
| 3 | Check `start_zone` by the walls | A zone without the robot gave a wrong position in 2 of 18 tries with the pinned TriLIO, 2.4 m off. `preflight` on `feat/last-year-baseline` now checks this. Do the same after every restart | small |
| 4 | Cheaper live map ★ | On the Mac an update took 9.1 ms, with the 5 Hz clouds of the drive joined in pairs. A 9 m window with 5 m range took 6.9, one point per 10 cm took 7.0, and no slope filter took 7.1. Range alone gave 8.8 | small |
| 5 | Live map in its own thread | The worst update, 40 to 60 ms, would no longer delay a command | medium |
| 6 | Predict moving obstacles ★ | see below | large |
| 7 | Slow down towards blind areas | The planner treats unseen floor as free and forgets obstacles after 5 s. Cap the speed at what stops within the seen floor. Not prototyped | medium |
| 8 | Look where the robot drives | It removes the blind area instead of slowing for it. The vision program owns the gimbal, so agree on it with them first | medium, two teams |
| 9 | Predict the pose by the delay | It is part of stages 4 and 5. Alone it was not tested | small, after 2 |
| 10 | Keep the old path unless the new one is clearly better | The path jumped in 70 of 481 steps on goal 2, when stray returns still blocked the way. Count again with `min_obstacle_height` 0.15 first | small |
| 11 | Correct the wheel speed by 9% | Only recording uses it now. It matters once something fuses it | small |

**Sharing the board** needs no work in the planner. Vision has USB interface 0 and navigation has 1. Running
both at once is still untested on the robot.

**Moving obstacles.** Hits in 18 drives per chassis model, sim / fitted. The simulator gave the planner the
true speed, so this is the most that prediction can give:

| Marked ahead | Hits, two numbers | Time per goal, s | Hits, MPC |
|---|---|---|---|
| nothing | 29 / 50 | 13.8 / 17.2 | 44 / 46 |
| 0.5 s | 0 / 8 | 16.5 / 17.5 | not run |
| 1.0 s | 0 / 0 | 17.1 / 18.8 | 0 / 1 |
| 1.5 s | 0 / 1 | 17.7 / 20.7 | not run |

A real tracker makes errors, and a wrong track blocks free floor. Test it on recordings with people first.

## TriLIO

### Decision

**Move the pin from `e0bf40d` to `2ebf14dcfbe50f6284346c623eb2b0badf3733d8`.** `install.sh` cannot fetch it
yet: this commit and the one before it, `7e3680e`, are not pushed to `trident-rm/trilio`. **The user must push
them first.**

Do not stop at `5f79f70`, the newest pushed commit. It did as well as `2ebf14d` in our replays. But TriLIO's own
tests found that a position search there can put back an old velocity. One run ended 1 m off while the health
said Ok, and `7e3680e` fixes that. Until the push, stay on `e0bf40d` with the patch.

Changes on our side:

- `localization/install.sh`: the new commit, and no `git checkout -- crates` and `git apply`.
- `localization/trilio.patch`: delete. The new version ignores rays without an echo itself. Its unpatched
  node was never lost on 72 s of the raw recording, which has them.
- `match.toml` and `mapping.toml`: nothing. They leave the health mode at its default, now `recover`.
- Saved maps: keep them. The new version localized in a map made by the old one.
- `wait_for_lidar`: keep it. One kind of gap still leaves both versions lost, see below.
- `TRILIO_ISSUES.md` and `localization/README.md`: update the issues below.

### Replays of our recording

The map for localizing came from the first 100 s of the same drive, because the robot's own map is not on
this Mac. That is easier than a map from another day.

| | `e0bf40d` + patch | `5f79f70` | `2ebf14d` |
|---|---|---|---|
| Whole drive, 244 s: health | always Ok | Degraded for 1 s | Degraded for 1 s |
| Trajectory against the pinned version | - | same as `2ebf14d` | 5 mm median, 31 mm at most |
| Estimator time per second of data | 3.4 ms | 6.7 ms | 7.2 ms |
| Start-up, robot still | 1.0 s | 1.0 s | 1.0 s |
| Position in the map, 15 starts, no zone | 15 of 15, worst 14.9 s | not run | 15 of 15, worst 9.3 s |
| The same with a 3 x 3 m zone | 14 of 15, worst 5.9 s | not run | 15 of 15, worst 9.3 s |

**The driver's restart.** I cut 1.4 s and then 4.4 s of data, 3.5 s apart, at six places of the drive:

| Cut | `e0bf40d` + patch | `5f79f70` and `2ebf14d` |
|---|---|---|
| LiDAR and IMU, localizing | 1 of 6 lost for good, 2 took 11 and 30 s | all Ok after about 1.1 s |
| LiDAR and IMU, mapping | all Ok within 1.3 s | all Ok within 3.1 s |
| LiDAR only | 1 of 6 lost for good | 2 of 6 lost for good |

The first row matches what happened on the robot. I do not know whether the driver also stopped the IMU that
time. In the last row the robot moved during the start, so keep it still until TriLIO tracks.

**The wide zone in a corridor** did not fail here: with 10 x 10 m, both versions found all 15 starts. The room
of this recording is not that corridor. The search code is unchanged since our pin, so expect `Ambiguous`
there with the new version too.

**A zone that does not contain the robot is dangerous.** With the zone 4 m off, the pinned version reported a
wrong position in 2 of 18 tries and the new one in none. But the new one can also start while the robot
drives. In one such start the robot had left its 1.5 m zone, and TriLIO placed it 2.2 m off. After a restart in
a match, use a zone that covers our half of the field, and check the walls.

### Our issues

| | Issue | In `2ebf14d` |
|---|---|---|
| 1 | Cannot start while moving | Fixed. After 2 s without rest it starts in motion. In replay it had the position within 7.8 to 9.3 s |
| 2 | LiDAR loss not reported | Fixed. Health is Lost after 0.5 s without a window (read) |
| 3 | Wrong positions look healthy | Better. TriLIO's own 1,550 fault runs had none over 0.5 m off with health Ok (read). A wrong `start_zone` still can |
| 4 | Several tries to find itself | Open, same search code |
| 5 | Zone fixed at launch | Open |
| 6 | Pose click upside down | Open, no change in the node (read) |
| 7 | Fast spin clips the accelerometer | Open. Impossible values are now dropped |
| 8 | Few points in small spaces | Better. It takes finer points there: 2.9 times as many on our drive |
| 9 | Map starts slightly tilted | Open |
| 10 | Other robots and people | Mostly open. The new default passed its tests with 80% false returns (read) |
| 11 | Live driver at 40 Hz while driving | Done by our first drive with the pinned version. Repeat with the new one |
| 12 | Recording with a known return point | Open |
| 13 | No licence file | Open |
| 14 | Second Ctrl-C skips the map save | Open, no change in the node (read) |
| | Rays without an echo (our patch) | Fixed by `e43d631` |

## What needs the robot

- The step and braking test, at 0.5, 1.0 and 1.5 m/s, straight and sideways, then while the chassis spins.
- One drive with the two numbers, at 0.5 m/s first.
- TriLIO `2ebf14d`: start-up with the real driver, a mapping run, localizing in the corridor, and unplugging
  the LiDAR for a moment. Its load on the PC is not measured.
- Vision and navigation on the board at the same time.
