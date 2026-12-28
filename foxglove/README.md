# Foxglove

The operator view for nav-2027, in place of RViz2.

| File | Holds |
|---|---|
| `bridge.launch.py`, `bridge.yaml` | The bridge on the NUC: port, topics, and what a client may publish |
| `nav.json` | The layout, with a Drive tab and a Tune tab |
| `install.sh` | Builds foxglove_bridge 3.7.1, needed for clicking goals |
| `test_bridge.py` | Checks the above over the real WebSocket protocol |

## Set up

On the NUC, from the repo root inside `pixi shell`, after `source install/setup.bash`:

```sh
bash foxglove/install.sh
source foxglove/.bridge/install/local_setup.bash
```

pixi has foxglove_bridge 3.6.x, which ignores `client_topic_whitelist`: any client could publish
`/cmd_vel`. The launch file therefore turns all client publishing off on a bridge older than 3.7.0.
You can still watch, but not click. Drop `install.sh` once pixi has 3.7.0.

On the laptop, install [Foxglove](https://foxglove.dev/download), sign in, and import `nav.json`
from the Layouts menu.

## Connect live

```sh
ros2 launch foxglove/bridge.launch.py
```

In Foxglove, choose Open connection, Foxglove WebSocket, `ws://<robot>:8766`. vision-2027 uses 8765.
Source the workspace before launching, or `/chassis/link_status` has no message type.

**Drive.** The red axis is `base_link`'s X: the gimbal's heading, not the chassis front.

- To send a goal, press the publish button on the map, click the position, then click the heading.
- To give a pose estimate, right-click the publish button and choose the pose estimate. Read
  [Pose estimate](#pose-estimate) first. The button keeps the last choice, so set it back to pose
  before sending a goal.
- Warnings say why the planner stopped.

**Tune.** Forward velocity, left velocity, and the error between commanded and measured, all in
`base_link`. To change a parameter, type the value and press the tick.

## Open a recording

Choose Open local file and pick the `.mcap`. The same layout works. `robot.launch.py` does not record
`/nav/costmap` or `/trilio/cloud_registered_throttle`, so its recordings show neither.
`/livox/lidar` is a `livox_ros_driver2/CustomMsg`, which Foxglove cannot draw.

## Safety

**Foxglove is not a stop control.** It has no stop button, and Wi-Fi can drop. Stop the robot with the
remote. Closing Foxglove or losing Wi-Fi does not cancel a goal: the robot keeps driving to it.

The bridge has no password. Anyone who can reach port 8766 is a client.

| Topic | Foxglove clients | ROS nodes in the same domain |
|---|---|---|
| `/goal_pose`, `/initialpose` | yes | yes |
| `/clicked_point`, which nothing reads | yes | yes |
| `/cmd_vel` and everything else | refused | yes |

Clients can also change `nav_planner`'s parameters, and no other node's. Services are off, because
every node's `set_parameters` service would get round that.

## Bandwidth

Measured on a Mac over loopback, not on the NUC or over Wi-Fi.

| Stream | Mbit/s |
|---|---|
| Cloud at 40 Hz, 5,000 points of 24 bytes (a full MID360 scan in TriLIO's format) | 38 |
| The same cloud at 5 Hz | 4.8 |
| `/nav/costmap`, 28 x 15 m at 5 cm, 2 Hz | 2.7 |
| `/chassis/odometry`, Tune only | 1.1 |
| `/nav/path`, 20 Hz, long path | 1.2 |
| `/tf` | 0.2 |

So clients get the 5 Hz copy, and the map keeps one second of points. Points are not thinned.

With an arena-sized map, everything subscribed and a client limited to 20 Mbit/s, there was no lag.
At 8 Mbit/s the view was about 1 s late.

- `message_backlog_size` limits the queue for each client by message count. `send_buffer_limit` made
  no difference in 3.6.0.
- A slow client did not delay a fast one on the same bridge.
- When the queue overflows, latched messages are dropped too. In a test with the 40 Hz cloud, `/map`
  never arrived. If the map is missing, reconnect.

## Limitations

### Compared with RViz2

- Foxglove needs an account (below). RViz2 does not.
- Foxglove's documentation does not mention interactive markers. Not tested; nothing here uses them.
- Topics pass through the bridge, so only those in `bridge.yaml` are visible.
- A tile keeps its last value when its topic goes quiet. `/nav/arrived` stayed green after the planner
  had stopped for missing odometry. Look at Warnings too.
- The layout has no robot model or outline, because nothing publishes one.

### Pose estimate

The click reaches `/initialpose`, but **do not expect TriLIO to localize from it**. TriLIO takes it as
the pose of its IMU, which is upside down. A click is upright, so the guess is 180° off in roll. RViz2
sends the same message. This is from TriLIO's code at `e0bf40d8` and arithmetic; it was not run.
Use `start_zone` in `localization/match.toml`.

A heading of exactly 180° in `map` is sent as a half turn about Y instead of Z, so that pose is upside
down. A few pixels either side is correct. `nav_planner` ignores the goal's heading, so goals are not
affected.

### Live parameters

`nav_planner` accepts a new value but reads its parameters only at start. With `max_speed` set to 0.4
the simulated robot still drove at 1.5 m/s. Until that changes, put the value in `nav_planner.yaml`
and restart.

### Account and internet

- Foxglove 3.8.2 with a new profile and no DNS shows only a sign-in page. It cannot connect to a robot
  until someone signs in.
- Already signed in, it works without internet. Foxglove was quit and reopened with every outside host
  blocked for the app. The layout, live data, parameters and a goal all worked. It shows one error,
  "Layout sync failed".
- **Not verified:** how long the sign-in lasts offline. The laptop had been online minutes before. Open
  Foxglove online shortly before a competition, and import `nav.json` then.
- Foxglove's offline licence is on the Enterprise plan
  ([standalone licence](https://docs.foxglove.dev/docs/standalone-license)).
- The free plan has 3 users ([pricing](https://foxglove.dev/pricing), read 2026-12-28). An academic
  plan lists unlimited users for a `.edu` or `.ac` address. A live connection needs a developer seat.

### Lichtblick as the fallback

[Lichtblick](https://github.com/lichtblick-suite/lichtblick) 1.32.1 opens `nav.json` unchanged, with no
account and every outside host blocked. Goals, pose clicks, parameters, both scripts and a recording
all worked. Install it on the operator laptop before a competition.

- Panels show topic names instead of the titles. The plots are forward, left, error.
- It shows one error about `/move_base_simple/goal`, from its own default layout.
- Tested with the web build in headless Chromium. The desktop app was not tested.

### Not verified

- A recording in Foxglove itself. It was opened in Lichtblick.
- `install.sh` on Linux. It was run on a Mac.
- A real robot, NUC, Wi-Fi link or MID360. The robot was `sim.launch.py` and `fake_board.py`.
- That the remote stops the robot. `LinkStatus.msg` says it takes the chassis back.
