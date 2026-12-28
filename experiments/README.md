# Experiments

Prototypes behind [docs/next-steps.md](../docs/next-steps.md). The robot does not use them, and `pixi run
build` does not build them. Run everything from the named directory, after `pixi run build` in the root.
`EXTRACT` is the directory with `drive.npz`, made from the recording of the first drive.

## planner

Path followers in closed loop, without ROS: `arms.hpp` (speed profile, small MPC), `minco.hpp`,
`nmpc_arm.hpp` (the team's NMPC). Every arm gets its path from the planner's own `Navigator`.

```sh
cd experiments/planner
pixi run python scenes.py scenes EXTRACT          # without EXTRACT: no "recorded" scene
pixi run bash build.sh                            # fetches GCOPTER. NLOPT=<prefix> adds the team's NMPC
pixi run python run.py tuned "tuned look=0.6 kp=0.3" profile mpc minco --seeds 3
```

`run.py --help` lists the options. Settings of an arm go after its name, for example `"mpc rdu=4"`.
`model=wrong` gives it the other chassis model, and `predict=1.0` marks moving discs up to 1 s ahead with
their true speed. `original` has the settings of the first drive.

| `results/` | Command |
|---|---|
| `main.txt` | `original tuned "tuned look=0.6 kp=0.3" profile mpc nmpc minco --seeds 3` |
| `solve-time.txt` | `profile mpc nmpc minco --groups tight popup --plants sim --seeds 1 --jobs 1` |
| `prediction.txt` | with `predict=`, `--groups crossing --seeds 6` |
| `wrong-model.txt` | with `model=wrong`, `--groups tours tight popup --seeds 2` |
| `slow.txt` | `--speeds 0.5 --groups tours recorded --seeds 1` |
| `no-smoothing.txt` | `profile-raw profile --groups tours tight --seeds 2` |

`drove into` counts contacts at more than 0.1 m/s. `dcmd` is the change of the command per 50 ms step.

`ros_tour.sh DOMAIN OVERLAY LOG` runs the goal tour in the repo's ROS simulator, with a `nav_planner` built
into `OVERLAY/install`. `TOUR` names a directory with `record.py` and `tour.yaml`, the test tour without its
`cut` line. Put the settings into the overlay's `nav_planner.yaml`: `ros2 param set` right after the start
missed the node once, and that run had to be thrown away.

## live_map

Times `LiveMap::update` on the recorded clouds, as it is and with one constant changed.

```sh
cd experiments/live_map
pixi run python export.py EXTRACT clouds.bin
pixi run bash -c 'source ../../install/setup.bash; cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build'
build/as_is clouds.bin 2 15 | tail -1             # 2 scans per update, slopes up to 15 degrees
```

## trilio

Replays through several TriLIO versions. `WORK` holds one TriLIO checkout per version, `tl-old`, `tl-mid` and
`tl-new`, each built with `cargo build --release -p trilio-replay`, and a copy of `common.toml`.

```sh
cd experiments/trilio
pixi run python WORK/tl-new/tools/minipc_input.py BAG WORK/inputs/full
pixi run python cut.py WORK/inputs/full WORK/inputs/first100 0 100
cd WORK    # for V in old mid new
tl-V/target/release/trilio-replay --config common.toml --output tlruns/full-V inputs/full
tl-old/target/release/trilio-replay --config common.toml --output tlruns/map-old --save-map first100-old.tlmap inputs/first100
tl-new/target/release/trilio-replay --config common.toml --output tlruns/map-new --save-map first100-new.tlmap inputs/first100
```

Then, in `experiments/trilio`: `health.py RUN...` prints the health of runs, `loc.py WORK` localizes from 15
starts, `gaps.py WORK` cuts the sensors as the driver's restart does, and `zone.py WORK` puts the start zone
in the wrong place. Delete `WORK/loc`, `WORK/gapruns` and `WORK/zone` before you repeat one.
