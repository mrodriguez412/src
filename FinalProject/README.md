# Final Project: treasure search (`treasure_search.ttt`)

A truck with a 4-DOF arm searches the dry lake for 5 treasures buried along
the line between the grey squares (the lake bed) and the earth. The metal
detector is in the tool at the arm tip.

## Objectives and packages

| Objective | Package | What it does |
|---|---|---|
| 1. detect and localise treasures | [`treasure_detector`](treasure_detector/README.md) | fuses all metal-detector readings in a Bayesian voting grid; RViz markers |
| 2a. keep the tool over the interface | [`shore_follower_arm`](shore_follower_arm/README.md) | CNN on 32×32 kinect images moves the arm in/out (imitation learning) |
| 2a (alternative) | [`shore_laser_follower`](shore_laser_follower/README.md) | finds the interface with the line laser instead of a CNN |
| 2b. low but no collisions | [`tool_height_control`](tool_height_control/README.md) | kinect depth → vertical arm command (height keeper) |
| 3. truck follows the shore | [`shore_follower_observe`](shore_follower_observe/README.md) + [`shore_follower_drive_base`](shore_follower_drive_base/README.md) | CNN on the cabin camera steers the truck (imitation learning) |

Support packages:

| Package | Role |
|---|---|
| [`vrep_vsv_driver`](vrep_vsv_driver/README.md) | course package: truck kinematics, arm IK, arm joystick teleop |
| [`vsv_teleop`](vsv_teleop/README.md) | full robot launch, with car-like steering and buttons for our gamepad |
| [`vrep4_helpers`](vrep4_helpers/README.md) | depth image flip, sim clock, kinect point clouds |
| [`pytorch_models_base`](pytorch_models_base/README.md) | CNN model and training script shared by 2a and 3 |

## Quick start

```bash
ros2 run rmw_zenoh_cpp rmw_zenohd         # 1. Zenoh router (RMW is rmw_zenoh_cpp)
# 2. CoppeliaSim: open treasure_search.ttt and press Play
./FinalProject/run_all.sh auto            # 3. everything, fully autonomous
```

`run_all.sh` waits for the simulation, starts every node, deploys the tool,
and hands the arm (2a + 2b) and the truck (3) to the networks. Ctrl+C stops
everything. Other modes:

```bash
./FinalProject/run_all.sh                 # start everything, joystick in control
./FinalProject/run_all.sh arm auto|manual|deploy
./FinalProject/run_all.sh truck auto|manual
./FinalProject/run_all.sh keyboard        # drive the truck from the terminal
./FinalProject/run_all.sh stop
```

Settings are environment variables (`CLEARANCE`, `REACH_BIAS`, `START_TRUCK`,
...), listed at the top of the script. Logs go to `~/.ros/run_all/<date>/`.

RViz: fixed frame `world`; add MarkerArray `/treasure_detector/markers` and
Map `/treasure_detector/heatmap`.

## How the pieces connect

```
joystick ─ vsv_teleop ─┬─ /teleop_base/twistCommand ─┐
                       └─ /teleop_arm/twistCommand ──┼─┐
cabin camera ─ shore_follower_drive (3) ─ /base_mux/autoCommand ─ base_mux ─ /vsv_driver/twistCommand ─ truck
kinect image ─ shore_follower_arm drive (2a) ─ /arm_height/input ─┐
kinect depth ─────────────────── height_keeper (2b) ─ /arm_mux/autoCommand ─ arm_mux ─ /arm_ik/twist ─ arm
metal detector + TF ─ treasure_detector (1) ─ /treasure_detector/markers, /heatmap, /detections
```

Each mux picks either the joystick or the autonomous input
(`ros2 service call /<base|arm>_mux/select ...`, or `run_all.sh truck|arm auto|manual`).

## Facts measured in the simulator

- **Arm IK twist:** `linear.x` = reach (tool away from / toward the truck),
  `linear.y` = slide along the truck, `linear.z` = height. The assignment
  text swaps x and y.
- **Tool:** a 1 m bar lying across the driving direction; its bottom is
  0.20 m below the tool origin. The arm cannot bring it lower than ~7 cm above
  flat ground.
- **Kinect:** 128×128, 57° field of view, looks straight down 0.43 m ahead of
  the tool. It sees only ~0.3–0.5 m of ground.
- **Metal detector:**
  `s = min(1, exp(-0.5 (min(d, 5)/2)^2) + U(0, 0.1))`, where `d` is the tool–treasure
  distance. Beyond 5 m the reading is pure background noise.
- **Ground truth:** the scene publishes TF `world → Treasure1..5`. Only
  `treasure_eval` uses it, to measure errors.
- **Obstacles:** the `Bump` hill next to Treasure2 is 2.2 m high and sits on
  the shore.

## Data and models

| Folder | Content | In git |
|---|---|---|
| `Recorded_data_arm/` | 2a kinect dataset (`train/`, cleaned split) and trained models (`output_small/`) | no (local only) |
| `Recorded_data_shore/` | 3 cabin-camera dataset and models (`output/models/`) | yes |

Models used by default (`run_all.sh`):

- 2a: `Recorded_data_arm/output_small/models/model_ce_ep26_val62.pt`
- 3: `Recorded_data_shore/output/models/model_ce_ep23_val74.pt`

A checkpoint only loads with the `model.py` it was trained with.

## Troubleshooting

- **The robot does not move.** `vsv_driver` and `arm_ik` give up after 60 s
  without TF. Press Play **before** launching, and relaunch after a
  simulation restart.
- **The arm flickers or is stuck at the deploy pose.** Either two robot
  stacks are running (check `ros2 node list`: each node must appear once), or
  the joystick teleop is still in deploy mode: press **move** once.
- **The joystick does nothing or presses odd buttons.** The QIXIONG pad has a
  MODE button that changes both the axes and the button numbers. Check with
  `ros2 topic echo /joy`. Buttons we use: deploy 2, park 1, move 3.
- **The build fails after packages moved.** Delete the package's `build/<pkg>`
  and `install/<pkg>` folders (stale CMake caches and links), then rebuild.
