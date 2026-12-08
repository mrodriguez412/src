# tool_height_control — Objective 2b

Keeps the metal detector (the yellow tool) as close to the ground as
possible without hitting anything. The node reads the kinect depth image on
the tool and outputs vertical arm commands (`linear.z`).

## What we measured in the scene

| | |
|---|---|
| Kinect depth | `/vrep/kision/depth`, 32FC1, metres along the optical axis, rows bottom-up, maximum 3.5 m |
| Kinect view | 57°, looking straight down, **0.43 m ahead of the tool** (driving direction) |
| What it sees | ~0.3 × 0.3 m at working height (width ≈ 1.09 × height) |
| Tool | a 0.2 × 0.4 × 1.0 m bar lying **across** the driving direction; bottom 0.20 m below the origin; rolls a few degrees with the arm pose |
| Lowest reachable | tool bottom ≈ 7 cm above flat ground (arm IK limit) |
| Obstacles | the flat lake bed (z = 0); the earth around it (gently uneven); the `Bump` hill next to Treasure2 (2.2 m high, 10 m wide, slopes up to ~45°) |

## How it works

1. **Depth to 3D points.** Every frame, a 16 × 16 grid of depth pixels is
   projected into world points (camera intrinsics + TF). These are the heights
   of whatever the kinect sees.
2. **Short-term memory.** The kinect never sees directly under the tool, but
   it saw that spot 0.43 m earlier. The node keeps the points of the last 8 s.
3. **Required height.** The highest of:
   - the highest remembered point under the tool, now and 0.6 s ahead;
   - what is in view right now;
   - a **local ground plane**, fitted to the remembered points within 0.6 m
     and evaluated at the **4 corners of the bar's bottom face** (real
     orientation from TF). This handles slopes across the bar;
   - an **unseen-ground bound**: the bar is 1 m long but the kinect sees a
     0.3 m strip, so the bar's ends are over ground never observed. There, the
     ground is assumed able to rise by `unseen_slope` × (distance to the
     nearest observed point).

   The tool must clear all of these by `clearance`.
4. **Command.** `vz = gain × (target − z)`, plus a feed-forward term that
   climbs at least as fast as the target rises. It is limited to +1.0 m/s
   (up) and −0.5 m/s (down). It climbs at full speed if a corner is predicted
   below the ground.

The node passes the lateral command it receives on `~/input` through
unchanged and adds `linear.z`. It therefore works with Objective 2a's network
or with the joystick.

## Results (simulator, ground truth from the scene meshes)

The gap is measured between the tool's bottom face (the whole bar, real
orientation) and the true terrain under it; below 0 means contact. Each run
starts from a fresh simulator.

These runs used `clearance` 0.10 m and climb/descent limits of 0.6/0.3 m/s.
The defaults were later raised to 0.30 m and 1.0/0.5 m/s after the tool
still touched in the user's tests. That adds 20 cm of margin everywhere: the
tool now rides ~0.45 m over flat ground instead of ~0.25 m.

**Sideways onto the hill:** the truck circles the hill, bringing the tool
from flat ground to 4.3 m from the centre (~1 m up the flank) and back.

| | min gap | samples in contact | median gap, flat | max tool z |
|---|---|---|---|---|
| no control, tool held low | −0.67 m | 48 % | +0.07 m | 0.94 (pushed up by the hill) |
| keeper, `unseen_slope` 0 | −0.11 m | 8 % | +0.10 m | 1.45 |
| **keeper, `unseen_slope` 0.3 (default)** | **−0.03 m** | **2 %** | +0.25 m | 1.45 |

**Head-on into the hill** (stops where the hill exceeds the arm's reach):
without control the tool is in contact 80 % of the time. With the keeper,
contacts happen only in the first 1.2 s, because the run starts with the
bar's end already at the hill's foot. After that there is no contact while the
tool climbs to 2.35 m.

## Limitations

- **The kinect sees a 0.3 m strip, the bar is 1 m long.** When the truck
  drifts sideways onto a slope, the bar's end reaches it unseen.
  `unseen_slope` trades height for safety:
  - 0: lowest flight (10 cm over flat ground), 8 % contacts in the sideways
    test;
  - 0.3: 25 cm over flat ground, 2 % contacts (max 3 cm deep).

  A real fix would be a wider field of view (the scene's kinect view angle,
  or a second depth sensor on the tool). The assignment allows editing the
  scene, but it would change the images Objective 2a was trained on.
- **Start the keeper on flat ground.** It needs about 1 s of observations
  before its estimate is complete.
- **Over the earth and the lake** (no hill), the tool flies at
  `clearance` + the unseen-ground margin.

## Run

Easiest: `../run_all.sh auto` starts it with everything else (gap set with
`CLEARANCE=...`). On its own:

```bash
# Objectives 2a + 2b together (network steers sideways, keeper steers height)
ros2 launch tool_height_control arm_auto.launch.py model:=<2a checkpoint.pt>

# Height keeper only, you steer sideways with the right stick
ros2 launch tool_height_control height_keeper.launch.py input:=/teleop_arm/twistCommand
```

Then deploy the tool, enter arm velocity mode (move button), and hand the arm
to the controller:

```bash
ros2 service call /arm_mux/select topic_tools_interfaces/srv/MuxSelect "{topic: /arm_mux/autoCommand}"
```

Launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `clearance` | 0.30 m | gap between the tool bottom and the highest surface |
| `unseen_slope` | 0.3 | how fast ground the kinect has not seen may rise (bar ends): 0 = lowest flight, more = safer |
| `input` | `/arm_height/input` | lateral command passed through (2a network, or `/teleop_arm/twistCommand` for the joystick) |
| `output` | `/arm_mux/autoCommand` | merged command for the arm mux |
| `reach_bias` (`arm_auto` only) | 0.2 m/s | passed to the 2a network, see `shore_follower_arm` |

Other node parameters: `max_up_speed` (1.0), `max_down_speed` (0.5),
`gain` (4), `lookahead_time` (0.6 s), `memory_time` (8 s),
`slope_fit_radius` (0.6 m), and the tool size (`tool_bottom_offset`,
`tool_half_length`, `tool_half_width`).

Diagnostics are published on `/height_keeper/state`:
`[tool z, target z, highest surface seen, plane under the corners, vz]`.
