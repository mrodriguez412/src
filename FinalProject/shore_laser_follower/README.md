# shore_laser_follower — arm follows the interface (objectives 2a/2b)

```
/vrep/line/points ─► interface_detector ─► /interface_detector/interface_path (world)
                                                     │
                       TF VSV/Tool, VSV/base ─► arm_controller ─► /arm_mux/autoCommand
```

- `interface_detector`: per scan, RANSAC line on the 1D profile → flat slabs
  vs relief → interface = end of the first run of flat points → world frame,
  accumulated in a Path (reusable by the truck controller, objective 3).
- `arm_controller`: local fit of the interface around the tool (truck frame),
  `v = sat(v_ff + K (p_target - p_tool))`, published at 10 Hz.

## Run

```
colcon build --packages-select shore_laser_follower && source install/setup.bash
ros2 launch shore_laser_follower arm_follow.launch.py
```
Joystick: deploy (green) → move (blue) → `arm_auto_button` (default 7).

## Height (2b)

`interface_detector` also stores every scan point in a sparse 2.5D grid
(world, 10 cm, max z per cell), published as `~/height_map` (PointCloud2).
Points closer than `self_filter_radius` to `VSV/Tool` are dropped so the
laser does not map the tool as an obstacle. `arm_controller` targets
`max(ground under the tool within obstacle_radius) + clearance`.

## Before the first run (sim needed)

1. Frames (`ros2 run tf2_tools view_frames`), then set in the launch:
   - lateral / longitudinal axes of `VSV/base`, slab side (`lateral_sign`);
   - twist mapping: `arm_ik.py` says x = lateral, y = forward → publish a small
     `linear.x` on `/arm_mux/autoCommand` and watch the tool in RViz.
2. RViz: `/interface_detector/markers` (green flat / red relief), `interface_path`,
   `height_map`, `/arm_controller/target`.
3. Step response of the arm (ros2 bag of the tool TF) → max gains.

## Tests

`python3 -m pytest test -v` (pure numpy, no ROS needed).
