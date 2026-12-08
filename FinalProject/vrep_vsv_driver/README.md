# vrep_vsv_driver

Course package (copied unchanged from `/cs-share/pradalier/ros2_ws/ros2_classes`):
the low-level drivers for the VSV truck and its arm in CoppeliaSim.

## Nodes

| Node | Input | Output | Role |
|---|---|---|---|
| `vsv_driver` | `~/twistCommand` (Twist: `linear.x`, `angular.z`) | `/VSV/*Drive/command`, `/VSV/*Steer/command` | Ackermann kinematics: wheel speeds and steering angles. The turning radius is clamped to `min_radius` (5 m). |
| `vsv_arm_ik` | `~/twist`, `~/position` (Point), `~/tool_orientation` (Float32) | `~/joint_command` | Arm inverse kinematics. A twist moves the tip at a velocity (velocity mode); a Point jumps to a pose (position mode). Speeds are capped at `max_velocity`. |
| `vsv_arm` | `/VSV/aggregated/command` | `/VSV/<joint>/command`, `/VSV/aggregated/state` | Joins the 5 arm joints into one JointState and applies the joint limits. |
| `teleop_geom` | `/joy` | `~/twist_command`, `~/position_command`, `~/tool_command` | Joystick arm teleop. Buttons: home (park), ready (deploy, starts in this mode), move (velocity mode). |
| `vsv_odom` | wheel states | `~odom` | Not functional (unfinished in the course package) and not used. |

**Arm IK axes, measured in the simulator:**

- `linear.x` = reach, away from / toward the truck (clamped ≥ 0.8 m);
- `linear.y` = slide along the truck;
- `linear.z` = height (clamped to [−1.0, 0.7] relative to the arm shoulder).

The assignment text swaps x and y. A tool orientation of −π/2 keeps the tool
level.

## Launch files

| File | Starts |
|---|---|
| `vsv_geom_mux.launch.py` | the course's full robot launch (joystick, muxes, drivers). We use `vsv_teleop.launch.py` instead. |
| `vsv_pc_min.launch.py` | point clouds from the kinect and line-laser depth images (`vrep4_helpers` image flip + `depth_image_proc`) |
| `vsv_pc.launch.py` | same, with coloured point clouds |

## Gotchas

- **Press Play first.** `vsv_driver` and `vsv_arm_ik` wait up to 60 s for the
  robot's TF frames, then crash.
- **Never run two copies.** Two `teleop_geom`/`arm_ik` pairs fight over the
  arm: it flickers between position and velocity mode.
- **`teleop_geom` keeps sending the deploy pose** 10 times per second while
  it is in deploy mode and the joystick is connected. Press **move** before
  giving the arm to an autonomous controller.
