# vrep4_helpers

Small helpers for CoppeliaSim images and time (C++).

## Nodes

| Node | Input | Output | Role |
|---|---|---|---|
| `image_flip` | `image` | `image_flipped` | Flips an image vertically. CoppeliaSim vision sensors store rows bottom-up; `depth_image_proc` expects top-down. |
| `clock_repeat` | `/vrep/simTime` (Float32) | `/clock` | Republishes the simulation time as a ROS clock (for `use_sim_time`), and logs the sim/real time ratio every 5 s. |

## Launch files

| File | Starts |
|---|---|
| `kinect_pc_min.launch.py` | flips `/vrep/kision/depth` and converts it to a point cloud (`depth_image_proc::PointCloudXyzNode`) |
| `kinect_pc.launch.py` | same with colour (`PointCloudXyzrgbNode`, uses `/vrep/kision/image`) |

## Note

The workspace also has an older copy of this package at
`src/vrep4_helpers` (git-ignored). Both have the same package name, so the
old one carries a `COLCON_IGNORE` file. Otherwise colcon refuses to build.
