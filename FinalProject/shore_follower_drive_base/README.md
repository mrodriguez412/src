# shore_follower_drive_base (Objective 3, driving)

Drives the truck along the shore from the cabin camera, with the CNN trained
on `shore_follower_observe` data.

## Node `shore_follower_drive_node`

- **Input:** `~/image`, the cabin camera (`/vrep/vision/image`). It is shrunk
  to 32×32 like in training.
- **Output:** `~/twist` → `/base_mux/autoCommand`:
  - `linear.x = linear_vel` (constant);
  - `angular.z = twist_factor × (P(turn left) − P(turn right))`.

  The expected turn rate is smooth, so the truck does not zig-zag like it
  would with a hard argmax.

| Parameter | Value used | Note |
|---|---|---|
| `~/model` | `Recorded_data_shore/output/models/model_ce_ep23_val74.pt` | 74 % validation accuracy |
| `~/linear_vel` | 1.0 m/s | also the lowest speed at which a recorded turn is possible |
| `~/twist_factor` | 0.2 rad/s | full steering lock at 1 m/s (`vsv_driver` limits the radius to 5 m) |
| `~/regression` | false | true = the network outputs `angular.z` directly |

Images are converted without `cv_bridge2`: its compiled module crashes with
NumPy 2 in the torch venv.

## Run

Easiest: `run_all.sh` starts this node and `./run_all.sh truck auto` gives
it the truck.

`start.launch.py` starts it together with a full `vsv_teleop` robot launch.
Do not use it while another robot launch is running: two stacks fight over
the arm. Its default model path points to the teammate's home folder, so pass
`model:=`.
