# shore_follower_observe (Objective 3, recording)

Records the dataset for the truck's shore follower: cabin-camera images,
labelled with the steering of the human driver (imitation learning). The
network is trained with `pytorch_models_base` and run by
`shore_follower_drive_base`. Adapted from Project2 (C++).

## Labels

From the truck command `angular.z` on `/vsv_driver/twistCommand`:

| Class | Condition | Meaning |
|---|---|---|
| 0 | `angular.z < -rotation_threshold` | turn right |
| 1 | otherwise | straight |
| 2 | `angular.z > +rotation_threshold` | turn left |

An image is saved only when:

- the command is fresh (≤ 0.1 s old), and
- the truck (`VSV/base`) moved `min_displacement` or turned `min_rotation`
  since the last image.

Each class is capped at `max_image_per_type`.

## Run

```bash
ros2 launch shore_follower_observe record.launch.py out_dir:=<folder>
```

The output is `<folder>/NNNN/NNNN.png` (the full cabin image) and
`<folder>/labels.txt`. Joystick button `joystick_button` (3) pauses and
resumes the recording.

**Warnings:**

- The node **empties `labels.txt` when it starts**. Use one folder per
  recording (`train`, `val`, ...).
- The default `out_dir` points to the teammate's home folder. Always pass
  `out_dir:=` explicitly.

The current dataset is in `FinalProject/Recorded_data_shore/{train,val}`.
