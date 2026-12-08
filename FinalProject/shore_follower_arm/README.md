# shore_follower_arm — Objective 2a

Keeps the tool above the line between the grey squares and the earth. A CNN
looks at the kinect image (32×32) and moves the arm tip sideways. The robot
learns by imitation: a human demonstrates, we record (image, arm command)
pairs, and we train the CNN on them.

This is Project2's `shore_follower_observe` and `shore_follower_drive_base`,
adapted to the arm. It is a separate package because
`FinalProject/shore_follower_observe` and `shore_follower_drive_base` are used
for Objective 3 (truck steering from the cabin camera).

| Kinect image | What the operator does | Label |
|---|---|---|
| Interface crosses the image | hold | 1 |
| Mostly the surface on the truck side | reach out, away from the truck | 2 |
| Mostly the outer surface | pull in, toward the truck | 0 |

The label comes from the arm **reach** command `linear.x` on
`/teleop_arm/twistCommand`: below −0.15 m/s gives 0, above +0.15 m/s gives 2,
anything in between gives 1.

The assignment text says `linear.y` is the lateral motion. Measured in the
sim, the arm IK's `linear.x` moves the tool away from / toward the truck, and
`linear.y` slides it along the truck. In `vsv_teleop`, the right stick's
left/right controls the reach and up/down the height. Sliding along the truck
is off by default (`arm_along_axis`).

## 1. Choose a driving convention (important)

A uniform image ("only earth") means "move toward the truck" when the earth
is on the outer side, and "move away" when it is on the truck side. **Always
drive around the lake in the same direction**, so the same surface is always
on the truck side. Write down which one you chose: the network only works in
that direction.

## 2. Launch (simulation playing first)

```bash
ros2 launch vsv_teleop vsv_teleop.launch.py deploy_button:=2 park_button:=1 arm_move_button:=3
ros2 run rqt_image_view rqt_image_view /vrep/kision/image   # steer the arm from THIS view
ros2 launch shore_follower_arm record.launch.py \
    out_dir:=$HOME/ros2_ws/src/FinalProject/Recorded_data_arm/train
```

Recording starts **on**. Button `toggle_button` (default 3) pauses and
resumes it. Find the index with `ros2 topic echo /joy --field buttons`.
Pick a button not used for deploy/park/move: on our pad, **move is 3**, so
pass another `toggle_button:=N`, or pressing move also pauses the recording.

An image is saved only when:

- the arm is in velocity mode (move button), and
- the tool has moved 15 cm since the last image.

Each class is capped at 1500 images. Running again with the same `out_dir`
**appends**; it never wipes.

### Two people (recommended)

One person steers the arm with the joystick. The other drives the truck from
the keyboard, which acts as cruise control:

```bash
ros2 service call /base_mux/select topic_tools_interfaces/srv/MuxSelect \
    "{topic: /base_mux/autoCommand}"
ros2 run keyboard_teleop keyboard_teleop_node --ros-args \
    -r /vrep/twistCommand:=/base_mux/autoCommand
```

Keys: `i` forward, `u`/`o` forward with a turn, `k` stop. Do **not** use
`q z w x e c`: that code path has a bug and crashes the node.

### One person

Use the left stick for the truck and the right stick for the arm. Slow the
truck down with `max_speed:=0.6`.

## 3. How to demonstrate (data quality = robot quality)

- **Look only at the kinect image** when you decide. The network will see
  nothing else.
- **Give clear commands.** Use near-full stick to move, or let go to hold.
  Half pushes near the 0.15 m/s threshold give inconsistent labels.
- **Record recoveries.** Let the tool drift 0.5–1.5 m off the line on both
  sides, then bring it back. Perfect driving never shows the network what to
  do when it is lost, and then it fails at the first bend.
- **Do not push against the arm limit.** The label says "away" but the image
  never changes.
- **Vary the conditions:** straight shore and bends, different parts of the
  lake, and a few tool heights (useful for 2b).
- **Targets:**
  - train: 1000–1500 images per class;
  - val: 200–300 per class, recorded **on a different stretch of shore** into
    `.../Recorded_data_arm/val`.

Check the balance:

```bash
cut -d' ' -f2 Recorded_data_arm/train/labels.txt | sort | uniq -c
```

## 4. Clean and split

```bash
python3 FinalProject/shore_follower_arm/scripts/clean_and_split.py FinalProject/Recorded_data_arm/train
```

This writes `labels_clean_train.txt` and `labels_clean_val.txt` next to
`labels.txt`, which is never modified.

- **Cleaning:** it drops operator mistakes, i.e. single-surface images whose
  label contradicts the convention (all grey but not "out", all earth but not
  "in"). Images with the line visible keep the human label.
- **Splitting:** validation takes every 5th block of 100 consecutive frames,
  not random frames. Consecutive frames are near-duplicates, so a random split
  would inflate validation accuracy.

The training script uses these files automatically when they exist.

## 5. Train (GPU server)

The network is `CNNModel` in `FinalProject/pytorch_models_base`, a small
VGG-style CNN with about 0.3 M parameters. A checkpoint only loads with the
architecture it was trained with, so retrain after any change to `model.py`.

If your home folder is visible on the server, run in place. Otherwise copy
`Recorded_data_arm/` and `FinalProject/pytorch_models_base/` there first.
Activate a venv with torch, albumentations, torchinfo and tensorboard, then:

```bash
FinalProject/shore_follower_arm/scripts/train_arm_shore.sh \
    FinalProject/Recorded_data_arm FinalProject/pytorch_models_base
```

Checkpoints are written to `Recorded_data_arm/output/models/model_ce_epXX_valYY.pt`
(a file is saved only when validation improves). Small enough to train on a
CPU too, in ~2 minutes.

### Current model

`Recorded_data_arm/output_small/models/model_ce_ep26_val62.pt`, 50 epochs on
1085 train / 259 val images.

- **Accuracy:** 62 % on validation. Almost all errors are "hold" vs "move"
  on images where the line is visible, where the human labels themselves are
  inconsistent (reaction delay).
- **Moving the wrong way** (in ↔ out): 2 % of answers.
- **Mean command on validation images:**
  - all grey: +0.60 (out);
  - line visible: 0.00 (hold);
  - all earth: −0.76 (in).

Epoch 26 was picked over epoch 44 (63 %) because epoch 44 drifts outward on
the line (+0.20).

## 6. Run

Easiest: `../run_all.sh auto` runs this network together with the height
keeper (2b) and hands them the arm. On its own:

```bash
ros2 launch shore_follower_arm drive.launch.py model:=/path/model_ce_epXX_valYY.pt
```

With the height keeper: `ros2 launch tool_height_control arm_auto.launch.py model:=...`.

1. Deploy the tool, then enter velocity mode (move button).
2. Hand the arm to the network:

   ```bash
   ros2 service call /arm_mux/select topic_tools_interfaces/srv/MuxSelect \
       "{topic: /arm_mux/autoCommand}"
   ```

3. Drive along the shore in your chosen direction.
4. Take the arm back with `{topic: /teleop_arm/twistCommand}`.

The reach command is `lateral_speed × (P(away) − P(toward)) + reach_bias`.
It slows down when the network hesitates.

| Argument | Default | Meaning |
|---|---|---|
| `lateral_speed` | 0.7 m/s | reach speed when the network is sure |
| `reach_bias` | 0.2 m/s | constant outward push: the arm settles where the network's "pull in" cancels it, i.e. with the tool a bit past the line, further from the truck (added to reach treasures far from the truck's path; 0 = off) |
| `output` | `/arm_mux/autoCommand` | `arm_auto.launch.py` sets `/arm_height/input`, so the height keeper adds `linear.z` |
| `regression` | false | true for a network trained with `--loss_func huber` (3rd label column) |
