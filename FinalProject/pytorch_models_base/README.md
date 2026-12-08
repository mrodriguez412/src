# pytorch_models_base

The CNN and training code shared by Objective 2a (`shore_follower_arm`,
kinect images) and Objective 3 (`shore_follower_drive_base`, cabin camera).
It was moved here from Project2.

## Model (`model.py`)

`CNNModel(channels, classes, dropout)` is a small VGG-style network for
32×32 images, with ~0.3 M parameters:

- three blocks of two 3×3 convolutions with batch norm and ReLU, each followed
  by a max-pool (32 → 16 → 8 → 4);
- global average pooling;
- a dense head 128 → 64 → `classes`, with dropout.

It replaced Project2's network (~100 M parameters in its dense layers), which
overfitted badly. **A checkpoint only loads with the architecture it was
trained with**, so retrain after any change to this file.

## Data format (`reader.py`)

```
<root>/0000/0000.png ...
<labels file>: "0000/0000.png <class> [<value>]"
```

- Images are loaded once, shrunk to 32×32 with `INTER_AREA`, and kept in
  BGR in [0, 1].
- With `--loss_func ce`, the label is the class (2nd column). Otherwise
  (regression) it is the value (3rd column).
- Training images get random colour jitter (albumentations).

## Training (`train.py`)

```bash
python3 pytorch_models_base/train.py \
    --train_file <labels> --train_root <dir> --val_file <labels> --val_root <dir> \
    --learning_rate 0.0001 --weight_decay 0.001 --batch_size 64 --iter 30 \
    --dropout 0.5 --classes 3 --loss_func ce --output <out_dir>
```

- **Uses the GPU when available.** Activate a torch venv first, e.g.
  `/cs-share/pradalier/venv/torch-gpu-ros2`. `venv_hack.py` falls back to the
  course venvs when none is active.
- **Class-weighted cross-entropy:** rare classes count as much as frequent
  ones.
- **Checkpoints:** a model is saved to `<out_dir>/models/model_<loss>_epXX_valYY.pt`
  **only when the validation accuracy improves**, so the last file is the
  best epoch.
- **Plots:** `acc.png`, `loss.png` and TensorBoard `runs/` go to the
  **current directory**.

Wrappers:

- `scripts/train_shore_follower.sh [dataset_dir]`: Objective 3, defaults to
  `Recorded_data_shore`.
- `shore_follower_arm/scripts/train_arm_shore.sh`: Objective 2a. It uses the
  cleaned split and runs from inside the output folder.
- `scripts/train_floor_classifier.sh`: left over from Project2.

## Dependencies

`requirements.txt`: torch, torchvision, torchinfo, tensorboard, opencv,
matplotlib. Training also needs `albumentations`, which is installed in the
course venvs.
