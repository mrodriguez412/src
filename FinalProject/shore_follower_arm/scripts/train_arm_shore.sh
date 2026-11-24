#!/bin/bash
# Train the arm shore follower (3 classes: 0 toward truck, 1 hold, 2 away).
#
#   ./train_arm_shore.sh <dataset_dir> <pytorch_models_base_dir> [output_dir] [epochs]
#
# <dataset_dir> is Recorded_data_arm. If clean_and_split.py was run, it uses
# train/labels_clean_train.txt and train/labels_clean_val.txt; otherwise it
# uses train/labels.txt and val/labels.txt.
# <pytorch_models_base_dir> is FinalProject/pytorch_models_base (the folder that
# contains pytorch_models_base/train.py).
# Activate a torch venv first, e.g.
#   source /cs-share/pradalier/venv/torch-gpu-ros2/bin/activate
# The output folder must not exist yet.
set -e
DATA="$(realpath "${1:?dataset dir}")"
PMB="$(realpath "${2:?pytorch_models_base dir}")"
OUT="$(realpath -m "${3:-${DATA}/output}")"
EPOCHS="${4:-30}"
if [ -e "${OUT}" ]; then echo "${OUT} already exists, pick another output folder"; exit 1; fi

if [ -f "${DATA}/train/labels_clean_train.txt" ]; then
    TRAIN_FILE="${DATA}/train/labels_clean_train.txt"; TRAIN_ROOT="${DATA}/train"
    VAL_FILE="${DATA}/train/labels_clean_val.txt";     VAL_ROOT="${DATA}/train"
else
    TRAIN_FILE="${DATA}/train/labels.txt"; TRAIN_ROOT="${DATA}/train"
    VAL_FILE="${DATA}/val/labels.txt";     VAL_ROOT="${DATA}/val"
fi
echo "train: ${TRAIN_FILE}"
echo "val:   ${VAL_FILE}"
echo "out:   ${OUT}"

# Run from inside the output folder so TensorBoard runs/, acc.png and loss.png
# land next to the models. parser.py only creates models/ and tensorboard/
# when it creates the output folder itself, so create them here.
mkdir -p "${OUT}/models" "${OUT}/tensorboard"
cd "${OUT}"
python3 "${PMB}/pytorch_models_base/train.py" \
    --train_file "${TRAIN_FILE}" --train_root "${TRAIN_ROOT}" \
    --val_file "${VAL_FILE}" --val_root "${VAL_ROOT}" \
    --learning_rate 0.0001 --weight_decay 0.001 \
    --batch_size 64 --iter "${EPOCHS}" --dropout 0.5 \
    --classes 3 --loss_func ce \
    --output "${OUT}"
