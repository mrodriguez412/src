#!/usr/bin/env python3
"""Clean a recorded arm-shore dataset and split it into train / val.

    python3 clean_and_split.py <dataset_dir>/train [--val-every 5] [--block 100]

Writes, next to the original labels.txt (which is never modified):
    labels_clean_train.txt   labels_clean_val.txt

1. Cleaning removes operator mistakes, not hard cases. An image is dropped
   when it shows a single surface and its label contradicts the driving
   convention (truck on the grey squares, interface on the arm side):
     - all grey  (earth < 5 %)  but not labelled "out" (2)
     - all earth (earth > 95 %) but not labelled "in"  (0)
   These come from idle time, reaction delay and drifting off without pausing
   the recorder. Images where the line is visible are kept as labelled: that
   is where the human's judgement is the ground truth.
   Earth pixels are found by colour: the olive earth has green >> blue, while
   the grey squares have green ~ blue.

2. Split by time blocks, not at random. Consecutive frames are almost
   identical, so a random split leaks them into val and inflates the
   accuracy. Every val_every-th block of `block` consecutive images goes to
   val, and `gap` frames on each side of a val block are discarded.
"""
import argparse
import os

import cv2
import numpy as np


def earth_fraction(path):
    im = cv2.imread(path).astype(np.int16)
    return float(((im[..., 1] - im[..., 0]) > 35).mean())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('train_dir')
    ap.add_argument('--val-every', type=int, default=5)
    ap.add_argument('--block', type=int, default=100)
    ap.add_argument('--gap', type=int, default=5)
    ap.add_argument('--grey-max', type=float, default=0.05)
    ap.add_argument('--earth-min', type=float, default=0.95)
    args = ap.parse_args()

    lines = [l.rstrip('\n') for l in open(os.path.join(args.train_dir, 'labels.txt')) if l.strip()]
    labels = np.array([int(l.split()[1]) for l in lines])
    frac = np.array([earth_fraction(os.path.join(args.train_dir, l.split()[0])) for l in lines])

    contradict = ((frac < args.grey_max) & (labels != 2)) | ((frac > args.earth_min) & (labels != 0))

    block_id = np.arange(len(lines)) // args.block
    is_val = (block_id % args.val_every) == (args.val_every - 1)
    pos = np.arange(len(lines)) % args.block
    # frames next to a train/val boundary are dropped (near-duplicates of the other side)
    near_edge = (pos < args.gap) | (pos >= args.block - args.gap)
    boundary = near_edge & (is_val | np.roll(is_val, args.block) | np.roll(is_val, -args.block))

    keep = ~contradict & ~boundary
    names = ['in', 'hold', 'out']
    for split, mask in (('train', keep & ~is_val), ('val', keep & is_val)):
        out = os.path.join(args.train_dir, 'labels_clean_%s.txt' % split)
        with open(out, 'w') as f:
            for i in np.flatnonzero(mask):
                f.write(lines[i] + '\n')
        counts = [int(((labels == k) & mask).sum()) for k in range(3)]
        print('%-5s %5d images (%s) -> %s' % (split, mask.sum(),
              ', '.join('%s=%d' % (n, c) for n, c in zip(names, counts)), out))
    print('dropped: %d contradictory (%.0f%%), %d at split boundaries'
          % (contradict.sum(), 100 * contradict.mean(), (boundary & ~contradict).sum()))


if __name__ == '__main__':
    main()
