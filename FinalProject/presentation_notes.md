# Presentation notes: treasure search

Part 1 is the detailed version. Part 2 is the short version, three sections
per objective, written as sentences.

---

# Part 1: Detailed version

## Big picture

**Task:** a truck with a 4-DOF arm drives around a dry lake. It has to find 5
treasures buried along the line between the lake bed and the earth. The metal
detector is in the tool at the arm tip.

```
Truck:  cabin camera → CNN (3) → base_mux → vsv_driver → wheels
Arm:    kinect image → CNN (2a) → reach ─┐
        kinect depth → height_keeper (2b) → adds height ─→ arm_mux → arm IK → arm
Detect: metal detector + TF → treasure_detector (1) → RViz markers + heatmap
```

- Each mux picks either the joystick or the autonomous controller, so manual
  control can be taken back at any time.
- `run_all.sh auto` starts everything, deploys the tool and hands the arm and
  the truck to the controllers.

## Objective 1: Detect and locate treasures (`treasure_detector`)

**Idea:** one reading only tells you how far the treasure is, not where.
Readings from many tool positions are combined until only one spot fits them
all.

**Sensor model** (checked against the simulator)

- `signal = exp(-0.5·(d/2)²) + noise U(0, 0.1)`, where `d` is the
  tool–treasure distance, capped at 5 m.
- Beyond 5 m the reading is pure background, between 0.044 and 0.144.
- We logged (true distance, reading) pairs and fitted the model: σ = 2.00 m,
  noise 0.10, cap 5.00 m. It matches the formula.

**Flow**

1. Each reading `s` means the treasure lies on a ring around the tool, with a
   known minimum and maximum radius.
2. A 5 cm grid over the lake stores a score per cell: how much more likely
   "treasure here" is than "no treasure nearby" (a log-likelihood ratio).
   - High readings add score to the ring around the tool.
   - Low readings remove score near the tool ("nothing here").
3. Rings measured from different tool positions cross at the treasure.
4. A treasure is confirmed when two conditions hold:
   - a cell's score exceeds 30;
   - a reading of at least 0.4 was seen within 3 m. Background never goes
     above 0.144, so this proves a real treasure is close.
5. The estimate is the average position of that peak, with an uncertainty
   ellipse. It is updated every 0.5 s.

**Limitation: mirror ambiguity**

- If the tool moves in a straight line, a treasure on the left and one on the
  right give identical readings.
- The detector then shows an orange marker with a "?".
- Any sideways motion removes the ambiguity: an arm sweep, a turn, or a curved
  shore.

**Validation**

- The scene publishes the true treasure positions (TF frames). Only the
  evaluation node `treasure_eval` reads them, never the detector.
- Offline tests:
  - curved pass: error under 15 cm;
  - straight pass: flagged as ambiguous;
  - background only: no false detection.

## Objective 2a: Keep the tool over the lake/earth line (`shore_follower_arm`)

**Idea:** imitation learning. A human steers the arm, we record what they did,
and a CNN learns to copy them.

**Flow**

1. **Record.** Kinect image (from the tool) paired with the human's arm reach
   command:
   - line crosses the image → **hold** (label 1);
   - mostly the surface on the truck side → **reach out** (label 2);
   - mostly the outer surface → **pull in** (label 0).
2. **Driving convention.** Always drive around the lake in the same
   direction. Otherwise an image showing only earth could mean either "in" or
   "out".
3. **Clean and split.**
   - Drop labels that contradict the convention.
   - Validation uses blocks of 100 consecutive frames, not random frames.
     Neighbouring frames are near-duplicates, so a random split would inflate
     the accuracy.
4. **Train.** A small CNN on 32×32 images, shared with Objective 3
   (`pytorch_models_base`):
   - about 0.3 M parameters, replacing Project2's ~100 M network, which
     overfitted;
   - class-weighted loss, so rare classes count as much as frequent ones.
5. **Run.** `reach speed = 0.7 × (P(out) − P(in)) + 0.2 bias`
   - The command is smooth: the arm slows down when the network is unsure.
   - The bias keeps the tool slightly past the line, so it can reach treasures
     further from the truck.

**Results**

- 62 % validation accuracy. Most errors are "hold" vs "move" on images where
  the line is visible, and the human labels themselves are inconsistent there
  (reaction delay).
- Only 2 % of answers move the arm the wrong way (in ↔ out).
- Average command: all grey +0.60 (out), line visible 0.00 (hold), all earth
  −0.76 (in). This is the behaviour we want.

**Alternative we also built: `shore_laser_follower`** (no learning)

- The line laser gives a height profile. A line fit (RANSAC) separates flat
  lake bed from uneven earth, and the line is where the flat part ends.
- A controller moves the tool toward that point.

## Objective 2b: Tool low but no collisions (`tool_height_control`)

**Idea:** turn the kinect depth image into 3D points, remember them, and keep
the whole bar above the highest risk plus a safety margin.

**Flow**

1. **Depth to 3D.** Each frame, a 16×16 grid of depth pixels becomes world
   points.
2. **Memory (8 s).** The kinect looks 0.43 m ahead of the tool, never straight
   under it. The points it saw earlier tell us what is under the tool now.
3. **Target height** = the highest of:
   - the highest remembered point under the tool, now and 0.6 s ahead;
   - what the kinect sees right now;
   - a local ground plane, checked at the 4 corners of the bar's bottom face
     (handles slopes);
   - an **unseen-ground bound**: the bar is 1 m long, but the kinect sees only
     a 0.3 m strip. At the bar's ends we assume the ground may rise with
     slope 0.3.
4. **Command.**
   - `vz = gain × (target + clearance − z)`, plus a term that climbs at least
     as fast as the target rises.
   - Limits: up 1.0 m/s, down 0.5 m/s.
5. The keeper passes the reach command from 2a (or the joystick) through
   unchanged and only adds the height.

**Results** (truck circling the 2.2 m hill sideways)

| | time in contact | deepest contact |
|---|---|---|
| no control, tool held low | 48 % | −0.67 m |
| keeper, no unseen-ground bound | 8 % | −0.11 m |
| keeper, slope 0.3 (default) | 2 % | −0.03 m |

- Head-on into the hill: contact only in the first 1.2 s (the run started with
  the bar's end already at the hill's foot). After that, no contact while the
  tool climbs to 2.35 m.
- These runs used a 10 cm clearance. We later raised it to 30 cm (and the
  speed limits to 1.0/0.5 m/s) because the tool still touched in our own
  tests. The tool now rides about 0.45 m over flat ground.

**Main limitation:** the kinect's narrow field of view. The real fix is a
wider sensor or a second one, but changing the scene would change the images
2a was trained on.

## Objective 3: Truck follows the shore (`shore_follower_observe` + `shore_follower_drive_base`)

**Idea:** the same imitation learning as 2a, applied to the truck's steering
from the cabin camera.

**Flow**

1. **Record** (`shore_follower_observe`): cabin image paired with the human's
   steering:
   - turn right (0), straight (1), turn left (2), from the steering command
     `angular.z`;
   - saved only when the command is fresh and the truck has moved or turned
     enough since the last image.
2. **Train:** the same small CNN on 32×32 images (`pytorch_models_base`).
3. **Drive** (`shore_follower_drive_base`):
   - speed: constant 1.0 m/s;
   - steering: `0.2 × (P(left) − P(right))`. This is smooth, so the truck does
     not zig-zag like it would with a hard decision.

**Result:** 74 % validation accuracy (model `model_ce_ep23_val74.pt`).

**How it all fits together:** the truck follows the shore (3) → the arm keeps
the tool on the line (2a) at a safe height (2b) → the detector gets readings
along the shore, where the treasures are buried (1).

## What was hard

- The assignment text swaps the arm's x and y axes. We measured the real ones
  in the simulator.
- The gamepad's button and axis numbers differ from the course joystick, hence
  `vsv_teleop`.
- Running two robot stacks at once makes the arm flicker between modes.

---

# Part 2: Short version

## Objective 1: Detect and locate treasures

### Sensor model

The detector reading only depends on the distance to the closest treasure,
following a Gaussian curve with added noise. Beyond 5 m it reads pure
background noise. We logged real readings in the simulator and confirmed the
formula.

### Fusion

Each reading places the treasure on a ring around the tool. A grid over the
lake adds up the evidence from every reading, and the rings from different
tool positions cross at the treasure. A treasure is confirmed when a cell's
score is high enough and a strong reading was seen nearby.

### Limitation

When the tool moves in a straight line, a treasure on the left and one on the
right give the same readings. The detector marks these cases as ambiguous
(orange marker). Any sideways motion, such as a turn or a curved shore,
removes the ambiguity.

## Objective 2a: Keep the tool over the lake/earth line

### Data collection

A human steers the arm while watching only the kinect image, and we record
each image with the command given: pull in, hold, or reach out. We always
drive around the lake in the same direction, so the same surface is always on
the truck side. Mislabelled images are removed, and validation uses separate
blocks of frames.

### Training

A small CNN (about 0.3 M parameters) learns to classify 32×32 kinect images
into the three commands. It replaced Project2's much larger network, which
overfitted.

### Results

The network reaches 62 % validation accuracy, and only 2 % of its answers send
the arm the wrong way. Most errors are hold vs move near the line, where the
human labels are inconsistent too. The arm speed is proportional to the
network's confidence, so its motion stays smooth.

## Objective 2b: Tool low but no collisions

### Perception

The kinect depth image is turned into 3D points every frame. Since the kinect
looks slightly ahead of the tool, the node remembers the last 8 s of points to
know what lies under the tool now.

### Height control

The target height is the highest of four estimates of the ground under the
bar. The first is the highest remembered point under the tool, now and 0.6 s
ahead. The second is the highest point the kinect sees right now. The third is
a local ground plane fitted to nearby points, evaluated at the four corners of
the bar's bottom face, which handles slopes. The fourth covers the bar's ends:
they lie over ground the kinect never saw, so we assume that ground can rise
by 0.3 m per metre of distance from the nearest observed point.

Adding a 30 cm margin to this ground height gives the target height for the
tool's bottom. A proportional controller, `vz = gain × (target − z)`, moves
the tool toward it. A feed-forward term makes the tool climb at least as fast
as the target rises. The vertical speed is limited to 1.0 m/s
up and 0.5 m/s down, so the arm climbs fast and descends slowly. The node only
adds this vertical command to the reach command coming from 2a or the
joystick.

### Results

Circling the hill, the tool was in contact 48 % of the time without control
and only 2 % with the keeper, never deeper than 3 cm. The main limitation is
the kinect's narrow view compared with the bar's length.

## Objective 3: Truck follows the shore

### Data collection

A human drives along the shore and we record cabin-camera images with the
steering command: turn left, go straight, or turn right. An image is saved
only when the truck has moved or turned enough since the last one.

### Training

The same small CNN as in 2a is trained on these images.

### Driving and results

The truck drives at a constant 1 m/s, and the steering follows the difference
between the "left" and "right" probabilities. This avoids zig-zagging. The
model reaches 74 % validation accuracy.
