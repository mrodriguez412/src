# vsv_teleop

The full robot launch for the VSV truck. It replaces
`vrep_vsv_driver/vsv_geom_mux.launch.py` and adds two things:

- **car-like steering** (`car_teleop`): the stick sets the curvature, not a
  turn rate;
- **configurable axes and buttons**, because our gamepad differs from the
  course joystick.

## Why a new steering node

`vsv_driver` clamps the turning radius `v / ω` to 5 m. The course teleop
maps the stick to a turn rate `ω`, so any steering above ~20 % already gives
full lock.

`car_teleop` maps the stick like a steering wheel:

```
v     = max_speed * shape(stick_y)        (rate limited: max_accel)
kappa = shape(stick_x) / min_radius        (rate limited: max_steer_rate)
w     = v * kappa
```

Half stick is half lock at any speed, and reversing steers like a car.
`shape` adds a dead zone and an expo curve for fine control near the centre.
If the joystick stops publishing for `timeout`, the truck brakes.

## Launch

```bash
ros2 launch vsv_teleop vsv_teleop.launch.py deploy_button:=2 park_button:=1 arm_move_button:=3
```

Start the simulation first: `vsv_driver` and `arm_ik` give up after 60 s
without TF. `run_all.sh` starts this launch for you.

It starts:

- `joy`
- `car_teleop` (as `teleop_base`)
- `teleop_geom` (arm)
- both muxes and their button nodes
- `vsv_arm_ik`, `vsv_arm`, `vsv_driver`

| Argument | Default | Meaning |
|---|---|---|
| `max_speed` | 1.5 | truck speed at full stick [m/s] |
| `invert_steer` | false | flip the steering direction |
| `arm_reach_axis` | 2 | axis for the arm reach (IK `linear.x`, in/out) |
| `arm_vertical_axis` | 3 | axis for the arm height (IK `linear.z`) |
| `arm_along_axis` | 15 | axis for sliding along the truck (IK `linear.y`); 15 = always 0 (off) |
| `arm_velocity` | 0.9 | arm speed at full stick [m/s] |
| `arm_max_velocity` | 1.0 | arm IK speed cap [m/s] |
| `deploy_button` / `park_button` / `arm_move_button` | 0 / 1 / 2 | arm modes (our QIXIONG pad: 2 / 1 / 3) |
| `base_joy_button` / `base_auto_button` | 99 / 99 | truck mux buttons; 99 = disabled |
| `arm_joy_button` / `arm_auto_button` | 99 / 99 | arm mux buttons; 99 = disabled |

The mux buttons are disabled by default: on our pad, buttons 4–7 are easy to
hit by accident, and they silently hand control to a topic nobody publishes.
Switch the muxes with `run_all.sh arm|truck auto|manual` or
`ros2 service call /<arm|base>_mux/select ...` instead.

## Controls

- **Left stick:** truck speed and steering.
- **Right stick, left/right:** arm reach. **Up/down:** arm height.
- **Deploy:** working pose. **Park:** tool on the truck. **Move:** arm
  velocity mode. The right stick only works after **move**.

Check the axis and button numbers of your pad with
`ros2 topic echo /joy --field axes` (or `--field buttons`).
