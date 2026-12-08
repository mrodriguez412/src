#!/usr/bin/env bash
# Final Project: start every node of the robot stack in one go.
#
# Before running: start the Zenoh router (ros2 run rmw_zenoh_cpp rmw_zenohd),
# open treasure_search.ttt in CoppeliaSim and press Play.
#
#   ./run_all.sh                 start everything (Ctrl+C stops everything)
#   ./run_all.sh auto            start everything, deploy the tool, and hand the arm
#                                and the truck to the networks (fully autonomous)
#   ./run_all.sh stop           stop everything started by run_all.sh (from another terminal)
#   ./run_all.sh arm deploy      put the tool in its working pose (no joystick needed)
#   ./run_all.sh arm auto        hand the arm to the networks (2a sideways + 2b height)
#   ./run_all.sh arm manual      give the arm back to the joystick
#   ./run_all.sh truck auto      hand the truck to the shore-following network (objective 3)
#   ./run_all.sh truck manual    give the truck back to the joystick
#   ./run_all.sh keyboard        drive the truck from this terminal (i/u/o/k keys)
#
# What gets started (logs in ~/.ros/run_all/<date>/):
#   robot     vsv_teleop: joystick, muxes, truck driver, arm IK, arm teleop
#   detector  treasure_detector (objective 1) + ground-truth evaluation
#   arm       shore_follower_arm network (2a) -> height_keeper (2b) -> arm mux
#   truck     shore_follower_drive_base network (objective 3) -> truck mux
#
# Settings (environment variables, defaults in brackets):
#   DEPLOY_BUTTON [2] PARK_BUTTON [1] MOVE_BUTTON [3]   joystick buttons (QIXIONG pad)
#   ARM_MODEL     objective 2a checkpoint
#   TRUCK_MODEL   objective 3 checkpoint
#   CLEARANCE [0.30]  gap between the tool bottom and the ground (m)
#   REACH_BIAS [0.2]  extra outward arm speed (m/s): the tool sits further out than the line
#   START_DETECTOR [1] START_ARM [1] START_TRUCK [1] START_RVIZ [0]   set 0/1 to skip/add parts
# Example: START_TRUCK=0 CLEARANCE=0.4 ./run_all.sh

FP="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"   # .../src/FinalProject
WS_SRC="$(dirname "$FP")"                             # .../src

DEPLOY_BUTTON="${DEPLOY_BUTTON:-2}"
PARK_BUTTON="${PARK_BUTTON:-1}"
MOVE_BUTTON="${MOVE_BUTTON:-3}"
ARM_MODEL="${ARM_MODEL:-$FP/Recorded_data_arm/output_small/models/model_ce_ep26_val62.pt}"
TRUCK_MODEL="${TRUCK_MODEL:-$FP/Recorded_data_shore/output/models/model_ce_ep23_val74.pt}"
CLEARANCE="${CLEARANCE:-0.30}"
REACH_BIAS="${REACH_BIAS:-0.5}"
START_DETECTOR="${START_DETECTOR:-1}"
START_ARM="${START_ARM:-1}"
START_TRUCK="${START_TRUCK:-1}"
START_RVIZ="${START_RVIZ:-0}"
AUTO=0
PID_FILE="${PID_FILE:-/tmp/run_all_${USER}.pids}"

# ROS setup scripts reference unset variables: source them before `set -u`
source /opt/ros/kilted/setup.bash
source "$WS_SRC/install/setup.bash"
set -u

say()  { echo -e "\e[1;34m[run_all]\e[0m $*"; }
warn() { echo -e "\e[1;33m[run_all]\e[0m $*"; }
die()  { echo -e "\e[1;31m[run_all]\e[0m $*"; exit 1; }

mux() {  # mux <arm|base> <topic>
    # capture first: piping into `grep -q` closes the pipe early and ros2 dies with BrokenPipeError
    local out
    out=$(timeout 15 ros2 service call "/$1_mux/select" topic_tools_interfaces/srv/MuxSelect "{topic: $2}" 2>&1)
    grep -q "success=True" <<< "$out" && return 0
    warn "no answer from /$1_mux (is the robot stack running?)"; return 1
}

arm_deploy() {  # same pose as the joystick's deploy button (teleop_geom "Ready")
    timeout 15 ros2 topic pub --once -w 1 /arm_ik/tool_orientation std_msgs/msg/Float32 "{data: -1.5708}" > /dev/null \
        && timeout 15 ros2 topic pub --once -w 1 /arm_ik/position geometry_msgs/msg/Point "{x: 2.0, y: 0.0, z: -0.5}" > /dev/null \
        && say "tool deploying" || { warn "could not reach /arm_ik"; return 1; }
}
arm_auto()     { mux arm /arm_mux/autoCommand      && say "arm: networks (2a sideways + 2b height)"; }
arm_manual()   { mux arm /teleop_arm/twistCommand  && say "arm: joystick"; }
truck_auto()   { mux base /base_mux/autoCommand    && say "truck: network (objective 3)"; }
truck_manual() { mux base /teleop_base/twistCommand && say "truck: joystick"; }

stop_all() {
    [ -f "$PID_FILE" ] || { say "nothing to stop"; return; }
    say "stopping..."
    while read -r pid name; do
        kill -INT -- "-$pid" 2>/dev/null && say "  $name"
    done < "$PID_FILE"
    for _ in $(seq 1 20); do
        alive=0
        while read -r pid _; do kill -0 -- "-$pid" 2>/dev/null && alive=1; done < "$PID_FILE"
        [ $alive = 0 ] && break
        sleep 0.5
    done
    while read -r pid _; do kill -KILL -- "-$pid" 2>/dev/null; done < "$PID_FILE"
    rm -f "$PID_FILE"
    say "all stopped"
}

# ---------------------------------------------------------------- subcommands
case "${1:-start}" in
    stop) stop_all; exit 0 ;;
    arm)
        case "${2:-}" in
            deploy) arm_deploy ;;
            auto)   arm_auto ;;
            manual) arm_manual ;;
            *) die "usage: $0 arm deploy|auto|manual" ;;
        esac
        exit $? ;;
    truck)
        case "${2:-}" in
            auto)   truck_auto ;;
            manual) truck_manual ;;
            *) die "usage: $0 truck auto|manual" ;;
        esac
        exit $? ;;
    keyboard)
        pgrep -f "lib/shore_follower_drive_base/shore_follower_drive_node" > /dev/null \
            && warn "the objective 3 network also publishes truck commands: start with START_TRUCK=0 to drive by keyboard"
        mux base /base_mux/autoCommand || exit 1
        say "keys: i forward, u/o forward + turn, k stop (avoid q z w x e c: they crash the node)"
        exec ros2 run keyboard_teleop keyboard_teleop_node --ros-args -r /vrep/twistCommand:=/base_mux/autoCommand ;;
    start) ;;
    auto|--auto) AUTO=1 ;;
    *) sed -n '2,/^[^#]/p' "$0" | grep '^#'; exit 1 ;;
esac

# ---------------------------------------------------------------- checks
pgrep -x rmw_zenohd > /dev/null || die "no Zenoh router: run 'ros2 run rmw_zenoh_cpp rmw_zenohd' first"
[ -f "$PID_FILE" ] && die "already running (pid file $PID_FILE). Run '$0 stop' first."
if timeout 10 ros2 node list 2>/dev/null | grep -qx "/arm_ik"; then
    die "a robot stack is already running (/arm_ik exists). Stop it first: two stacks fight over the arm."
fi
[ "$START_ARM" = 1 ] && [ ! -f "$ARM_MODEL" ] && die "arm model not found: $ARM_MODEL"
[ "$START_TRUCK" = 1 ] && [ ! -f "$TRUCK_MODEL" ] && die "truck model not found: $TRUCK_MODEL"

say "waiting for the simulation (open treasure_search.ttt and press Play)..."
for i in $(seq 1 60); do
    timeout 8 ros2 topic list 2>/dev/null | grep -qx "/vrep/metalDetector" && break
    [ "$i" = 60 ] && die "no /vrep topics after 2 minutes: is the simulation playing?"
    sleep 2
done
say "simulation is running"

LOG_DIR="$HOME/.ros/run_all/$(date +%Y-%m-%d_%H-%M-%S)"
mkdir -p "$LOG_DIR"
: > "$PID_FILE"
trap 'echo; stop_all; exit 0' INT TERM

start() {  # start <name> <command...>: own process group, output to the log dir
    setsid "${@:2}" > "$LOG_DIR/$1.log" 2>&1 < /dev/null &
    echo "$! $1" >> "$PID_FILE"
    say "started $1 (log: $LOG_DIR/$1.log)"
}

wait_for() {  # wait_for <log name> <seconds> <pattern>...
    local log="$LOG_DIR/$1.log" t="$2"; shift 2
    for _ in $(seq 1 "$t"); do
        local ok=1
        for pat in "$@"; do grep -q "$pat" "$log" || ok=0; done
        [ $ok = 1 ] && return 0
        grep -q "process has died" "$log" && return 1
        sleep 1
    done
    return 1
}

# ---------------------------------------------------------------- start
start robot ros2 launch vsv_teleop vsv_teleop.launch.py \
    deploy_button:="$DEPLOY_BUTTON" park_button:="$PARK_BUTTON" arm_move_button:="$MOVE_BUTTON"
if ! wait_for robot 90 "VSV Driver: We're ready" "Creating kinematic solver"; then
    warn "robot drivers not ready, see $LOG_DIR/robot.log"
    stop_all; exit 1
fi
say "robot ready"

[ "$START_DETECTOR" = 1 ] && start detector ros2 launch treasure_detector treasure_detector.launch.py

[ "$START_ARM" = 1 ] && start arm ros2 launch tool_height_control arm_auto.launch.py \
    model:="$ARM_MODEL" clearance:="$CLEARANCE" reach_bias:="$REACH_BIAS"

if [ "$START_TRUCK" = 1 ]; then
    # objective 3 network on its own: the teammate's start.launch.py also starts
    # a second copy of vsv_teleop, which would fight with the one above
    cat > "$LOG_DIR/truck_params.yaml" <<EOF
shore_follower_drive:
  ros__parameters:
    "~/model": "$TRUCK_MODEL"
    "~/regression": false
    "~/linear_vel": 1.0
    "~/twist_factor": 0.2
    "~/dropout": 0.5
EOF
    start truck ros2 run shore_follower_drive_base shore_follower_drive_node --ros-args \
        -r __node:=shore_follower_drive --params-file "$LOG_DIR/truck_params.yaml" \
        -r '~/image:=/vrep/vision/image' -r '~/twist:=/base_mux/autoCommand'
fi

[ "$START_RVIZ" = 1 ] && start rviz rviz2

cat <<EOF

$(say "everything is up. Both muxes start on the joystick.")
  Arm:    deploy (button $DEPLOY_BUTTON) then move (button $MOVE_BUTTON), or without joystick: $0 arm deploy
          then hand it to the networks:   $0 arm auto      (back: $0 arm manual)
  Truck:  network (objective 3):          $0 truck auto    (back: $0 truck manual)
          or keyboard:                    $0 keyboard      (start with START_TRUCK=0)
  RViz:   fixed frame 'world', MarkerArray /treasure_detector/markers, Map /treasure_detector/heatmap
  Logs:   $LOG_DIR
  Ctrl+C here stops everything.

EOF

if [ "$AUTO" = 1 ]; then
    say "auto mode: waiting for the networks to load..."
    [ "$START_ARM" = 1 ] && { wait_for arm 90 "Loaded" || warn "arm network not loaded, see $LOG_DIR/arm.log"; }
    [ "$START_TRUCK" = 1 ] && { wait_for truck 90 "Model loaded" || warn "truck network not loaded, see $LOG_DIR/truck.log"; }
    if ls /dev/input/js* > /dev/null 2>&1; then
        warn "a joystick is connected: press MOVE (button $MOVE_BUTTON) once after the deploy, otherwise"
        warn "the joystick teleop keeps pulling the arm back to the deploy pose"
    fi
    arm_deploy && sleep 8          # the tool needs a few seconds to reach the working pose
    [ "$START_ARM" = 1 ] && arm_auto
    [ "$START_TRUCK" = 1 ] && truck_auto
    say "auto mode done: '$0 arm manual' / '$0 truck manual' to take back control"
fi

# stay in the foreground; report any node that dies
while true; do
    sleep 5
    [ -f "$PID_FILE" ] || { say "stopped from another terminal"; exit 0; }
    for f in "$LOG_DIR"/*.log; do
        if grep -q "process has died" "$f" && [ ! -f "$f.reported" ]; then
            warn "a process died in $(basename "$f"):"
            grep "process has died" "$f" | tail -1 | cut -c1-200
            touch "$f.reported"
        fi
    done
done
