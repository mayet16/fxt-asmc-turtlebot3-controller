#!/usr/bin/env bash
# Experiments on the real TurtleBot3 Burger. See docs/real_robot.md first.
# The robot must be running its bringup, and `ros2 topic echo /odom` must work on this computer.
#
# Usage:  bash experiments/real.sh R0|R1|R2|R3|R4|R5
#   R0  step test (identify tau)        R1  circle, starts A-D, no disturbance
#   R2  circle + disturbance, FxT vs kinematic only
#   R3  figure-eight, no disturbance / disturbance FxT / disturbance kinematic only
#   R4  circle + disturbance, wrong tau (x3, /3)   (optional)
#   R5  FxT-ASMC vs C-ASMC, circle and figure-eight, start E
#
# Settings from the environment (export them before running):
#   TAU_V, TAU_W   tau identified in R0 (default: Gazebo values from config/fxt_params.yaml)
#   V_REF          reference speed [m/s] (default 0.15 from config/fxt_params.yaml). Each wheel is limited
#                  to 0.22 m/s and |v| + 0.08|w| must stay below it, so on the small circle (0.35 m) 0.15
#                  leaves little room for corrections: use 0.10 there
#   CMD_STAMPED    false if `ros2 topic info /cmd_vel` says geometry_msgs/msg/Twist (default true)
#   ARENA          small = the lab's 4 x 5 ft (1.22 x 1.52 m) arena: circle 0.35 m, eight 0.5 m, start marks
#                  closer to O (results/arena/arena_plan_small.png). Default: large (2.5 x 3.1 m)
#   SIZE           large arena only: circle radius / figure-eight half-width [m] (default 1.0; 0.75, 0.5)
#
# Before every run the script says where to put the robot (marks from results/arena/arena_plan.png)
# and waits: Enter = run, s = skip, q = quit. Ctrl+C during a run stops the robot and saves the log.
set -e
WHICH=${1:?usage: bash experiments/real.sh R0|R1|R2|R3|R4|R5}
CMD_STAMPED=${CMD_STAMPED:-true}
SIZE=${SIZE:-1.0}
ARENA=${ARENA:-large}
EXTRA=()
[[ -n $TAU_V ]] && EXTRA+=("tau_v:=$TAU_V")
[[ -n $TAU_W ]] && EXTRA+=("tau_w:=$TAU_W")
[[ -n $V_REF ]] && EXTRA+=("v_ref:=$V_REF")

declare -A START=(
  [A]="start_x:=-0.3 start_y:=0.1 start_yaw:=0.0"
  [B]="start_x:=-0.3 start_y:=0.4 start_yaw:=0.0"
  [C]="start_x:=0.3 start_y:=-0.4 start_yaw:=0.0"
  [D]="start_x:=0.0 start_y:=0.5 start_yaw:=0.7854"
  [E]="start_x:=-0.3 start_y:=0.3 start_yaw:=0.0"
)
declare -A WHERE=(
  [A]="30 cm behind O, 10 cm left of the x arrow, facing along the arrow"
  [B]="30 cm behind O, 40 cm left, facing along the arrow"
  [C]="30 cm ahead of O, 40 cm right, facing along the arrow"
  [D]="level with O, 50 cm left, turned 45° to the left of the arrow"
  [E]="30 cm behind O, 30 cm left, facing along the arrow"
)

if [[ $ARENA == small ]]; then   # checked in Gazebo: G_small_* runs, arena_plan_small.txt
  START=(
    [A]="start_x:=-0.15 start_y:=0.05 start_yaw:=0.0"
    [C]="start_x:=0.15 start_y:=-0.15 start_yaw:=0.0"
    [D]="start_x:=0.0 start_y:=0.2 start_yaw:=0.7854"
    [E]="start_x:=-0.15 start_y:=0.15 start_yaw:=0.0"
  )
  WHERE=(
    [A]="15 cm behind O, 5 cm left of the x arrow, facing along the arrow"
    [C]="15 cm ahead of O, 15 cm right, facing along the arrow"
    [D]="level with O, 20 cm left, turned 45° to the left of the arrow"
    [E]="15 cm behind O, 15 cm left, facing along the arrow"
  )
fi

ask() {  # ask <start letter or text> <run name>
  local where=${WHERE[$1]:-$1}
  echo
  echo "=== next run: $2"
  echo "    put the robot at: $where"
  read -r -p "    Enter = start, s = skip, q = quit > " ans
  [[ $ans == q ]] && exit 0
  [[ $ans == s ]] && return 1
  return 0
}

# run <start> <trajectory> <max_range> <run_name> [extra launch args...]
# Each run is one complete lap; the robot stops by itself at the end point.
run() {
  local s=$1 traj=$2 range=$3 name=$4; shift 4
  ask "$s" "$name" || return 0
  local size=$SIZE
  if [[ $ARENA == small ]]; then [[ $traj == circle ]] && size=0.35 || size=0.5; fi
  ros2 launch fxt_asmc_controller track.launch.py sim:=false cmd_stamped:=$CMD_STAMPED \
    trajectory:=$traj size:=$size max_range:=$range run_name:=$name \
    ${START[$s]} "${EXTRA[@]}" "$@" || true
}
cmp() { ros2 run fxt_asmc_controller compare_runs "$@" || true; }

# safety radius scales with the trajectory size (arena_plan.txt: 2.8 m circle, 1.7 m eight at size 1)
RC=$(python3 -c "print(round(2.8*$SIZE+0.3,1))")
RE=$(python3 -c "print(round(1.7*$SIZE+0.3,1))")
if [[ $ARENA == small ]]; then RC=1.0; RE=0.9; fi    # arena_plan_small.txt

case $WHICH in
R0)
  if ask "anywhere with 1 m free AHEAD of the robot and room to turn on the spot" R0_step_test; then
    ros2 run fxt_asmc_controller step_test --ros-args -p cmd_stamped:=$CMD_STAMPED \
      -p out_dir:="$PWD/results/R0_step_test"
    echo "Now: export TAU_V=<tau_v> TAU_W=<tau_w>   (printed above), then run R1."
  fi ;;
R1)
  if [[ $ARENA == small ]]; then
    for s in A C D E; do run $s circle $RC R1_$s; done
    cmp R1_compare "R1_A:A (-0.15, 0.05, 0)" "R1_C:C (0.15, -0.15, 0)" "R1_D:D (0, 0.2, π/4)" "R1_E:E (-0.15, 0.15, 0)"
  else
    for s in A B C D; do run $s circle $RC R1_$s; done
    cmp R1_compare "R1_A:A (-0.3, 0.1, 0)" "R1_B:B (-0.3, 0.4, 0)" "R1_C:C (0.3, -0.4, 0)" "R1_D:D (0, 0.5, π/4)"
  fi ;;
R2)
  run A circle $RC R2_fxt disturbance:=true
  run A circle $RC R2_kin disturbance:=true inner_loop:=false
  cmp R2_compare "R2_fxt:FxT-ASMC" "R2_kin:kinematic only" ;;
R3)
  run A eight $RE R3_eight
  run A eight $RE R3_eight_dist_fxt disturbance:=true
  run A eight $RE R3_eight_dist_kin disturbance:=true inner_loop:=false
  cmp R3_compare "R3_eight_dist_fxt:FxT-ASMC" "R3_eight_dist_kin:kinematic only" ;;
R4)
  T_V=${TAU_V:-0.13}; T_W=${TAU_W:-0.05}
  run A circle $RC R4_tau_x3 disturbance:=true \
    tau_v:=$(python3 -c "print(3*$T_V)") tau_w:=$(python3 -c "print(3*$T_W)")
  run A circle $RC R4_tau_div3 disturbance:=true \
    tau_v:=$(python3 -c "print($T_V/3)") tau_w:=$(python3 -c "print($T_W/3)")
  cmp R4_compare "R2_fxt:τ identified" "R4_tau_x3:τ ×3" "R4_tau_div3:τ ÷3" "R2_kin:kinematic only" ;;
R5)
  run E circle $RC R5_circle_fxt disturbance:=true
  run E circle $RC R5_circle_casmc disturbance:=true inner_controller:=casmc
  cmp R5_circle_compare "R5_circle_fxt:FxT-ASMC" "R5_circle_casmc:C-ASMC (λ=10, β=0.5)"
  run E eight $RE R5_eight_fxt disturbance:=true
  run E eight $RE R5_eight_casmc disturbance:=true inner_controller:=casmc
  cmp R5_eight_compare "R5_eight_fxt:FxT-ASMC" "R5_eight_casmc:C-ASMC (λ=10, β=0.5)" ;;
*) echo "unknown scenario $WHICH"; exit 1 ;;
esac
