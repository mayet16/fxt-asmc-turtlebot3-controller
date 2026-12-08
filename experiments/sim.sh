#!/usr/bin/env bash
# Simulation experiments S1-S3. Gazebo must already be running:
#     ros2 launch fxt_asmc_controller sim.launch.py rviz:=true
# Usage:  bash experiments/sim.sh [S1|S2|S3|all]
# Each run writes results/<run_name>/, each scenario a comparison folder results/<S>_compare/.
set -e
WHICH=${1:-all}
# Same layout as the real robot (experiments/real.sh, ARENA=small): circle radius 0.45 m,
# figure-eight 0.65 m, 0.10 m/s, start marks A-D relative to the reference start O.
LAB="v_ref:=0.10"
C="trajectory:=circle size:=0.45 $LAB"
E="trajectory:=eight size:=0.65 $LAB"
A="start_x:=-0.15 start_y:=0.05 start_yaw:=0.0"
run() { ros2 launch fxt_asmc_controller track.launch.py "$@"; }
cmp() { ros2 run fxt_asmc_controller compare_runs "$@"; }

if [[ $WHICH == S1 || $WHICH == all ]]; then
  # S1: convergence from the start marks A-D (paper Sec. 4.1 and Sec. 5.2), no disturbance
  run $C $A run_name:=S1_A
  run $C start_x:=-0.15 start_y:=0.15 start_yaw:=0.0    run_name:=S1_B
  run $C start_x:=0.0   start_y:=0.2  start_yaw:=0.7854 run_name:=S1_C
  run $C start_x:=0.15  start_y:=-0.15 start_yaw:=0.0   run_name:=S1_D
  cmp S1_compare "S1_A:A (-0.15, 0.05, 0)" "S1_B:B (-0.15, 0.15, 0)" "S1_C:C (0, 0.2, π/4)" "S1_D:D (0.15, -0.15, 0)"
fi

if [[ $WHICH == S2 || $WHICH == all ]]; then
  # S2: disturbance rejection on the circle, FxT-ASMC vs the kinematic controller alone
  run $C $A disturbance:=true run_name:=S2_fxt
  run $C $A disturbance:=true inner_loop:=false run_name:=S2_kin
  cmp S2_compare "S2_fxt:FxT-ASMC" "S2_kin:kinematic only"
fi

if [[ $WHICH == S3 || $WHICH == all ]]; then
  # S3: figure-eight (curvature changes sign), without and with the disturbance
  run $E $A run_name:=S3_eight
  run $E $A disturbance:=true run_name:=S3_eight_dist_fxt
  run $E $A disturbance:=true inner_loop:=false run_name:=S3_eight_dist_kin
  cmp S3_compare "S3_eight_dist_fxt:FxT-ASMC" "S3_eight_dist_kin:kinematic only"
fi
