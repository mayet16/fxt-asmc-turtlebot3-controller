#!/usr/bin/env bash
# Simulation experiments S1-S5. Gazebo must already be running:
#     ros2 launch fxt_asmc_controller sim.launch.py rviz:=true
# Usage:  bash experiments/sim.sh [S1|S2|S3|S4|S5|all]
# Each run writes results/<run_name>/, each scenario a comparison folder results/<S>_compare/.
set -e
WHICH=${1:-all}
run() { ros2 launch fxt_asmc_controller track.launch.py "$@"; }
cmp() { ros2 run fxt_asmc_controller compare_runs "$@"; }

if [[ $WHICH == S1 || $WHICH == all ]]; then
  # S1: convergence from 6 starting poses (paper Sec. 4.1 and Sec. 5.2), no disturbance
  run duration:=30.0 start_x:=-0.3 start_y:=0.1  start_yaw:=0.0    run_name:=S1_a
  run duration:=30.0 start_x:=-0.3 start_y:=0.4  start_yaw:=0.0    run_name:=S1_b
  run duration:=30.0 start_x:=0.3  start_y:=-0.4 start_yaw:=0.0    run_name:=S1_c
  run duration:=30.0 start_x:=0.0  start_y:=0.5  start_yaw:=0.7854 run_name:=S1_d
  run duration:=30.0 start_x:=0.5  start_y:=-0.5 start_yaw:=0.0    run_name:=S1_e
  run duration:=30.0 start_x:=-0.5 start_y:=1.0  start_yaw:=0.0    run_name:=S1_f
  cmp S1_compare "S1_a:(-0.3, 0.1, 0)" "S1_b:(-0.3, 0.4, 0)" "S1_c:(0.3, -0.4, 0)" \
                 "S1_d:(0, 0.5, π/4)" "S1_e:(0.5, -0.5, 0)" "S1_f:(-0.5, 1, 0)"
fi

if [[ $WHICH == S2 || $WHICH == all ]]; then
  # S2: disturbance rejection, FxT-ASMC vs. the kinematic controller alone (d_v from 10 s, d_ω from 20 s)
  run disturbance:=true run_name:=S2_fxt
  run disturbance:=true inner_loop:=false run_name:=S2_kin
  cmp S2_compare "S2_fxt:FxT-ASMC" "S2_kin:kinematic only"
fi

if [[ $WHICH == S3 || $WHICH == all ]]; then
  # S3: figure-eight (size 1 m, peak speed 0.15 m/s, period ~59 s)
  run trajectory:=eight duration:=70.0 run_name:=S3_eight
  run trajectory:=eight duration:=70.0 disturbance:=true run_name:=S3_eight_dist_fxt
  run trajectory:=eight duration:=70.0 disturbance:=true inner_loop:=false run_name:=S3_eight_dist_kin
  cmp S3_compare "S3_eight_dist_fxt:FxT-ASMC" "S3_eight_dist_kin:kinematic only"
fi

if [[ $WHICH == S4 || $WHICH == all ]]; then
  # S4: wrong speed-loop model in the controller (true ≈ 0.13 / 0.05 s), same disturbances as S2
  run disturbance:=true run_name:=S4_tau_nominal
  run disturbance:=true tau_v:=0.4  tau_w:=0.15  run_name:=S4_tau_x3
  run disturbance:=true tau_v:=0.04 tau_w:=0.015 run_name:=S4_tau_div3
  run disturbance:=true inner_loop:=false run_name:=S4_kinematic_only
  cmp S4_compare "S4_tau_nominal:τ nominal (0.13, 0.05)" "S4_tau_x3:τ ×3 (0.4, 0.15)" \
                 "S4_tau_div3:τ ÷3 (0.04, 0.015)" "S4_kinematic_only:kinematic only"
fi

if [[ $WHICH == S5 || $WHICH == all ]]; then
  # S5: FxT-ASMC vs. classical C-ASMC (Eq. 33-35), paper Sec. 5.3: start (-0.3, 0.3, 0),
  # circle and figure-eight, same disturbances as S2. C-ASMC retuned (λ=10, β=0.5) and with paper gains.
  run disturbance:=true start_y:=0.3 run_name:=S5_circle_fxt
  run disturbance:=true start_y:=0.3 inner_controller:=casmc run_name:=S5_circle_casmc
  run disturbance:=true start_y:=0.3 inner_controller:=casmc casmc_lam:=60.0 casmc_beta:=20.0 run_name:=S5_circle_casmc_paper
  cmp S5_circle_compare "S5_circle_fxt:FxT-ASMC" "S5_circle_casmc:C-ASMC (λ=10, β=0.5)" \
                        "S5_circle_casmc_paper:C-ASMC paper gains (λ=60, β=20)"
  run trajectory:=eight duration:=70.0 disturbance:=true start_y:=0.3 run_name:=S5_eight_fxt
  run trajectory:=eight duration:=70.0 disturbance:=true start_y:=0.3 inner_controller:=casmc run_name:=S5_eight_casmc
  cmp S5_eight_compare "S5_eight_fxt:FxT-ASMC" "S5_eight_casmc:C-ASMC (λ=10, β=0.5)"
fi
