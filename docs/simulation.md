# Running in simulation (Gazebo)

Tested with ROS 2 Jazzy and Gazebo Harmonic, using the `turtlebot3_gazebo` package. Build the package first (see the README), and source the workspace in every new terminal:

```bash
source ~/fxt_ws/install/setup.bash
```

## 1. Start Gazebo with the Burger

```bash
ros2 launch fxt_asmc_controller sim.launch.py              # with the Gazebo window
ros2 launch fxt_asmc_controller sim.launch.py gui:=false   # headless
ros2 launch fxt_asmc_controller sim.launch.py rviz:=true   # with RViz (config/fxt.rviz)
```

In this setup `/cmd_vel` is `geometry_msgs/TwistStamped`. For manual driving use `ros2 run turtlebot3_teleop teleop_keyboard`.

## 2. One tracking run

In a second terminal, from the package folder (results are written to `results/<run_name>/`):

```bash
ros2 launch fxt_asmc_controller track.launch.py run_name:=my_test
```

The robot starts at an offset from the reference (`start_x`, `start_y`, `start_yaw`), converges onto the path and stops after `duration` seconds. In RViz the reference is the thick blue line and the robot path the thin red line. The run writes `log.csv`, `summary.txt` and the figures `trajectory.png`, `posture_errors.png`, `velocity_errors.png`, `commands.png` and `adaptive_gains.png`.

Gazebo can stay open between runs. The reference is placed relative to the robot's pose at the start of each run, so successive runs appear at different places in RViz. The saved figures are drawn in the reference frame and are directly comparable.

### Launch arguments
Any argument left out takes its value from `config/fxt_params.yaml`.

| Argument | Meaning |
|---|---|
| `trajectory` | `circle` or `eight` |
| `size` | circle radius / figure-eight half-width [m] |
| `duration` | length of the run [s] |
| `start_x`, `start_y`, `start_yaw` | robot start pose relative to the reference start |
| `disturbance:=true` | insert the disturbance injector between the controller and the robot |
| `inner_loop:=false` | kinematic controller only (baseline) |
| `inner_controller:=casmc` | C-ASMC instead of FxT-ASMC (baseline) |
| `tau_v`, `tau_w` | speed-loop time constants used by the controller's model |
| `v_step`, `v_noise`, `v_on`, `w_step`, `w_noise`, `w_on` | disturbance size and switch-on time |
| `sim:=false`, `max_range`, `cmd_stamped` | real-robot options (see `real_robot.md`) |

Examples:

```bash
ros2 launch fxt_asmc_controller track.launch.py start_x:=0.3 start_y:=-0.4 run_name:=start_c
ros2 launch fxt_asmc_controller track.launch.py trajectory:=eight duration:=70.0 run_name:=eight
ros2 launch fxt_asmc_controller track.launch.py disturbance:=true run_name:=dist_fxt
ros2 launch fxt_asmc_controller track.launch.py disturbance:=true inner_loop:=false run_name:=dist_kin
ros2 run fxt_asmc_controller compare_runs dist_compare dist_fxt:FxT-ASMC dist_kin:"kinematic only"
```

`compare_runs` overlays several runs and writes `comparison.txt` with the RMS and maximum errors per time window and the convergence times.

## 3. The disturbance

`disturbance:=true` inserts the node `disturbance` between the controller and the robot:

```
controller ──cmd_vel_raw──► [ + d(t), limit ] ──cmd_vel──► robot
d_v(t) = v_step + v_noise·U(−1, 1)   for t ≥ v_on    (default 0.03 ± 0.01 m/s from 10 s)
d_ω(t) = w_step + w_noise·U(−1, 1)   for t ≥ w_on    (default 0.3 ± 0.1 rad/s from 20 s)
```

The controller does not know d(t). It represents an actuator bias plus noise (unequal motors, a slope, wheel slip). This is the `/cmd_vel` equivalent of the paper's Scenario 2.

## 4. Experiment scripts

With Gazebo running:

```bash
bash experiments/sim.sh all        # or S1, S2, S3, S4, S5   (about 25 min for all)
```

| Scenario | Question | Runs |
|---|---|---|
| S1 | convergence from different start poses | circle, 6 starts |
| S2 | disturbance rejection | circle, FxT-ASMC vs kinematic only |
| S3 | harder path (curvature changes sign) | figure-eight, without and with disturbance |
| S4 | wrong plant model in the controller | τ ×3 and τ ÷3 |
| S5 | comparison with the classical C-ASMC | circle and figure-eight |

## 5. Offline scripts (no ROS)

| Command | Purpose | Output |
|---|---|---|
| `python3 offline/paper_sim.py` | reproduce the paper's simulations with its voltage model | `results/paper_sim/` |
| `python3 offline/burger_sim.py` | Burger model (first-order speed loop, 30 Hz, limits); gain tuning | `results/burger_sim/` |
| `python3 offline/casmc_compare.py` | retune C-ASMC with the same procedure, compare under disturbance | `results/burger_sim/` |
| `python3 offline/arena_plan.py [small]` | floor layout for the real-robot runs | `results/arena/` |

## 6. Speed-loop identification

```bash
ros2 run fxt_asmc_controller step_test --ros-args -p use_sim_time:=true
```

It sends a step on v and then on ω, and prints τ_v and τ_ω (63 % rise time). In Gazebo: τ_v ≈ 0.13 s, τ_ω ≈ 0.05 s.
