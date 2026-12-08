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

The robot starts at an offset from the reference (`start_x`, `start_y`, `start_yaw`) and converges onto the path. The reference is **one complete lap**: it starts from rest, speeds up smoothly over `ramp_time` (2 s), runs once round the closed path, slows down to rest at its start point, and stays there. As soon as the robot has reached that end point (within 2 cm and 0.05 rad), the run stops; if it does not get there, the run stops `settle_time` (2 s) after the end of the reference. `summary.txt` records how the run ended and the final error to the end point. In RViz the reference is the thick blue line and the robot path the thin red line. The run writes `log.csv`, `summary.txt` and the figures `trajectory.png`, `posture_errors.png`, `velocity_errors.png`, `commands.png` and `adaptive_gains.png`.

Gazebo can stay open between runs. The reference is placed relative to the robot's pose at the start of each run, so successive runs appear at different places in RViz. The saved figures are drawn in the reference frame and are directly comparable.

### Launch arguments
Any argument left out takes its value from `config/fxt_params.yaml`.

| Argument | Meaning |
|---|---|
| `trajectory` | `circle` or `eight` |
| `size` | circle radius / figure-eight half-width [m] |
| `start_x`, `start_y`, `start_yaw` | robot start pose relative to the reference start |
| `disturbance:=true` | insert the disturbance injector between the controller and the robot |
| `inner_loop:=false` | kinematic controller only (baseline) |
| `tau_v`, `tau_w` | speed-loop time constants used by the controller's model |
| `v_step`, `v_noise`, `w_step`, `w_noise` | disturbance size |
| `v_on_frac`, `v_off_frac`, `w_on_frac`, `w_off_frac` | disturbance windows, as fractions of the lap (default v 0.30–0.45, ω 0.50–0.75) |
| `sim:=false`, `max_range`, `cmd_stamped` | real-robot options (see `real_robot.md`) |

Examples:

```bash
ros2 launch fxt_asmc_controller track.launch.py start_x:=0.3 start_y:=-0.4 run_name:=start_d
ros2 launch fxt_asmc_controller track.launch.py trajectory:=eight run_name:=eight
ros2 launch fxt_asmc_controller track.launch.py disturbance:=true run_name:=dist_fxt
ros2 launch fxt_asmc_controller track.launch.py disturbance:=true inner_loop:=false run_name:=dist_kin
ros2 run fxt_asmc_controller compare_runs dist_compare dist_fxt:FxT-ASMC dist_kin:"kinematic only"
```

`compare_runs` overlays several runs and writes `comparison.txt` with the RMS and maximum errors per time window and the convergence times. The windows are split at the disturbance switch-on and switch-off times, which the controller writes to `summary.txt` (2 s after each switch are skipped as transient); a second table gives the disturbance response (see section 3).

## 3. The disturbance

`disturbance:=true` inserts the node `disturbance` between the controller and the robot:

```
controller ──cmd_vel_raw──► [ + d(t), limit ] ──cmd_vel──► robot
d_v(t) = v_step + v_noise·U(−1, 1)   for v_on ≤ t < v_off   (default 0.12 ± 0.015 m/s, 30–45 % of the lap)
d_ω(t) = w_step + w_noise·U(−1, 1)   for w_on ≤ t < w_off   (default 1.5 ± 0.25 rad/s, 50–75 % of the lap)
```

Each channel acts for a limited time. The size is chosen so that the disturbance visibly pushes the robot off the path (in Gazebo on the lab paths, FxT-ASMC about 2.4 cm by d_v and 6–8 cm by d_ω, the kinematic controller alone 12–40 cm), and the window is long enough for FxT-ASMC to bring the robot back on the path while the disturbance is still acting (2.4–8.8 s after the switch-on). A larger d_v would not push harder: at the switch-on the robot already receives v_ref + d_v = 0.22 m/s, its top speed. `compare_runs` reports this as the disturbance response: the peak distance from the path in each window and the time from which the robot stays within 1.2 cm (above the odometry noise of the real robot, about 1 cm on the figure-eight, and below the smallest push-off, about 2.4 cm). The noise is uniform, drawn anew at every control step (fixed seed, so runs are repeatable). The controller does not know d(t). It represents an actuator bias plus noise (unequal motors, a slope, wheel slip). This is the `/cmd_vel` equivalent of the paper's Scenario 2.

## 4. Experiment scripts

With Gazebo running:

```bash
bash experiments/sim.sh all        # or S1, S2, S3   (about 10 min for all)
```

| Scenario | Question | Runs |
|---|---|---|
| S1 | convergence from different start poses | circle, start marks A–D |
| S2 | disturbance rejection | circle, FxT-ASMC vs kinematic only |
| S3 | harder path (curvature changes sign) | figure-eight, without and with disturbance |

The scripts use the lab layout of the real robot (circle radius 0.45 m, figure-eight 0.65 m, 0.10 m/s, start marks A–D), so Gazebo and real-robot runs can be compared directly.

## 5. Speed-loop identification

```bash
ros2 run fxt_asmc_controller step_test --ros-args -p use_sim_time:=true
```

It sends a step on v and then on ω, and prints τ_v and τ_ω (63 % rise time). In Gazebo: τ_v ≈ 0.13 s, τ_ω ≈ 0.05 s.
