# Experiments on the real TurtleBot3 Burger

Nothing on the robot is modified: no firmware change, no Dynamixel setting. The controller runs on a computer on the robot's network. It only reads `/odom` and publishes `/cmd_vel`, exactly like teleoperation.

## 1. Setup

On the computer that talks to the robot (ROS 2 Humble or Jazzy, numpy, matplotlib), build the package in its own workspace (see the README). Then, in every terminal:

```bash
source /opt/ros/<distro>/setup.bash
source ~/fxt_ws/install/setup.bash
export ROS_DOMAIN_ID=<robot's domain id>
cd ~/fxt_ws/src/fxt_asmc_controller
```

Start the robot with its normal bringup, on the robot:

```bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_bringup robot.launch.py
```

No simulation may run on the same `ROS_DOMAIN_ID`.

## 2. Interface checks

| Check | Command | Expected |
|---|---|---|
| Connection | `ros2 daemon stop; ros2 topic list` | `/odom` and `/cmd_vel` present |
| Odometry data | `ros2 topic hz /odom` | 20–100 Hz |
| Command type | `ros2 topic info /cmd_vel` | `TwistStamped`: nothing to do. `Twist`: `export CMD_STAMPED=false` |
| Battery | `ros2 topic echo --once /battery_state --field voltage` | above 11.0 V |

## 3. Arena

The reference exists only in the odometry frame. To put it on a known patch of floor, tape a point **O** (the reference start) with an arrow along the reference's initial heading, and before each run place the robot at its start mark relative to O. The robot centre is the middle of the wheel axle.

Small arena (`ARENA=small`, the lab arena of 1.40 × 1.70 m): circle of radius 0.45 m (its centre 45 cm to the left of O), figure-eight of size 0.65 m (1.3 × 0.65 m). The arrow at O is parallel to the long walls and O is 85 cm from a short wall; from the right-hand long wall it is 30 cm for the circle and 70 cm (the middle) for the figure-eight. The script prints where O goes before every run. Start marks:

| Mark | Position from O | Heading |
|---|---|---|
| A | 15 cm behind, 5 cm left | along the arrow |
| B | 15 cm behind, 15 cm left | along the arrow |
| C | level with O, 20 cm left | 45° to the left |
| D | 15 cm ahead, 15 cm right | along the arrow |

![Small arena layout](figures/arena_plan_small.png)

The layout for a large room (circle 1 m, figure-eight 2 × 1 m, `ARENA=large`) is in `figures/arena_plan_large.png`.

## 4. Experiments

`experiments/real.sh` runs each scenario. Before every run it says where to place the robot and waits (Enter = run, s = skip, q = quit).

| Step | Command | Content |
|---|---|---|
| R0 | `bash experiments/real.sh R0` | step test: identifies τ_v, τ_ω; then `export TAU_V=… TAU_W=…` |
| R1 | `bash experiments/real.sh R1` | circle from several start marks, no disturbance |
| R2 | `bash experiments/real.sh R2` | circle with disturbance: FxT-ASMC vs kinematic only |
| R3 | `bash experiments/real.sh R3` | figure-eight: clean, then disturbed FxT-ASMC and kinematic only |

Each run is one complete lap of the reference; the robot stops by itself at the end point. Environment variables read by the script: `TAU_V`, `TAU_W`, `V_REF` (reference speed; 0.10 m/s on the small arena keeps the wheels below their 0.22 m/s limit, see `design.md` section 5), `W_STEP` (size of the d_ω disturbance in rad/s, default 1.5; noise W_STEP/6), `CMD_STAMPED`, `ARENA` (`small` or `large`), `SIZE` (large arena only). Results go to `results/R*/`, with the same figures and `comparison.txt` as in simulation.

## 5. Safety

- **Ctrl+C** in the run terminal stops the robot, and the run is still saved.
- The controller stops the robot if it moves further than `max_range` from its start, or if `/odom` stops arriving for 0.5 s (it continues when odometry comes back).
- Every command is limited to what the wheels can execute (see `design.md`, section 5).
- Manual stop from any terminal:
  ```bash
  ros2 topic pub --once /cmd_vel geometry_msgs/msg/TwistStamped "{}"     # or geometry_msgs/msg/Twist
  ```

## 6. Recording

- Film each run from above. Odometry cannot see wheel slip, so the video is the independent check.
- After some runs, measure where the robot actually stopped relative to O, and compare it with the last pose in `log.csv` (odometry drift).
- Note the floor type, the battery voltage, the `/odom` rate and anything unusual.

## 7. Differences from simulation

- The real speed loop is slower and noisier than Gazebo's, and odometry is noisier. Errors are expected in centimetres rather than millimetres.
- The errors are computed from odometry. They show how well the controller tracks its own measurement, not the absolute position; the video and the tape measurements are the ground truth.
