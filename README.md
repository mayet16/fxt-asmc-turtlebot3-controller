# FxT-ASMC trajectory tracking for the TurtleBot3 Burger

A ROS 2 implementation of the **fixed-time adaptive sliding mode controller (FxT-ASMC)** of Moudoud & Aissaoui (2024) for trajectory tracking with a differential-drive robot, tested in Gazebo and on a real TurtleBot3 Burger.

**Paper:** B. Moudoud and H. Aissaoui, *"Fixed-time adaptive sliding mode-based trajectory tracking control for Wheeled Mobile Robot: Theoretical development and real-time implementation"*, e-Prime: Advances in Electrical Engineering, Electronics and Energy, vol. 10, 100830, 2024.

**Problem statement.** Make a differential-drive robot follow a time-varying reference trajectory, starting away from it, while an unknown, time-limited disturbance acts on its velocity commands. The controller must be nonlinear (no linearisation of the robot model), track the reference, and be robust: the robot must be back on the path before the disturbance ends. It is tested in Gazebo and on a real TurtleBot3 Burger; no observer is needed, since the wheel odometry gives the pose and the velocities.

The controller is a cascade: a nonlinear kinematic controller turns the posture error into velocity references, and a fixed-time adaptive sliding mode inner loop makes the robot follow those velocities despite unknown disturbances. It runs through the robot's standard `/cmd_vel` interface; nothing on the robot is modified.

**Authors:** Mayet Bekele Sharew, M. Haroon Khan. M2 VIBOT, Sensor-based Control project, December 2026.

**Report:** [docs/report.pdf](docs/report.pdf) (full derivation, design choices and all results).

![R2 on the real robot: circle with disturbance](docs/figures/real_R2_trajectory.png)
*Real robot, circle with a time-limited disturbance. Blue: FxT-ASMC; red: the same controller without its inner loop (kinematic only). The reference is coloured where the speed disturbance d_v (orange) and the turn-rate disturbance d_ω (green) act; the side panels zoom on the largest FxT-ASMC push.*

## Results at a glance

| | FxT-ASMC | kinematic only |
|---|---|---|
| Convergence from 4 start poses (real robot) | within 2 cm after 4.2–5.2 s | – |
| Tracking error after convergence (real robot, circle) | 10.6–13.6 mm RMS | – |
| Pushed off by the disturbance (real robot) | 19–64 mm | 115–409 mm |
| Back within 1.2 cm before the disturbance ends | Gazebo: always. Real robot: d_v always; d_ω up to 0.6 rad/s | never |

## Contents

- [Method](#method)
- [Experiments](#experiments)
- [Results](#results)
- [Videos](#videos)
- [Conclusion](#conclusion)
- [Getting started](#getting-started)
- [Repository layout](#repository-layout)
- [Reference](#reference)

## Method

### Robot model

The Burger is a unicycle with pose $q = (x, y, \varphi)$, forward speed $v$ and turn rate $\omega$:

$$\dot x = v\cos\varphi, \qquad \dot y = v\sin\varphi, \qquad \dot\varphi = \omega$$

The tracking error $(e_x, e_y, e_\varphi)$ is the reference pose minus the robot pose, expressed in the robot frame.

### Control structure

```mermaid
flowchart LR
    R["reference<br/>q_d, v_d, ω_d"] --> O["outer loop<br/>kinematic law"]
    O -- "v_c, ω_c" --> I["inner loop<br/>FxT-ASMC"]
    I -- u --> S(("+"))
    D["disturbance<br/>d_v, d_ω"] --> S
    S -- "/cmd_vel" --> B["Burger<br/>speed loop"]
    B -- "measured v, ω (/odom)" --> I
    B -- "pose q (/odom)" --> O
```

**Outer loop** (Kanayama et al., Eq. 36 of the paper). From the posture error in the robot frame $(e_x, e_y, e_\varphi)$:

$$v_c = v_d\cos e_\varphi + k_x e_x, \qquad \omega_c = \omega_d + v_d k_y e_y + v_d k_\varphi \sin e_\varphi$$

**Inner loop: FxT-ASMC** (Eq. 11–16), per channel ($v$ and $\omega$), on the velocity error $e = v_c - v$:

$$\sigma = e + \Theta, \qquad \dot\Theta = \lambda_1 H(e) + \lambda_2\,|e|^{\beta}\mathrm{sgn}(e)$$

$$u = g_0^{-1}\left[\dot v_c + \dot\Theta - f_0 + K_a^*|\sigma|^{a}\mathrm{sgn}(\sigma) + K_b^*|\sigma|^{b}\mathrm{sgn}(\sigma) + \hat\Gamma\,\mathrm{sgn}(\sigma)\right]$$

with $a > 1 > b > 0$ (fixed-time reaching law), $\sigma$-dependent gains $K_a^*, K_b^*$, and the switching gain adapted online without knowing the disturbance bound:

$$\hat\Gamma = \hat\gamma_0 + \hat\gamma_1|v|, \qquad \dot{\hat\gamma}_0 = k_0(|\sigma| - \hat\gamma_0), \qquad \dot{\hat\gamma}_1 = k_1(|\sigma||v| - \hat\gamma_1)$$

### Adaptation to the Burger

The paper drives motor voltages; the Burger only accepts velocity set-points on `/cmd_vel`. We keep the cascade and the control law and replace the motor model by the Burger's own speed loop, modelled per channel as a first-order lag:

$$\dot v = \frac{u - v}{\tau} + D, \qquad f_0 = -\frac{v}{\tau}, \quad g_0 = \frac{1}{\tau}$$

$\tau$ was identified with a step test: 0.202 s on the real robot (0.13 / 0.05 s in Gazebo). Everything the model leaves out is part of the unknown disturbance $D$.

### What was needed on the real robot

| Problem | Solution |
|---|---|
| The Burger rejects wheel speeds above its limit (Gazebo silently clips them) | every command limited to $\lvert v\rvert + 0.08\lvert\omega\rvert \le 0.22$ m/s, scaling $v$ and $\omega$ together; no integration of $\Theta$, $\hat\gamma$ in limited steps (anti-windup) |
| Paper's adaptation rate $k = 100$ diverges with Euler at 20–30 Hz | exact discrete update $\hat\gamma \leftarrow \hat\gamma + (1 - e^{-k\Delta t})(\text{target} - \hat\gamma)$ |
| Paper's gains saturate a velocity-commanded robot | gains retuned in Gazebo ([config/fxt_params.yaml](config/fxt_params.yaml)) |
| Odometry occasionally reports ω ≈ −125 rad/s for one sample | samples above twice the robot's limits replaced by the previous one |
| Ambiguities in the paper (gain order, κ₁, κ₂, Θ(0)) | documented choices in [docs/design.md](docs/design.md) |

## Experiments

Same layout in Gazebo and in the lab (1.40 × 1.70 m arena): circle of radius 0.45 m and figure-eight of 1.3 × 0.65 m at 0.10 m/s. Each run is one complete lap that starts and ends at rest; the robot starts from one of four marks away from the reference (up to 21 cm and 45° off).

| Lab arena (lab session 6) | Layout: reference paths, O and start marks |
|---|---|
| ![Lab arena](docs/figures/arena_lab6.jpg) | ![Arena layout](docs/figures/arena_layout.png) |

**Scenario names.** **S** = simulation in Gazebo, **R** = real robot. The number is the scenario and means the same experiment in both: S2 and R2 are the same test, once in Gazebo and once on the real Burger. R0 is the step test on the real robot that identifies the speed-loop time constant τ (no tracking).

| Scenario | Gazebo | Real robot | Path | Content |
|---|---|---|---|---|
| 1. Convergence | S1 | R1 | circle | convergence from start marks A, B, C, D; no disturbance |
| 2. Disturbance rejection | S2 | R2 | circle | disturbance: FxT-ASMC vs kinematic only |
| 3. Harder path | S3 | R3 | figure-eight (curvature changes sign) | without disturbance; with disturbance: FxT-ASMC vs kinematic only |

**Disturbance.** A separate node adds, between controller and robot, $d_v = 0.12 \pm 0.015$ m/s during 30–45 % of the lap and $d_\omega = 1.5 \pm 0.25$ rad/s during 50–75 % (step plus uniform noise). On the circle (30 s lap) this is 9.1–13.6 s for $d_v$ and 15.1–22.7 s for $d_\omega$; on the figure-eight (60 s lap) 17.9–26.9 s and 29.9–44.8 s. The controller is not told about it. Robustness criterion: the robot must be back within 1.2 cm of the path **before the disturbance switches off**.

**Baseline.** Every disturbed run is repeated with the inner loop switched off (*kinematic only*): same path, start, disturbance and noise seed, so the only difference is the FxT-ASMC inner loop.

## Results

All errors are distances from the reference computed from odometry. In the figures, blue is FxT-ASMC, red is kinematic only, and the shaded bands mark when the disturbance acts (orange: d_v, green: d_ω).

### Simulation (Gazebo)

**S1, convergence from four starts (no disturbance).**

| Start | Initial distance | Within 2 cm after | RMS error, 6 s to end of lap |
|---|---|---|---|
| A (−0.15, 0.05, 0) | 158 mm | 3.6 s | 1.0 mm |
| B (−0.15, 0.15, 0) | 212 mm | 4.5 s | 2.9 mm |
| C (0, 0.2, 45°) | 200 mm | 5.3 s | 4.0 mm |
| D (0.15, −0.15, 0) | 212 mm | 4.5 s | 2.7 mm |

| Trajectories | Output, heading error and inputs over time |
|---|---|
| ![S1 trajectories](docs/figures/sim_S1_trajectory.png) | ![S1 over time](docs/figures/sim_S1_convergence.png) |

**S3 without disturbance:** 0.4 mm RMS on the figure-eight (second half of the lap), 0.6 mm from the end point.

**S2 and S3, disturbance.**

| Path | Channel | FxT-ASMC peak | FxT-ASMC back within 1.2 cm | kinematic only peak |
|---|---|---|---|---|
| circle (S2) | d_v | 23.5 mm | 2.4 s after switch-on | 119 mm, not back |
| | d_ω | 57.6 mm | 5.3 s | 371 mm, not back |
| eight (S3) | d_v | 23.6 mm | 2.4 s | 145 mm, not back |
| | d_ω | 81.7 mm | 8.9 s | 397 mm, not back |

![S2 trajectory](docs/figures/sim_S2_trajectory.png)
*S2, circle with disturbance in Gazebo: trajectory. Side panels: zoom on the largest FxT-ASMC push in each window.*

![S2 over time](docs/figures/sim_S2_response.png)
*S2 over time: output (distance to the path), heading φ, inputs u_v and u_ω, and the disturbance applied. When d_ω switches on, the FxT-ASMC turn-rate command moves to about −1.5 rad/s and cancels it.*

![S3 trajectory](docs/figures/sim_S3_trajectory.png)
*S3, figure-eight with disturbance in Gazebo: trajectory.*

![S3 over time](docs/figures/sim_S3_response.png)
*S3 over time: output, heading, inputs and disturbance applied.*

### Real robot

Final recorded series: lab session 6, 8 Dec 2026, same layout and disturbance.

**R1, convergence from four starts (no disturbance).**

| Start | Initial distance | Within 2 cm after | RMS error, 6 s to end of lap | Final distance to the end point |
|---|---|---|---|---|
| A (−0.15, 0.05, 0) | 158 mm | 4.2 s | 10.6 mm | 1.6 mm |
| B (−0.15, 0.15, 0) | 212 mm | 4.7 s | 13.6 mm | 7.6 mm |
| C (0, 0.2, 45°) | 200 mm | 5.2 s | 11.5 mm | 7.0 mm |
| D (0.15, −0.15, 0) | 212 mm | 4.8 s | 12.7 mm | 2.0 mm |

| Trajectories | Output, heading error and inputs over time |
|---|---|
| ![R1 trajectories](docs/figures/real_R1_trajectory.png) | ![R1 over time](docs/figures/real_R1_convergence.png) |

**R3 without disturbance:** 8.8 mm RMS on the figure-eight (second half of the lap), 1.5 mm from the end point.

**R2 and R3, disturbance.**

| Path | Channel | FxT-ASMC peak | FxT-ASMC back within 1.2 cm | kinematic only peak |
|---|---|---|---|---|
| circle (R2) | d_v | 25.6 mm | 2.7 s after switch-on | 115 mm, not back |
| | d_ω | 55.7 mm | not back (25 mm at switch-off) | 409 mm, not back |
| eight (R3) | d_v | 18.9 mm | below 2 cm throughout | 146 mm, not back |
| | d_ω | 64.0 mm | not back (21 mm at switch-off) | 399 mm, not back |

The R2 trajectory is the figure at the top of this page.

![R2 disturbance applied](docs/figures/real_R2_disturbance.png)
*R2: disturbance actually applied to the robot over time.*

![R2 states, output and inputs over time](docs/figures/real_R2_response.png)
*R2 over time: states x, y, φ with the reference, output (distance to the path) and inputs u_v, u_ω for both controllers. When d_ω switches on, the FxT-ASMC turn-rate command moves to about −1.5 rad/s and cancels it.*

![R2 errors over time](docs/figures/real_R2_errors.png)
*R2: posture and velocity errors over time. During d_ω the kinematic controller's turn-rate error stays at about −1.6 rad/s; FxT-ASMC keeps it near zero.*

![R3 trajectory](docs/figures/real_R3_trajectory.png)
*R3, figure-eight with disturbance on the real robot: trajectory.*

![R3 disturbance applied](docs/figures/real_R3_disturbance.png)
*R3: disturbance actually applied over time.*

![R3 states, output and inputs over time](docs/figures/real_R3_response.png)
*R3 over time: the kinematic-only robot's heading runs away during d_ω and it turns a full extra loop.*

**Smaller disturbance** ($d_v = 0.08$ m/s, $d_\omega = 0.6$ rad/s, lab session 4, 25 Nov 2026): FxT-ASMC returned within 1.2 cm in every window.

| Path | Channel | FxT-ASMC peak | FxT-ASMC back within 1.2 cm | kinematic only peak |
|---|---|---|---|---|
| circle (R2) | d_v | 14.6 mm | 1.1 s | 79 mm, not back |
| | d_ω | 21.4 mm | 3.5 s | 126 mm, not back |
| eight (R3) | d_v | 17.1 mm | 1.7 s | 94 mm, not back |
| | d_ω | 23.7 mm | 4.9 s | 200 mm, not back |

**Repeat with d_ω = 1.0 rad/s** (lab session 6, same day):

| Path | Channel | FxT-ASMC peak | FxT-ASMC back within 1.2 cm | kinematic only peak |
|---|---|---|---|---|
| circle (R2) | d_v | 34.5 mm | 1.7 s | 120 mm, not back |
| | d_ω | 70.7 mm | not back (≈ 41 mm in the last 3 s) | 217 mm, not back |
| eight (R3) | d_v | 46.3 mm | not back (≈ 16 mm in the last 3 s) | 148 mm, not back |
| | d_ω | 45.8 mm | not back (≈ 21 mm in the last 3 s) | 321 mm, not back |

The R3 run with d_v was a poorer run (two watchdog stops before the disturbance).

**Why a residual remains under d_ω = 1–1.5 rad/s on the real robot.** To cancel the disturbance, the inner loop must command about −1.5 rad/s on top of the path's turn rate, which already brings the faster wheel close to its 0.22 m/s limit. In the steps at the limit part of the correction is lost and the anti-windup holds Θ, whose integral-like action removes the last offset; the real robot's delayed, noisy velocity measurement makes the command fluctuate about twice as much as in Gazebo (standard deviation of u_ω during d_ω: 0.46–0.54 rad/s against 0.23–0.30 rad/s). This is an actuator limit of the Burger at this speed, not a failure of the control law.

| Run | d_ω [rad/s] | Command at the wheel limit during d_ω | Back before switch-off |
|---|---|---|---|
| real, lab session 4 | 0.6 | 5–6 % of the steps | yes |
| real, lab session 6, repeat | 1.0 | 23–44 % | no |
| real, lab session 6, final | 1.5 | 36–56 % | no |
| Gazebo | 1.5 | 22–25 % | yes |

**Measurement (tape check).** Odometry cannot see its own drift, so the true end point was measured with a tape against the start mark:

| Run | Tape measure | Odometry |
|---|---|---|
| circle, R2 FxT-ASMC, d_ω 1.5 (lab 6) | 2–3 cm | 7.6 mm |
| circle, R2 FxT-ASMC, d_ω 1.0 (lab 6) | below 2 cm | – |
| circle, d_ω 0.6 (lab 4) | not measurable | – |
| figure-eight, about 6 m of driving (lab 4) | 3–4 cm | 5–7 mm |

## Videos

- **Real robot, lab session 6:** [docs/videos/real_robot_lab6.mp4](docs/videos/real_robot_lab6.mp4) (8 min). The phone film next to the RViz screen recording on one time base, for the whole session: R1 from starts A–D, R2, and R3 with and without the disturbance. Boxes at the bottom light up while each disturbance acts; between runs both videos play at 4× speed.

## Conclusion

- FxT-ASMC works on a velocity-commanded robot once the robot's speed loop is used as the inner-loop plant and the commands are kept within the wheel limits.
- **Tracking:** the robot converges from all start poses in about 4–5 s, nearly independently of the initial error, and then tracks with about 1 cm RMS on the real robot.
- **Robustness:** under the same unknown disturbance, the kinematic controller alone is pushed 4–8 times further and never recovers while the disturbance acts. FxT-ASMC returns within 1.2 cm before the disturbance ends in simulation, and on the real robot for the speed disturbance and for turn-rate disturbances up to 0.6 rad/s.
- **Limit:** at 1–1.5 rad/s the Burger's wheel limit leaves a 2–3 cm residual until the disturbance ends; a lower reference speed would leave more room for the correction.

### Challenges and how we solved them

| Challenge | Solution |
|---|---|
| The paper commands motor voltages; the Burger only accepts `/cmd_vel` | the robot's own speed loop used as the plant, τ from a step test |
| First lab run failed: commands above the wheel limit, integrators wound up | wheel-feasible limiter with anti-windup on Θ and Γ̂ |
| The adaptive law diverged (k = 100 at 20–30 Hz) and the paper's gains chattered | exact discrete update; gains retuned in Gazebo first |
| Odometry glitches (ω ≈ −125 rad/s for one sample) | glitch filter that keeps the previous sample |
| The first disturbance was too small to see | larger, time-limited, same noise seed for both controllers |
| A weak battery made the robot ignore commands (lab session 5) | battery check before every session; series repeated in lab session 6 |
| 2–3 cm residual at 1.5 rad/s on the real robot | traced to the wheel limit; checked with 1.0 and 0.6 rad/s |

## Getting started

Tested on Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic (laptop, simulation) and on the lab computer with the real TurtleBot3 Burger. ROS 2 Humble also works for the real robot.

### 1. Install the requirements

ROS 2 Jazzy (desktop) must already be installed ([installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)). Then:

```bash
sudo apt install python3-colcon-common-extensions python3-numpy python3-matplotlib \
                 ros-jazzy-ros-gz ros-jazzy-rviz2
```

TurtleBot3 packages, built from source as in the [ROBOTIS e-Manual](https://emanual.robotis.com/docs/en/platform/turtlebot3/quick-start/) (only needed once; the simulation package is needed only for Gazebo):

```bash
mkdir -p ~/turtlebot3_ws/src && cd ~/turtlebot3_ws/src
git clone -b jazzy https://github.com/ROBOTIS-GIT/DynamixelSDK.git
git clone -b jazzy https://github.com/ROBOTIS-GIT/turtlebot3_msgs.git
git clone -b jazzy https://github.com/ROBOTIS-GIT/turtlebot3.git
git clone -b jazzy https://github.com/ROBOTIS-GIT/turtlebot3_simulations.git
cd ~/turtlebot3_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
```

### 2. Build this package

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
mkdir -p ~/fxt_ws/src && cd ~/fxt_ws/src
git clone https://github.com/mayet16/fxt-asmc-turtlebot3-controller.git fxt_asmc_controller
cd ~/fxt_ws && colcon build --symlink-install
```

In **every new terminal**:

```bash
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
source ~/fxt_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger
cd ~/fxt_ws/src/fxt_asmc_controller
```

All gains and settings are in [config/fxt_params.yaml](config/fxt_params.yaml); any of them can also be given as a launch argument.

### 3. Simulation (Gazebo + RViz)

**Terminal 1:** start Gazebo with the Burger, and RViz with the reference (thick blue) and the robot path (thin red):

```bash
ros2 launch fxt_asmc_controller sim.launch.py rviz:=true
```

**Terminal 2:** one tracking run. The robot starts away from the reference, converges, drives one lap and stops by itself at the end point:

```bash
ros2 launch fxt_asmc_controller track.launch.py run_name:=demo                                 # FxT-ASMC, no disturbance
ros2 launch fxt_asmc_controller track.launch.py disturbance:=true run_name:=demo_fxt           # with the disturbance
ros2 launch fxt_asmc_controller track.launch.py disturbance:=true inner_loop:=false run_name:=demo_kin   # kinematic only (baseline)
ros2 run fxt_asmc_controller compare_runs demo_compare demo_fxt:FxT-ASMC demo_kin:"kinematic only"
```

Or reproduce all the simulation results of this README (lab layout, about 10 min; Gazebo stays open in terminal 1):

```bash
bash experiments/sim.sh all        # or S1, S2, S3 one at a time
```

| Scenario | What it tests | Runs | Comparison |
|---|---|---|---|
| S1 | convergence from different start poses | circle r = 0.45 m from starts A, B, C, D | `results/S1_compare/` |
| S2 | disturbance rejection | circle with disturbance, FxT-ASMC then kinematic only | `results/S2_compare/` |
| S3 | path whose curvature changes sign | figure-eight: clean, then disturbed FxT-ASMC and kinematic only | `results/S3_compare/` |

Useful launch arguments (full list in [docs/simulation.md](docs/simulation.md)):

| Argument | Meaning |
|---|---|
| `trajectory:=circle` / `eight`, `size:=0.45` | path and its size [m] |
| `v_ref:=0.10` | reference speed [m/s] |
| `start_x`, `start_y`, `start_yaw` | start pose relative to the reference start O |
| `disturbance:=true`, `v_step`, `w_step` | switch on the disturbance and set its size |
| `inner_loop:=false` | kinematic controller only |
| `tau_v`, `tau_w` | speed-loop time constants of the plant model |

Speed-loop identification in Gazebo (prints τ_v and τ_ω): `ros2 run fxt_asmc_controller step_test --ros-args -p use_sim_time:=true`.

### 4. Real TurtleBot3 Burger

Nothing on the robot is modified; the controller runs on the computer and only uses `/odom` and `/cmd_vel`. Full details (arena, checks, safety): [docs/real_robot.md](docs/real_robot.md).

1. **Start the robot** (on the robot, over SSH):
   ```bash
   export TURTLEBOT3_MODEL=burger
   ros2 launch turtlebot3_bringup robot.launch.py
   ```
2. **On the computer**, in every terminal: the setup of step 2, plus the robot's domain id. No simulation may run on the same domain.
   ```bash
   export ROS_DOMAIN_ID=<robot's domain id>
   ```
3. **Check the connection:**
   ```bash
   ros2 topic list                                          # /odom and /cmd_vel must be there
   ros2 topic hz /odom                                      # 20-100 Hz
   ros2 topic info /cmd_vel                                 # Twist -> export CMD_STAMPED=false
   ros2 topic echo --once /battery_state --field voltage    # above 11.0 V
   ```
4. **Mark the arena:** tape the reference start **O** with an arrow along the initial heading, and the start marks A–D around it ([layout](docs/figures/arena_plan_small.png)). Before every run the script prints where O and the robot go.
5. **Identify the speed loop (R0)**, once per robot, and export the printed values:
   ```bash
   export ARENA=small V_REF=0.10
   bash experiments/real.sh R0
   export TAU_V=0.202 TAU_W=0.202      # the values printed by R0 (ours: 0.202 s)
   ```
6. **Run the experiments:**
   ```bash
   bash experiments/real.sh R1     # circle from starts A-D, no disturbance
   bash experiments/real.sh R2     # circle with disturbance: FxT-ASMC, then kinematic only
   bash experiments/real.sh R3     # figure-eight: clean, then disturbed FxT-ASMC and kinematic only
   ```
   Before each run: place the robot, press Enter (s = skip, q = quit). `W_STEP=1.0` sets a smaller d_ω.
7. **Stop at any time** with Ctrl+C (the robot stops and the run is still saved). The controller also stops the robot if it leaves the arena radius or if `/odom` stops.

### 5. Outputs

Every run writes `results/<run_name>/`:

| File | Content |
|---|---|
| `log.csv` | time, reference and robot pose, errors, commands, σ, adaptive gains, disturbance |
| `summary.txt` | convergence time, RMS errors, how the run ended, final error to the end point, disturbance switch times |
| `trajectory.png`, `posture_errors.png`, `velocity_errors.png`, `commands.png`, `adaptive_gains.png`, `disturbance.png` | figures of the run (the last one only with the disturbance) |

Each scenario also writes `results/<S or R>_compare/` with the overlaid trajectories (`trajectory.png`), the errors over time (`errors.png`) and `comparison.txt` (RMS error per time window, convergence time, push-off by the disturbance and the time to get back within 1.2 cm). These are the numbers in the Results section.

## Repository layout

```
fxt_asmc_controller/   ROS 2 nodes and the controller core
  core.py                kinematic law, FxT-ASMC, command limiter (no ROS dependency)
  controller_node.py     tracking controller: /odom -> /cmd_vel, logging, safety
  disturbance_node.py    disturbance injector
  trajectories.py        circle and figure-eight references
  step_test.py           speed-loop identification (time constants)
  plot_results.py        figures from a run log
  compare_runs.py        overlay and tabulate several runs
launch/                sim.launch.py (Gazebo + Burger), track.launch.py (one run)
config/                fxt_params.yaml (all gains and settings), fxt.rviz
experiments/           sim.sh (scenarios S1-S3), real.sh (scenarios R0-R3)
docs/                  report.pdf, design.md, simulation.md, real_robot.md, figures/, videos/
results/               generated by the runs (not tracked)
```

Documentation: [project report (PDF)](docs/report.pdf) · [design and implementation choices](docs/design.md) · [simulation](docs/simulation.md) · [real robot](docs/real_robot.md).

## Reference

B. Moudoud and H. Aissaoui, "Fixed-time adaptive sliding mode-based trajectory tracking control for Wheeled Mobile Robot: Theoretical development and real-time implementation", *e-Prime: Advances in Electrical Engineering, Electronics and Energy*, vol. 10, 100830, 2024.

## License

MIT, see [LICENSE](LICENSE).
