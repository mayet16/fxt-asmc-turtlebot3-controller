# Controller design and implementation choices

This package implements the fixed-time adaptive sliding mode controller (FxT-ASMC) of

> B. Moudoud and H. Aissaoui, "Fixed-time adaptive sliding mode-based trajectory tracking control for Wheeled Mobile Robot: Theoretical development and real-time implementation", *e-Prime: Advances in Electrical Engineering, Electronics and Energy*, vol. 10, 100830, 2024.

on the TurtleBot3 Burger. Equation numbers below refer to the paper.

## 1. Structure: two loops in cascade

```
q_d ──► posture error e_p = R(φ)(q_d − q) ──► kinematic law (Eq. 36) ──► v_c = (v_c, ω_c)
v_c, measured v ──► e = v_c − v ──► FxT-ASMC (Eq. 11–16) ──► u ──► robot (/cmd_vel)
```

**Outer loop: kinematic controller (Eq. 36).** It turns the posture error, expressed in the robot frame, into the desired velocities:

```
v_c = v_d cos(e_φ) + k_x e_x
ω_c = ω_d + v_d k_y e_y + v_d k_φ sin(e_φ)
```

**Inner loop: FxT-ASMC.** It makes the measured velocities follow v_c despite unknown disturbances:

- sliding variable σ = e + Θ, with dΘ/dt = λ1·H(e) + λ2·sig^β(e) (Eq. 11–12);
- control u = g⁻¹[dv_c/dt + dΘ/dt − f] + g⁻¹[Ka*·sig^a(σ) + Kb*·sig^b(σ) + Γ̂·sgn(σ)] (Eq. 13), with σ-dependent sigmoid gains Ka*, Kb* (Eq. 14);
- adaptive switching gain Γ̂_i = γ̂_i0 + γ̂_i1·|v_i| (Eq. 15), updated by dγ̂_i0/dt = k0(|σ_i| − γ̂_i0) and dγ̂_i1/dt = k1(|σ_i||v_i| − γ̂_i1) (Eq. 16). The bound of the disturbance does not need to be known.

The paper proves that σ reaches zero in a fixed time (independent of the initial conditions) and that the velocity error then enters |e| ≤ δ in a fixed time.

### How the three design requirements are met

| Requirement | Where in the design |
|---|---|
| Reference tracking | the outer loop tracks a moving reference pose (circle, figure-eight) |
| Nonlinear control | unicycle kinematics with cos/sin of the heading error; nonlinear sliding surface and fractional-power reaching law; no linearisation |
| Robustness | sliding-mode inner loop with a per-channel adaptive switching gain |

## 2. Reference trajectories

Two closed paths are used, both from the paper: a **circle** (constant curvature) and a **figure-eight** (Lissajous x = A sin(Ωt), y = (A/2) sin(2Ωt), whose curvature changes sign). The robot always starts away from the reference start (`start_x`, `start_y`, `start_yaw`).

Each run is **one complete lap**. The path is followed in a warped time τ(t) with dτ/dt = g(t), where g rises smoothly (half cosine) from 0 to 1 over `ramp_time`, stays at 1, and returns to 0 over the last `ramp_time`. The geometry is unchanged; only the speed along the path is scaled (v_d = g·v_nominal, ω_d = g·ω_nominal). The reference therefore starts and ends at rest, and ends exactly at its start point. After it has ended, the run stops as soon as the robot has reached the end point (2 cm, 0.05 rad), or `settle_time` later at the latest.

| Path | Size | Lap (with the 2 s ramps) |
|---|---|---|
| circle | radius 1 m / 0.45 m | 43.9 s / 30.3 s |
| figure-eight | 2 × 1 m / 1.3 × 0.65 m | 61.2 s / 59.8 s |

(Gazebo layout at 0.15 m/s / lab layout at 0.10 m/s peak reference speed)

## 3. Adaptation to the TurtleBot3 Burger

The paper commands **motor voltages**. On the Burger the motors are driven by the OpenCR board and the Dynamixel servos, whose firmware and operating modes are left unchanged. The only command interface is **`/cmd_vel`** (linear and angular velocity).

The cascade is therefore kept unchanged, and the inner loop's plant model becomes the Burger's internal speed loop, modelled per channel as a first-order lag:

```
dv/dt = (u − v)/τ + D        f0 = −v/τ,   g0 = diag(1/τ)
```

τ is identified with a step test (`ros2 run fxt_asmc_controller step_test`). Everything the model leaves out (acceleration limits, delays, wheel slip, the injected disturbance) is lumped into D, which the adaptive switching gain compensates. The inner loop thus becomes a robust velocity tracker wrapped around the robot's own speed controller, and the fixed-time and adaptive properties apply to this simpler plant.

## 4. Implementation choices

| # | Issue | Choice |
|---|---|---|
| 1 | Table 1 gives a = 0.7, b = 1.7, but the text after Eq. 14 requires a > 1 and 0 < b < 1 | a = 1.7, b = 0.7 (follow the text) |
| 2 | α = 0.55 in Table 1 is not used anywhere | ignored |
| 3 | k1 denotes both an adaptive gain and a motor constant | named `k_adapt0`, `k_adapt1` in the code |
| 4 | κ1, κ2 of Eq. 12 | κ1 = (−1 − ln δ)/(ε1 − δ ln δ), κ2 = δ^(2(ε1−1))/(ε1 − δ ln δ); for δ = 0.3: 0.1922 and 1.9406. They make H(e) continuous with a continuous slope at abs(e) = δ |
| 5 | Θ(0) not given | Θ(0) = −e(0), so σ(0) = 0 |
| 6 | dv_c/dt needed in Eq. 13 | finite difference of v_c over one control step |
| 7 | Eq. 16 integrated with explicit Euler diverges for k·dt > 2 (k = 100 at 30 Hz) | exact discrete update of the first-order filter |
| 8 | Paper gains (λ = 60, Ka = Kb = 40, κ = 10/10/7) were designed for a voltage-driven prototype; on the 30 Hz velocity-commanded Burger they saturate and chatter | retuned for the Burger: κ = (1, 50, 10), λ = 5, Ka = 1, Kb = 0.5 |

## 5. Command limits and anti-windup

**Wheel-speed limit.** A (v, ω) pair is executable only if both wheels stay within their speed limit:

```
|v| + (wheel_separation/2)·|ω| ≤ wheel_max        (Burger: separation 0.160 m, wheel_max 0.22 m/s)
```

Gazebo silently clips infeasible commands, but the real robot rejects the wheel goal that is out of range, so (for example) v = 0.22 m/s with ω = 2.84 rad/s leaves the outer wheel stopped. Every command (v_c, the inner-loop output u, and the command after the disturbance is added) therefore goes through `core.limit_cmd`. It clips v and ω to their own limits, then scales both down together if a wheel would exceed `wheel_max`. Scaling both keeps the curvature ω/v, and with it the direction the robot steers in.

**Anti-windup.** When the command had to be limited, the integrators of the inner loop (Θ and the adaptive gains) are not updated in that step (conditional integration). Without this, σ grows without bound while the robot cannot follow, and the controller is stuck at the limit for a long time after the cause has gone.

**Odometry glitches.** About once per lap the real Burger's `/odom` reports ω ≈ −125 rad/s for one sample (≈ −2π/0.05 s, a heading jump of one full turn differentiated over one odometry period); the pose itself is not affected. A measured speed above twice the robot's limits (|v| > 0.44 m/s or |ω| > 5.68 rad/s) is therefore treated as a glitch and replaced by the previous measurement, so it reaches neither the inner loop nor the log. `summary.txt` counts the replaced samples.

## 6. Baseline used for comparison

**Kinematic controller only** (`inner_loop:=false`): v_c is sent directly to `/cmd_vel`. It shows what the inner loop adds.
