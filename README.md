# Pluto 1.2 — Cascaded Trajectory & Vision-in-the-Loop Controller

An offboard 3D trajectory-tracking and nonlinear thrust-vectoring controller for the **Drona Aviation Pluto 1.2** nano-quadcopter running **MagisV2 firmware**. The system uses an overhead monocular camera and ArUco fiducial localization, and is validated in a **MuJoCo + OpenCV Vision-in-the-Loop (VIL) simulation testbed**.

---

## 1. Control Architecture

The system splits control into two loops that reflect the ground-station and flight-controller architecture.

| Loop | Frequency | Responsibilities |
|---|---:|---|
| **Outer Offboard Loop** | 50 Hz (`dt = 0.02 s`) | Estimates 3D pose from the overhead camera, filters velocity, runs the cascaded Position–Velocity PID controller, performs 3D thrust-vectoring inversion and generates desired roll, pitch and thrust |
| **Inner Onboard Loop** | 500 Hz (`dt = 0.002 s`) | Stabilizes roll, pitch and yaw, and allocates motor commands across the X-frame quadcopter |

The offboard loop runs on the ground-station PC. It estimates the drone pose `(x, y, z, ψ)` using OpenCV ArUco detection and `solvePnP`, then calculates the desired attitude and thrust.

In the MuJoCo simulation, these commands drive a simulated 500 Hz attitude PD controller and four-motor X-mixer. On physical hardware, MagisV2 performs onboard stabilization using `MSP_SET_RAW_RC` commands sent over 2.4 GHz Wi-Fi. The communication link has approximately **40 ms round-trip latency**.

### Control flow

```text
 Overhead Camera (640 × 480 @ 50 Hz)       MagisV2 IMU
                |                         (MSP_ATTITUDE)
                v                              |
        OpenCV ArUco + solvePnP                 |
                |                              |
                v                              v
        Position [x, y, z]  <------------  Yaw [ψ]
                |
        +-------+----------------+
        |                        |
        v                        v
 Velocity Estimator        Position PI Loop
 (finite difference        + velocity feedforward
  + low-pass filter)              |
        |                         v
        +----------------> Velocity PID
                                  |
                                  v
                         Desired acceleration
                           [ax, ay, az]
                                  |
                                  v
                         Frame W → C → B
                         3D thrust inversion
                                  |
                                  v
                         Desired roll, pitch
                              and thrust
                                  |
                                  v
                           MagisV2 RC mapper
                             (1000–2000)
                                  |
                                  v
                         2.4 GHz Wi-Fi (~40 ms)
                                  |
                                  v
                              Pluto 1.2
```

---

## 2. Coordinate Frames & Controller Mathematics

### 2.1 Coordinate Frame Definitions

Three right-handed coordinate frames connect room-level tracking to the drone's attitude:

1. **Frame W — Global ENU World Frame:** Fixed to the room. `+X_W` points East, `+Y_W` points North and `+Z_W` points Up.
2. **Frame C — Yaw-Aligned Level Frame:** A horizontal frame parallel to the floor and rotated by the drone's heading `ψ`. Its `+X_C` axis points forward under the nose, and its `+Y_C` axis points left. Relative to this frame, the drone's yaw is zero.
3. **Frame B — Drone Body Frame:** Attached to the Pluto 1.2 airframe. It is tilted relative to Frame C by pitch `θ_d` and roll `φ_d`. Total thrust `T_d` acts along the body `+Z_B` axis.

### 2.2 Reference Trajectory & Cosine S-Curve Takeoff

To reduce aggressive takeoff commands and help prevent motor saturation and integral windup, the reference uses a cosine S-curve ramp from 0 to 1.

The initial floor altitude is `z_floor = 0.015 m`, and the ramp duration is `T_ramp = 2.5 s`.

$$
\gamma(t)=\frac{1}{2}\left(1-\cos\left(\pi\min\left(1,\frac{t}{T_{\mathrm{ramp}}}\right)\right)\right)
$$

The reference trajectory is circular in the XY plane, with a sinusoidal variation in altitude:

$$
x_d(t)=\gamma(t)R\cos(\omega t)
$$

$$
y_d(t)=\gamma(t)R\sin(\omega t)
$$

$$
z_d(t)=z_{\mathrm{floor}}+\gamma(t)(z_0-z_{\mathrm{floor}})
+\gamma(t)A_z\sin(N\omega t)
$$

The trajectory generator also provides feedforward velocity:

$$
\dot{x}_d(t)=-\gamma(t)R\omega\sin(\omega t)
$$

$$
\dot{y}_d(t)=\gamma(t)R\omega\cos(\omega t)
$$

$$
\dot{z}_d(t)=\gamma(t)A_zN\omega\cos(N\omega t)
$$

| Parameter | Description |
|---|---|
| `R` | Orbit radius |
| `ω` | Angular speed |
| `z₀` | Nominal hover altitude |
| `A_z` | Vertical wave amplitude |
| `N` | Number of vertical oscillations per lap |

### 2.3 Position-Only Velocity Estimator

The overhead camera provides position measurements but does not directly measure translational velocity. Velocity is estimated from consecutive camera measurements using backward finite differences:

$$
\mathbf{v}_{\mathrm{raw},k}
=\frac{\mathbf{p}_k-\mathbf{p}_{k-1}}{\Delta t}
$$

A first-order exponential low-pass filter reduces differentiation noise:

$$
\hat{\mathbf{v}}_k
=\alpha\mathbf{v}_{\mathrm{raw},k}
+(1-\alpha)\hat{\mathbf{v}}_{k-1}
$$

The filter coefficient is `α = 0.15`.

### 2.4 Cascaded Position–Velocity PID Loop (Frame W)

The controller has two stages. The outer position loop generates a desired velocity, and the inner velocity loop converts velocity error into desired global acceleration.

**Stage 1 — Outer Position PI Loop**

Position error:

$$
\mathbf{e}_p=\mathbf{p}_d-\mathbf{p}
$$

The position integrator uses clamped anti-windup:

$$
\mathbf{I}_{p,k}=
\mathrm{clip}\left(
\mathbf{I}_{p,k-1}+\mathbf{e}_{p,k}\Delta t,\,
-I_{p,\max},\,I_{p,\max}
\right)
$$

Desired velocity command:

$$
\boxed{
\mathbf{v}_{\mathrm{cmd}}=
\mathbf{v}_d+
\mathbf{K}_{p,\mathrm{pos}}\odot\mathbf{e}_p+
\mathbf{K}_{i,\mathrm{pos}}\odot\mathbf{I}_{p,k}
}
$$

**Stage 2 — Inner Velocity PID Loop**

Velocity error:

$$
\mathbf{e}_v=\mathbf{v}_{\mathrm{cmd}}-\hat{\mathbf{v}}
$$

The velocity integrator also uses clamped anti-windup:

$$
\mathbf{I}_{v,k}=
\mathrm{clip}\left(
\mathbf{I}_{v,k-1}+\mathbf{e}_{v,k}\Delta t,\,
-I_{v,\max},\,I_{v,\max}
\right)
$$

Desired global acceleration:

$$
\boxed{
\mathbf{a}_{\mathrm{cmd}}=
\mathbf{K}_{p,\mathrm{vel}}\odot\mathbf{e}_v+
\mathbf{K}_{i,\mathrm{vel}}\odot\mathbf{I}_{v,k}+
\mathbf{K}_{d,\mathrm{vel}}\odot
\frac{\mathbf{e}_{v,k}-\mathbf{e}_{v,k-1}}{\Delta t}
}
$$

The velocity integral action compensates for unmodelled aerodynamic drag and 1S LiPo battery voltage sag.

### 2.5 Nonlinear 3D Thrust-Vectoring Inversion (W → C → B)

A fixed-pitch quadcopter generates thrust along its body `+Z_B` axis. The controller calculates the thrust magnitude, pitch and roll required to produce the commanded global acceleration.

Using ZYX Euler rotations:

$$
R=R_z(\psi)R_y(\theta_d)R_x(\phi_d)
$$

Newton's second law in global Frame W, resolved along the three axes, is:

$$
T_d(\cos\psi\sin\theta_d\cos\phi_d+\sin\psi\sin\phi_d)=ma_x
$$

$$
T_d(\sin\psi\sin\theta_d\cos\phi_d-\cos\psi\sin\phi_d)=ma_y
$$

$$
T_d\cos\theta_d\cos\phi_d=m(a_{z,\mathrm{eff}}+g)
$$

The effective vertical acceleration is limited to avoid thrust-inversion singularities during rapid descents:

$$
a_{z,\mathrm{eff}}=\max(a_z,-0.8g)
$$

The global horizontal acceleration is transformed into the yaw-aligned level Frame C:

$$
a_{\mathrm{fwd}}=a_x\cos\psi+a_y\sin\psi
$$

$$
a_{\mathrm{left}}=-a_x\sin\psi+a_y\cos\psi
$$

The resulting force equation in Frame C is:

The three component equations in Frame C are:

$$
T_d\sin\theta_d\cos\phi_d=ma_{\mathrm{fwd}}
$$

$$
-T_d\sin\phi_d=ma_{\mathrm{left}}
$$

$$
T_d\cos\theta_d\cos\phi_d=m(a_{z,\mathrm{eff}}+g)
$$

Define the required acceleration magnitude:

$$
D=\sqrt{
a_{\mathrm{fwd}}^2+
a_{\mathrm{left}}^2+
(a_{z,\mathrm{eff}}+g)^2
}
$$

The desired thrust is:

$$
T_d=mD
$$

Here, `clip(x, -1, 1)` limits a value to the interval from -1 to 1. The desired pitch and roll are:

$$
\theta_d=
\arcsin\left(
\mathrm{clip}\left(\frac{a_{\mathrm{fwd}}}{D},-1,1\right)
\right)
$$

$$
\phi_d=
\mathrm{atan2}\left(-a_{\mathrm{left}},a_{z,\mathrm{eff}}+g\right)
$$

### 2.6 MagisV2 Firmware RC Interface (1000–2000 MSP)

In the current MuJoCo simulation, the desired roll, pitch and thrust `(φ_d, θ_d, T_d)` drive the simulated 500 Hz inner attitude loop directly. The `to_magis_rc()` function computes live RC telemetry.

For physical hardware deployment through `MSP_SET_RAW_RC`, the mappings are:

$$
RC_{\mathrm{scale}}=\frac{500}{\theta_{\max,\mathrm{deg}}}
$$

$$
RC_{\mathrm{roll}}=
\mathrm{clip}\left(
\mathrm{round}(1500-\phi_{d,\mathrm{deg}}RC_{\mathrm{scale}}),
1000,2000
\right)
$$

$$
RC_{\mathrm{pitch}}=
\mathrm{clip}\left(
\mathrm{round}(1500+\theta_{d,\mathrm{deg}}RC_{\mathrm{scale}}),
1000,2000
\right)
$$

$$
RC_{\mathrm{throttle}}=
\mathrm{clip}\left(
\mathrm{round}(RC_{\mathrm{hover}}+K_T(T_d-mg)),
1000,2000
\right)
$$

$$
RC_{\mathrm{yaw}}=
\mathrm{clip}\left(
\mathrm{round}(1500-K_{p,\psi}(0-\psi_{\mathrm{deg}})),
1000,2000
\right)
$$

---

## 3. Current Tuned Controller Parameters

### 3.1 Cascaded PID Gains & Anti-Windup Limits

*50 Hz Vision-in-the-Loop controller*

| Axis | Kp (pos) | Ki (pos) | Position clamp | Kp (vel) | Ki (vel) | Kd (vel) | Velocity clamp |
|---|---:|---:|---:|---:|---:|---:|---:|
| **X (East / Roll)** | `2.0` | `0.08` | `±0.6 m` | `3.2` | `0.30` | `0.02` | `±1.2 m/s` |
| **Y (North / Pitch)** | `2.0` | `0.08` | `±0.6 m` | `3.2` | `0.30` | `0.02` | `±1.2 m/s` |
| **Z (Up / Throttle)** | `3.2` | `0.15` | `±0.6 m` | `4.5` | `0.60` | `0.04` | `±1.2 m/s` |

For pure 6-DOF state-feedback without vision-filter delay, `pluto_6dof_sim_error_track.py` uses higher derivative damping:

- `kd_vel = [0.10, 0.10, 0.15]`
- `alpha = 0.35`

This configuration achieves approximately **5.5 cm steady-state 3D RMSE**.

### 3.2 Signal Filtering, Safety Clamps & Nominal Scaling

| Parameter | Symbol | Value | Description |
|---|---|---:|---|
| Outer Control Period | `Δt` | `0.02 s (50 Hz)` | Matches camera capture and Wi-Fi packet rate |
| Velocity Filter Gain | `α` | `0.15` | Suppresses finite-difference jitter from ArUco pixels |
| Drone Reference Mass | `m` | `0.056 kg` | Pluto 1.2 nominal takeoff weight (56 g) |
| Maximum Bank Angle Clamp | `φ_max, θ_max` | `±0.436 rad (±25°)` | Hard safety saturation before inner loop / MSP |
| Firmware Max Angle | `θ_max,deg` | `25.0°` | Nominal `MAX_ANGLE` (`RC_scale = 20.0`) |
| Hover Throttle Trim | `RC_hover` | `1500` | Nominal RC centre; requires hardware trim |
| Throttle Thrust Gain | `K_T` | `550.0` | Linear approximation around `T₀ = mg` |
| Yaw Hold Gain | `K_p,ψ` | `4.0` | Proportional yaw-rate restoration gain |

### 3.3 Vision Localization & Trajectory Parameters

| Parameter | Value | Description |
|---|---|---|
| ArUco Dictionary / ID | `DICT_4X4_50` / `ID 0` | Single top-mounted fiducial marker |
| Outer Plate / Inner Tag | `0.14 m` / `0.1159 m` | Exact inner black-border width used in `solvePnP` |
| Camera Resolution / FOV | `640 × 480` / `58.0°` | Mounted overhead at `2.15 m` height |
| Trajectory Geometry | `R = 0.45 m`, `ω = 1.0 rad/s` | Centre height `z₀ = 0.85 m`, wave `A_z = 0.15 m`, `N = 3` |

---

## 4. Repository Structure

| File | Description |
|---|---|
| `pluto_3dof_sim.py` | Initial 3-DOF translational validation with 3D base-circle visualization |
| `pluto_6dof_sim.py` | 12-state 6-DOF rigid-body validation |
| `pluto_6dof_sim_error_track.py` | 6-DOF validation with 40 ms Wi-Fi delay, four-panel error/tilt diagnostics and steady-state RMSE metrics |
| `pluto_mujoco_sim.py` | Interactive 3D MuJoCo simulation with cosine S-curve takeoff and noisy position feedback |
| `pluto_mujoco_aruco_sim.py` | Full Vision-in-the-Loop MuJoCo + OpenCV ArUco `solvePnP` simulation |
| `pluto_mujoco_sim-real.py` | Upgraded four-motor X-frame Vision-in-the-Loop testbed with individual motor saturation, 25 ms spool-up lag and live roll/pitch + motor percentage telemetry |

---

## 5. Open Research & Hardware Calibration Roadmap

1. **MagisV2 attitude and throttle mapping verification**
   - Inspect MagisV2 `ANGLE` mode source code to verify `MAX_ANGLE` stick scaling (25° vs. 50°), roll/pitch sign polarity and yaw-rate deadband.
   - Characterize the nonlinear `RC_throttle` versus thrust curve and 1S LiPo voltage-sag offset (`RC_hover`) with the additional approximately 3–5 g ArUco marker payload.

2. **Yaw sensor fusion (`MSP_ATTITUDE` + ArUco)**
   - Compare pure camera yaw against a complementary blend of onboard MagisV2 IMU yaw (`MSP_ATTITUDE`) and camera yaw to reduce indoor magnetometer drift.

3. **Controller upgrades**
   - Add analytical trajectory acceleration feedforward, `a_d = [xdd_d, ydd_d, zdd_d]ᵀ`, to reduce curve-tracking lag.
   - Upgrade the single-pole velocity filter (`α = 0.15`) to a 6-state constant-acceleration Kalman filter.

4. **Camera calibration and failsafe state machine**
   - Run `cv2.calibrateCamera()` with a `9 × 6` checkerboard at the mounting height (approximately `2.15 m`) to obtain camera intrinsics `K` and lens distortion `dist`.
   - Add a safety state machine: `IDLE → ARM → TAKEOFF → TRACK → LAND → DISARM`, with multi-stage ArUco dropout recovery and workspace geofencing.

---

## 6. Quick Start

### Install dependencies

```bash
pip install numpy matplotlib mujoco opencv-contrib-python
```

### Run offline 4-panel error and tilt diagnostics

```bash
python pluto_6dof_sim_error_track.py
```

### Run the 4-motor Vision-in-the-Loop MuJoCo testbed

```bash
python pluto_mujoco_sim-real.py
```

---

*The controller is being developed and evaluated in simulation. Hardware calibration and physical flight testing remain part of the validation roadmap.*
