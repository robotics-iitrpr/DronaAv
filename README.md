# Pluto 1.2 Cascaded Trajectory & Vision-in-the-Loop Controller

An offboard 3D trajectory tracking and nonlinear thrust-vectoring controller designed for the **Drona Aviation Pluto 1.2** nano-quadcopter running **MagisV2** firmware, using an overhead monocular camera and ArUco fiducial localization.

---

## 1. Control Architecture

The control system is partitioned into two asynchronous loops matching the physical hardware architecture:

* **Outer Offboard Loop (`50 Hz` / `dt = 0.02 s`):** Runs on a ground station PC. Reads 3D position and heading $(x, y, z, \psi)$ from an overhead camera, estimates translational velocity via low-pass filtered finite differences, executes a **Cascaded Position–Velocity PID controller**, solves **3D nonlinear thrust-vectoring inversion**, and encodes **MagisV2 RC packets (`1000–2000`)** over 2.4 GHz Wi-Fi (`~40 ms` round-trip latency).
* **Inner Onboard Loop (`500 Hz` / `dt = 0.002 s`):** Runs on the Pluto 1.2 flight controller (MagisV2). Fuses onboard IMU gyro/accelerometer data to stabilize Roll, Pitch, and Yaw angles $(\phi, \theta, \psi)$ and allocates motor commands across the X-frame brushed motors.

```text
  Overhead Camera (640x480 @ 50 Hz)
         │
         ▼
 ┌────────────────────────┐
 │ OpenCV ArUco + solvePnP│───► Measured Pose: p = [x, y, z]ᵀ, Yaw: ψ
 └────────────────────────┘
         │
         ├──────────────────────────────────────┐
         ▼                                      ▼
 ┌────────────────────────┐            ┌────────────────────┐
 │ Finite-Diff + α-Filter │            │ Outer Position PI  │
 │   v_est = α·v_raw +    │            │  + Vel Feedforward │
 │        (1-α)·v_prev    │            └─────────┬──────────┘
 └───────┬────────────────┘                      │ v_cmd
         │ v_est                                 ▼
         └────────────────────────────►┌────────────────────┐
                                       │ Inner Velocity PID │
                                       │   (with Anti-Windup)│
                                       └─────────┬──────────┘
                                                 │ a_cmd = [ax, ay, az]ᵀ
                                                 ▼
                                       ┌────────────────────┐
                                       │ Yaw Frame Rotation │
                                       │  + 3D Thrust Inv.  │
                                       └─────────┬──────────┘
                                                 │ (φ_d, θ_d, T_d)
                                                 ▼
                                       ┌────────────────────┐
                                       │ MagisV2 RC Mapper  │
                                       │   (1000 – 2000)    │
                                       └─────────┬──────────┘
                                                 │ 2.4 GHz Wi-Fi (~40 ms)
                                                 ▼
                                         Pluto 1.2 (MagisV2)
```

---

## 2. Controller Mathematics

All trajectory generation, state estimation, and outer-loop PID calculations are formulated in the global **East-North-Up (ENU)** inertial frame $W$ ($+X$ East, $+Y$ North, $+Z$ Up).

### 2.1 Reference Trajectory & Cosine S-Curve Takeoff
To prevent motor saturation and integral windup on liftoff from the ground ($z_{\text{floor}} = 0.015\text{ m}$), the reference trajectory uses a smooth cosine S-curve ramp $\gamma(t) \in [0, 1]$ over $T_{\text{ramp}} = 2.5\text{ s}$:

$$
\gamma(t) = \frac{1}{2}\left(1 - \cos\left(\pi \cdot \min\left(1,\, \frac{t}{T_{\text{ramp}}}\right)\right)\right)
$$

The 3D circular sine-wave position setpoint $\mathbf{p}_d(t) = [x_d, y_d, z_d]^T$ and analytical feedforward velocity $\mathbf{v}_d(t) = [\dot{x}_d, \dot{y}_d, \dot{z}_d]^T$ are:

$$
\begin{aligned}
x_d(t) &= \gamma(t)\, R \cos(\omega t) \\
y_d(t) &= \gamma(t)\, R \sin(\omega t) \\
z_d(t) &= z_{\text{floor}} + \gamma(t)(z_0 - z_{\text{floor}}) + \gamma(t)\, A_z \sin(N \omega t)
\end{aligned}
$$

$$
\begin{aligned}
\dot{x}_d(t) &= -\gamma(t)\, R \omega \sin(\omega t) \\
\dot{y}_d(t) &= \gamma(t)\, R \omega \cos(\omega t) \\
\dot{z}_d(t) &= \gamma(t)\, A_z N \omega \cos(N \omega t)
\end{aligned}
$$

where $R$ is the orbit radius, $\omega$ is angular speed, $z_0$ is nominal hover altitude, $A_z$ is vertical wave amplitude, and $N$ is the number of vertical oscillations per lap.

---

### 2.2 Position-Only Velocity Estimator
Because the overhead camera provides position $\mathbf{p}_k$ without direct velocity measurements, velocity is estimated via backward finite-differencing followed by a first-order exponential low-pass filter ($\alpha = 0.15$) to suppress differentiation noise:

$$
\mathbf{v}_{\text{raw}, k} = \frac{\mathbf{p}_k - \mathbf{p}_{k-1}}{\Delta t}
$$

$$
\hat{\mathbf{v}}_k = \alpha\, \mathbf{v}_{\text{raw}, k} + (1 - \alpha)\, \hat{\mathbf{v}}_{k-1}
$$

---

### 2.3 Cascaded Position–Velocity PID Loop

#### Stage 1: Outer Position PI Loop (with Feedforward Velocity)
Given position error $\mathbf{e}_p = \mathbf{p}_d - \mathbf{p}$, the outer loop computes a desired velocity command $\mathbf{v}_{\text{cmd}}$ with clamped integral anti-windup:

$$
\mathbf{I}_{p, k} = \text{clip}\left(\mathbf{I}_{p, k-1} + \mathbf{e}_p\, \Delta t,\; -I_{p,\max},\; I_{p,\max}\right)
$$

$$
\mathbf{v}_{\text{cmd}} = \mathbf{v}_d + \mathbf{K}_{p,\text{pos}}\odot \mathbf{e}_p + \mathbf{K}_{i,\text{pos}}\odot \mathbf{I}_{p, k}
$$

#### Stage 2: Inner Velocity PID Loop
Given velocity error $\mathbf{e}_v = \mathbf{v}_{\text{cmd}} - \hat{\mathbf{v}}$, the inner loop outputs desired global translational accelerations $\mathbf{a}_{\text{cmd}} = [a_x, a_y, a_z]^T$:

$$
\mathbf{I}_{v, k} = \text{clip}\left(\mathbf{I}_{v, k-1} + \mathbf{e}_v\, \Delta t,\; -I_{v,\max},\; I_{v,\max}\right)
$$

$$
\mathbf{a}_{\text{cmd}} = \mathbf{K}_{p,\text{vel}}\odot \mathbf{e}_v + \mathbf{K}_{i,\text{vel}}\odot \mathbf{I}_{v, k} + \mathbf{K}_{d,\text{vel}}\odot \left(\frac{\mathbf{e}_{v, k} - \mathbf{e}_{v, k-1}}{\Delta t}\right)
$$

*(Note: Integral action $\mathbf{I}_v$ automatically compensates for unmodeled aerodynamic drag and 1S LiPo battery voltage sag without requiring an explicit drag coefficient in the control law.)*

---

### 2.4 Live Yaw Alignment & Nonlinear 3D Thrust-Vectoring Inversion

To ensure accurate tracking even if the drone's heading $\psi$ rotates during flight, global horizontal accelerations $(a_x, a_y)$ are rotated into the drone's yaw-aligned body frame $(a_{\text{fwd}}, a_{\text{left}})$:

$$
\begin{bmatrix} a_{\text{fwd}} \\ a_{\text{left}} \end{bmatrix} = \begin{bmatrix} \cos\psi & \sin\psi \\ -\sin\psi & \cos\psi \end{bmatrix} \begin{bmatrix} a_x \\ a_y \end{bmatrix}
$$

To prevent thrust inversion singularities during rapid descents, vertical acceleration is lower-bounded by $a_{z,\text{eff}} = \max(a_z,\, -0.8g)$. The required total thrust $T_d$ (Newtons) and desired Roll ($\phi_d$) and Pitch ($\theta_d$) Euler angles (radians) are solved analytically from the rigid-body force balance:

$$
D = \sqrt{a_{\text{fwd}}^2 + a_{\text{left}}^2 + (a_{z,\text{eff}} + g)^2}
$$

$$
T_d = m \cdot D
$$

$$
\theta_d = \arcsin\left(\text{clip}\left(\frac{a_{\text{fwd}}}{D},\; -1.0,\; 1.0\right)\right), \qquad \phi_d = \text{atan2}\left(-a_{\text{left}},\; a_{z,\text{eff}} + g\right)
$$

---

### 2.5 MagisV2 Firmware Command Mapping (`1000–2000` RC)

MagisV2 expects integer RC setpoints in `[1000, 2000]` centered at `1500` via MultiWii Serial Protocol (`MSP_SET_RAW_RC`). Converting physical radians and Newtons into RC units:

$$
\text{RC}_{\text{per\_deg}} = \frac{500}{\theta_{\max,\text{deg}}}
$$

$$
\begin{aligned}
\text{RC}_{\text{roll}} &= \text{clip}\left(\text{round}\left(1500 - \phi_{d,\text{deg}} \cdot \text{RC}_{\text{per\_deg}}\right),\; 1000,\; 2000\right) \\
\text{RC}_{\text{pitch}} &= \text{clip}\left(\text{round}\left(1500 + \theta_{d,\text{deg}} \cdot \text{RC}_{\text{per\_deg}}\right),\; 1000,\; 2000\right) \\
\text{RC}_{\text{throttle}} &= \text{clip}\left(\text{round}\left(\text{RC}_{\text{hover}} + K_T (T_d - m g)\right),\; 1000,\; 2000\right) \\
\text{RC}_{\text{yaw}} &= \text{clip}\left(\text{round}\left(1500 - K_{p,\psi}(0 - \psi_{\text{deg}})\right),\; 1000,\; 2000\right)
\end{aligned}
$$

---

## 3. Current Tuned Controller Parameters

### 3.1 Cascaded PID Gains & Anti-Windup Limits (`50 Hz` Vision-in-the-Loop)

| Axis | $K_{p,\text{pos}}$ | $K_{i,\text{pos}}$ | Pos Clamp $I_{p,\max}$ | $K_{p,\text{vel}}$ | $K_{i,\text{vel}}$ | $K_{d,\text{vel}}$ | Vel Clamp $I_{v,\max}$ |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **X (East / Roll)** | `2.0` | `0.08` | `±0.6 m` | `3.2` | `0.30` | `0.02` | `±1.2 m/s` |
| **Y (North / Pitch)** | `2.0` | `0.08` | `±0.6 m` | `3.2` | `0.30` | `0.02` | `±1.2 m/s` |
| **Z (Up / Throttle)** | `3.2` | `0.15` | `±0.6 m` | `4.5` | `0.60` | `0.04` | `±1.2 m/s` |

*(Note: For pure 6-DOF state-feedback without vision filter delay—see `pluto_6dof_sim_error_track.py`—higher derivative damping `kd_vel = [0.10, 0.10, 0.15]` with `alpha = 0.35` is used, achieving `~5.5 cm` steady-state 3D RMSE.)*

### 3.2 Signal Filtering, Safety Clamps & Firmware Scaling

| Parameter | Symbol | Value | Description |
| :--- | :---: | :---: | :--- |
| **Outer Control Period** | $\Delta t$ | `0.02 s` (`50 Hz`) | Matches camera capture & Wi-Fi packet rate |
| **Velocity Filter Gain** | $\alpha$ | `0.15` | Suppresses finite-difference jitter from ArUco pixels |
| **Drone Reference Mass** | $m$ | `0.056 kg` | Pluto 1.2 nominal takeoff weight (`56 g`) |
| **Max Bank Angle Clamp** | $\phi_{\max}, \theta_{\max}$ | `±0.436 rad` (`±25°`) | Hard safety saturation before inner loop / MSP |
| **Firmware Max Angle** | $\theta_{\max,\text{deg}}$ | `25.0°` | Sets $\text{RC}_{\text{per\_deg}} = 20.0$ (`10.0` if `MAX_ANGLE = 50°`) |
