# Pluto 1.2 Cascaded Trajectory & Vision-in-the-Loop Controller

An offboard 3D trajectory tracking and nonlinear thrust-vectoring controller designed for the **Drona Aviation Pluto 1.2** nano-quadcopter running **MagisV2** firmware, using an overhead monocular camera and ArUco fiducial localization.

---

## 1. Control Architecture

The control system is partitioned into two asynchronous loops matching the physical hardware architecture:

* **Outer Offboard Loop (`50 Hz` / `dt = 0.02 s`):** Runs on a ground station PC. Reads 3D position and heading $(x, y, z, \psi)$, estimates translational velocity via low-pass filtered finite differences, executes a **Cascaded Position–Velocity PID controller**, solves **3D nonlinear thrust-vectoring inversion**, and encodes **MagisV2 RC packets (`1000–2000`)** over 2.4 GHz Wi-Fi (`~40 ms` round-trip latency).
* **Inner Onboard Loop (`500 Hz` / `dt = 0.002 s`):** Runs on the Pluto 1.2 flight controller (MagisV2). Fuses onboard IMU gyro/accelerometer data to stabilize Roll, Pitch, and Yaw angles $(\phi, \theta, \psi)$ and allocates motor commands across the X-frame brushed motors.

```text
  Overhead Camera (640x480 @ 50 Hz)      MagisV2 IMU (MSP_ATTITUDE)
         │                                          │
         ▼                                          │
 ┌────────────────────────┐                         │
 │ OpenCV ArUco + solvePnP│───► Pose p = [x,y,z]ᵀ   │
 └────────────────────────┘         & Yaw ψ ◄───────┘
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

All trajectory generation, state estimation, and outer-loop PID calculations are formulated in the global **East-North-Up (ENU)** inertial frame $W$ ($+X_W$ East, $+Y_W$ North, $+Z_W$ Up).

### 2.1 Reference Trajectory & Cosine S-Curve Takeoff
To prevent motor saturation and integral windup on liftoff from the ground ($z_{\text{floor}} = 0.015\text{ m}$), the reference trajectory uses a smooth cosine S-curve ramp $\gamma(t)$ from $0$ to $1$ over $T_{\text{ramp}} = 2.5\text{ s}$:

$$
\gamma(t) = \frac{1}{2}\left(1 - \cos\left(\pi \cdot \min\left(1,\, \frac{t}{T_{\text{ramp}}}\right)\right)\right)
$$

The 3D circular sine-wave position setpoint $\mathbf{p}_d(t) = [x_d, y_d, z_d]^T$ and analytical feedforward velocity $\mathbf{v}_d(t) = [\dot{x}_d, \dot{y}_d, \dot{z}_d]^T$ are:

$$
\begin{aligned}
x_d(t) &= \gamma(t)\, R \cos(\omega t) \\\\
y_d(t) &= \gamma(t)\, R \sin(\omega t) \\\\
z_d(t) &= z_{\text{floor}} + \gamma(t)(z_0 - z_{\text{floor}}) + \gamma(t)\, A_z \sin(N \omega t)
\end{aligned}
$$

$$
\begin{aligned}
\dot{x}_d(t) &= -\gamma(t)\, R \omega \sin(\omega t) \\\\
\dot{y}_d(t) &= \gamma(t)\, R \omega \cos(\omega t) \\\\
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

*(Note: Integral action $\mathbf{I}_v$ automatically compensates for unmodeled aerodynamic drag and 1S LiPo battery voltage sag without requiring an explicit drag term in the inverse dynamics.)*

---

### 2.4 Full 3D Thrust-Vectoring Inversion & Yaw Alignment

A fixed-pitch quadcopter generates thrust $T_d$ strictly along its local body $+Z_B$ axis. Using the ZYX Euler rotation matrix $R = R_z(\psi)\, R_y(\theta_d)\, R_x(\phi_d)$, the rigid-body translational force balance in the global ENU frame is:

$$
T_d \, R_z(\psi)\, R_y(\theta_d)\, R_x(\phi_d)
\begin{bmatrix} 0 \\\\ 0 \\\\ 1 \end{bmatrix}
= m
\begin{bmatrix} a_x \\\\ a_y \\\\ a_{z,\text{eff}} + g \end{bmatrix}
$$

where $a_{z,\text{eff}} = \max(a_z,\, -0.8g)$ prevents thrust-vector singularities during rapid descents.

Multiplying both sides on the left by $R_z(\psi)^T$ rotates the global horizontal accelerations $(a_x, a_y)$ into the drone's yaw-aligned body frame $(a_{\text{fwd}}, a_{\text{left}})$:

$$
T_d \, R_y(\theta_d)\, R_x(\phi_d)
\begin{bmatrix} 0 \\\\ 0 \\\\ 1 \end{bmatrix}
= m \, R_z(\psi)^T
\begin{bmatrix} a_x \\\\ a_y \\\\ a_{z,\text{eff}} + g \end{bmatrix}
$$

Expanding both sides gives:

$$
T_d
\begin{bmatrix} \sin\theta_d \cos\phi_d \\\\ -\sin\phi_d \\\\ \cos\theta_d \cos\phi_d \end{bmatrix}
= m
\begin{bmatrix} a_{\text{fwd}} \\\\ a_{\text{left}} \\\\ a_{z,\text{eff}} + g \end{bmatrix},
\qquad
\begin{bmatrix} a_{\text{fwd}} \\\\ a_{\text{left}} \end{bmatrix}
=
\begin{bmatrix} \cos\psi & \sin\psi \\\\ -\sin\psi & \cos\psi \end{bmatrix}
\begin{bmatrix} a_x \\\\ a_y \end{bmatrix}
$$

Taking the Euclidean norm and solving for desired thrust $T_d$, Pitch $\theta_d$, and Roll $\phi_d$:

$$
D = \sqrt{a_{\text{fwd}}^2 + a_{\text{left}}^2 + (a_{z,\text{eff}} + g)^2}, \qquad T_d = m \cdot D
$$

$$
\theta_d = \arcsin\left(\text{clip}\left(\frac{a_{\text{fwd}}}{D},\; -1.0,\; 1.0\right)\right), \qquad \phi_d = \text{atan2}\left(-a_{\text{left}},\; a_{z,\text{eff}} + g\right)
$$

*(Note: When the drone is aligned with the global frame at $\psi = 0$, $a_{\text{fwd}} = a_x$ and $a_{\text{left}} = a_y$ identically.)*

---

### 2.5 Choosing the Yaw Source ($\psi$): Camera vs. MagisV2 Firmware

| Yaw Source | Mechanism | Strengths | Indoor Limitations |
| :--- | :--- | :--- | :--- |
| **MagisV2 Firmware (`MSP_ATTITUDE`)** | Reads onboard gyro/magnetometer heading after aligning the drone's nose with $+X_W$ at takeoff. | High rate (`50–100 Hz`), zero camera occlusion, unaffected by marker tilt. | Susceptible to indoor magnetic interference (concrete rebar, electronics) causing slow yaw drift. |
| **Overhead Camera (`solvePnP` ArUco)** | Extracts geometric marker orientation directly in the camera's world frame. | Immune to magnetic interference; strictly aligned with $(x, y, z)$ position frame. | Noisier at steep tilt angles; unavailable if the marker leaves the FOV. |
| **Recommended Hybrid** | Align nose with $+X_W$ at takeoff ($\psi_0 = 0$) and fuse $\psi = 0.95\,\psi_{\text{imu}} + 0.05\,\psi_{\text{cam}}$ whenever the tag is visible. | Combines smooth high-rate IMU heading with drift-free camera correction. | Requires reading `MSP_ATTITUDE` alongside sending `MSP_SET_RAW_RC`. |

---

### 2.6 MagisV2 Firmware Command Mapping (`1000–2000` RC)

MagisV2 expects integer RC setpoints between `1000` and `2000` centered at `1500` via MultiWii Serial Protocol (`MSP_SET_RAW_RC`). Converting physical angles (degrees) and thrust (Newtons) into RC units:

$$
\text{RC}_{\text{per\_deg}} = \frac{500}{\theta_{\max,\text{deg}}}
$$

$$
\begin{aligned}
\text{RC}_{\text{roll}} &= \text{clip}\left(\text{round}\left(1500 - \phi_{d,\text{deg}} \cdot \text{RC}_{\text{per\_deg}}\right),\; 1000,\; 2000\right) \\
\text{RC}{\text{pitch}} &= \text{clip}\left(\text{round}\left(1500 + \theta{d,\text{deg}} \cdot \text{RC}{\text{per_deg}}\right),; 1000,; 2000\right) \\
\text{RC}{\text{throttle}} &= \text{clip}\left(\text{round}\left(\text{RC}{\text{hover}} + K_T (T_d - m g)\right),; 1000,; 2000\right) \\
\text{RC}{\text{yaw}} &= \text{clip}\left(\text{round}\left(1500 - K_{p,\psi}(0 - \psi_{\text{deg}})\right),; 1000,; 2000\right)
\end{aligned}
