# Pluto 1.2 — Cascaded Trajectory & Vision-in-the-Loop Controller

An offboard 3D trajectory-tracking and nonlinear thrust-vectoring controller for the **Drona Aviation Pluto 1.2** nano-quadcopter running **MagisV2 firmware**. The system uses an overhead monocular camera and ArUco fiducial localization for position feedback and autonomous trajectory tracking.

---

## 1. Control Architecture

The system consists of two asynchronous control loops:

| Control Loop | Frequency | Responsibilities |
|---|---:|---|
| **Offboard (Ground Station)** | 50 Hz | Visual localization, velocity estimation, trajectory generation, cascaded PID control, thrust-vectoring inversion and RC command generation |
| **Onboard (Pluto / MagisV2)** | 500 Hz | IMU-based attitude stabilization and motor control |

The ground station estimates the drone's position and heading using an overhead camera, calculates the required attitude and thrust, and sends commands over 2.4 GHz Wi-Fi.

The onboard flight controller handles high-frequency attitude stabilization and motor allocation.

### Control Flow

```text
     Overhead Camera                 MagisV2 IMU
           |                       (MSP_ATTITUDE)
           v                            |
    ArUco + solvePnP                     |
           |                            |
           v                            v
     Position [x,y,z]  <---------->  Yaw [ψ]
           |
           v
    Velocity Estimation
      (Finite Difference
       + Low-Pass Filter)
           |
           v
    Reference Trajectory
           |
           v
     Position PI Loop
           |
           v
     Velocity PID Loop
           |
           v
    Desired Acceleration
           |
           v
    Yaw Frame Rotation
           +
    3D Thrust Inversion
           |
           v
    Desired Roll, Pitch
       and Thrust
           |
           v
     MagisV2 RC Mapping
       (1000–2000)
           |
           v
     Wi-Fi Communication
           |
           v
       Pluto 1.2
```

**Communication:** Approximately 40 ms round-trip Wi-Fi latency.

---

## 2. Controller Mathematics

All trajectory generation, state estimation and outer-loop PID calculations are performed in the global **East-North-Up (ENU) inertial frame**:

- \(+X_W\): East
- \(+Y_W\): North
- \(+Z_W\): Up

### 2.1 Reference Trajectory & Smooth Takeoff

A cosine S-curve ramp gradually transitions the reference trajectory from the initial ground position to the desired flight trajectory.

\[
\gamma(t)=\frac{1}{2}
\left[1-\cos\left(\pi\min\left(1,\frac{t}{T_{\mathrm{ramp}}}\right)\right)\right]
\]

The ramp duration is \(T_{\mathrm{ramp}}=2.5\,s\), with an initial floor altitude of \(z_{\mathrm{floor}}=0.015\,m\).

The reference trajectory consists of a circular path in the XY plane and sinusoidal altitude variation:

\[
x_d(t)=\gamma(t)R\cos(\omega t)
\]

\[
y_d(t)=\gamma(t)R\sin(\omega t)
\]

\[
z_d(t)=z_{\mathrm{floor}}+\gamma(t)(z_0-z_{\mathrm{floor}})
+\gamma(t)A_z\sin(N\omega t)
\]

The corresponding feedforward velocities are:

\[
\dot{x}_d(t)=-\gamma(t)R\omega\sin(\omega t)
\]

\[
\dot{y}_d(t)=\gamma(t)R\omega\cos(\omega t)
\]

\[
\dot{z}_d(t)=\gamma(t)A_zN\omega\cos(N\omega t)
\]

Where:

| Parameter | Description |
|---|---|
| \(R\) | Orbit radius |
| \(\omega\) | Angular speed |
| \(z_0\) | Nominal hover altitude |
| \(A_z\) | Vertical wave amplitude |
| \(N\) | Vertical oscillations per lap |

### 2.2 Position-Based Velocity Estimation

The overhead camera provides position measurements but no direct velocity measurements.

Velocity is estimated using backward finite differences:

\[
\mathbf v_{\mathrm{raw},k}
=\frac{\mathbf p_k-\mathbf p_{k-1}}{\Delta t}
\]

A first-order exponential low-pass filter reduces differentiation noise:

\[
\hat{\mathbf v}_k=
\alpha\mathbf v_{\mathrm{raw},k}
+(1-\alpha)\hat{\mathbf v}_{k-1}
\]

The filter coefficient is \(\alpha=0.15\).

### 2.3 Cascaded Position–Velocity PID Controller

The controller uses two stages to convert position error into the desired translational acceleration.

**Stage 1 — Outer Position PI**

Position error:

\[
\mathbf e_p=\mathbf p_d-\mathbf p
\]

The position integrator uses clamped anti-windup:

\[
\mathbf I_{p,k}=
\operatorname{clip}
(\mathbf I_{p,k-1}+\mathbf e_p\Delta t,
-I_{p,\max},I_{p,\max})
\]

Desired velocity:

\[
\boxed{
\mathbf v_{\mathrm{cmd}}=
\mathbf v_d+
\mathbf K_{p,\mathrm{pos}}\odot\mathbf e_p+
\mathbf K_{i,\mathrm{pos}}\odot\mathbf I_{p,k}
}
\]

**Stage 2 — Inner Velocity PID**

Velocity error:

\[
\mathbf e_v=\mathbf v_{\mathrm{cmd}}-\hat{\mathbf v}
\]

The velocity integrator is:

\[
\mathbf I_{v,k}=
\operatorname{clip}
(\mathbf I_{v,k-1}+\mathbf e_v\Delta t,
-I_{v,\max},I_{v,\max})
\]

Desired global acceleration:

\[
\boxed{
\mathbf a_{\mathrm{cmd}}=
\mathbf K_{p,\mathrm{vel}}\odot\mathbf e_v+
\mathbf K_{i,\mathrm{vel}}\odot\mathbf I_{v,k}+
\mathbf K_{d,\mathrm{vel}}\odot
\frac{\mathbf e_{v,k}-\mathbf e_{v,k-1}}{\Delta t}
}
\]

The velocity integral action compensates for unmodelled aerodynamic drag and 1S LiPo battery voltage sag without requiring an explicit drag term in the inverse dynamics.

### 2.4 3D Nonlinear Thrust-Vectoring

A fixed-pitch quadcopter generates thrust along its body \(+Z_B\) axis. The controller calculates the desired roll, pitch and thrust required to achieve the commanded global acceleration.

Using the ZYX Euler rotation convention:

\[
R=R_z(\psi)R_y(\theta_d)R_x(\phi_d)
\]

The translational force balance is:

\[
T_dR
\begin{bmatrix}0\\0\\1\end{bmatrix}
=
m
\begin{bmatrix}
a_x\\a_y\\a_{z,\mathrm{eff}}+g
\end{bmatrix}
\]

To prevent thrust-vector singularities during rapid descents:

\[
a_{z,\mathrm{eff}}=\max(a_z,-0.8g)
\]

The global horizontal acceleration is transformed into the drone's yaw-aligned frame:

\[
a_{\mathrm{fwd}}=a_x\cos\psi+a_y\sin\psi
\]

\[
a_{\mathrm{left}}=-a_x\sin\psi+a_y\cos\psi
\]

Define:

\[
D=\sqrt{
a_{\mathrm{fwd}}^2+
a_{\mathrm{left}}^2+
(a_{z,\mathrm{eff}}+g)^2
}
\]

The desired thrust is:

\[
\boxed{T_d=mD}
\]

The desired pitch and roll are:

\[
\boxed{
\theta_d=\arcsin\left(
\operatorname{clip}\left(
\frac{a_{\mathrm{fwd}}}{D},-1,1
\right)\right)
}
\]

\[
\boxed{
\phi_d=\operatorname{atan2}
(-a_{\mathrm{left}},a_{z,\mathrm{eff}}+g)
}
\]

At zero yaw (\(\psi=0\)), the transformed accelerations become \(a_{\mathrm{fwd}}=a_x\) and \(a_{\mathrm{left}}=a_y\).

### 2.5 Yaw Estimation

Two yaw sources are considered:

| Source | Mechanism | Strengths | Limitations |
|---|---|---|---|
| **MagisV2 (`MSP_ATTITUDE`)** | Onboard gyro/magnetometer heading, initialized by aligning the nose with \(+X_W\) | High-rate (50–100 Hz), unaffected by camera occlusion | Indoor magnetic interference can cause yaw drift |
| **ArUco (`solvePnP`)** | Marker orientation estimated from the overhead camera | Aligned with visual position frame; unaffected by magnetic interference | Sensitive to marker visibility and steep tilt angles |

**Recommended Hybrid Approach**

Align the drone's nose with global \(+X_W\) at takeoff:

\[
\psi_0=0
\]

When the marker is visible, combine IMU and camera yaw:

\[
\boxed{
\psi=0.95\psi_{\mathrm{imu}}+0.05\psi_{\mathrm{cam}}
}
\]

This combines high-rate IMU heading with visual yaw correction. It requires reading `MSP_ATTITUDE` alongside sending `MSP_SET_RAW_RC`.

### 2.6 MagisV2 RC Command Mapping

MagisV2 accepts integer RC setpoints between **1000 and 2000**, with 1500 as the centre value, through `MSP_SET_RAW_RC`.

The angle scaling factor is:

\[
RC_{\mathrm{scale}}=\frac{500}{\theta_{\max,\mathrm{deg}}}
\]

The commands are calculated as follows:

| Channel | Mapping |
|---|---|
| Roll | \(RC_{\mathrm{roll}}=\operatorname{clip}(\operatorname{round}(1500-\phi_{d,\mathrm{deg}}RC_{\mathrm{scale}}),1000,2000)\) |
| Pitch | \(RC_{\mathrm{pitch}}=\operatorname{clip}(\operatorname{round}(1500+\theta_{d,\mathrm{deg}}RC_{\mathrm{scale}}),1000,2000)\) |
| Throttle | \(RC_{\mathrm{throttle}}=\operatorname{clip}(\operatorname{round}(RC_{\mathrm{hover}}+K_T(T_d-mg)),1000,2000)\) |
| Yaw | \(RC_{\mathrm{yaw}}=\operatorname{clip}(\operatorname{round}(1500-K_{p,\psi}(0-\psi_{\mathrm{deg}})),1000,2000)\) |

---

## 3. Tuned Controller Parameters

### 3.1 Cascaded PID Gains

*50 Hz Vision-in-the-Loop Controller*

| Axis | Kp (Pos) | Ki (Pos) | Pos Clamp | Kp (Vel) | Ki (Vel) | Kd (Vel) | Vel Clamp |
|---|---:|---:|---:|---:|---:|---:|---:|
| X (East / Roll) | 2.0 | 0.08 | ±0.6 m | 3.2 | 0.30 | 0.02 | ±1.2 m/s |
| Y (North / Pitch) | 2.0 | 0.08 | ±0.6 m | 3.2 | 0.30 | 0.02 | ±1.2 m/s |
| Z (Up / Throttle) | 3.2 | 0.15 | ±0.6 m | 4.5 | 0.60 | 0.04 | ±1.2 m/s |

**Note:** For pure 6-DOF state-feedback without vision filter delay, `pluto_6dof_sim_error_track.py` uses higher derivative damping:

\[
K_{d,\mathrm{vel}}=[0.10,0.10,0.15],\qquad \alpha=0.35
\]

This configuration achieves approximately 5.5 cm steady-state 3D RMSE.

### 3.2 Filtering, Safety Limits & Firmware Scaling

| Parameter | Value | Description |
|---|---:|---|
| Outer Control Period | 0.02 s (50 Hz) | Matches camera capture and Wi-Fi packet rate |
| Velocity Filter Gain | 0.15 | Suppresses ArUco position differentiation noise |
| Drone Reference Mass | 0.056 kg | Pluto 1.2 nominal takeoff weight |
| Maximum Roll/Pitch | ±0.436 rad (±25°) | Safety saturation before inner loop / MSP |
| Firmware Maximum Angle | 25° | RC scaling factor = 20 |
| Hover Throttle | 1500 | Nominal hover value |
| Hover Thrust | 0.549 N | \(T_0=mg\) |
| Throttle Thrust Gain | 550 | Linear thrust-to-RC scaling |
| Yaw Hold Gain | 4.0 | Proportional heading restoration |

### 3.3 Vision & Trajectory Parameters

| Parameter | Value |
|---|---|
| ArUco Dictionary | `DICT_4X4_50` |
| ArUco Marker ID | `0` |
| Outer Plate Size | 0.14 m |
| Inner Tag Width | 0.1159 m |
| Camera Resolution | 640 × 480 |
| Camera FOV | 58° |
| Camera Height | 2.15 m |
| Orbit Radius | 0.45 m |
| Angular Speed | 1.0 rad/s |
| Nominal Altitude | 0.85 m |
| Vertical Amplitude | 0.15 m |
| Vertical Oscillations per Lap | 3 |

---

## 4. Repository Structure

The project is organized into controller modules, trajectory generation, vision localization and simulation testbeds.

| Module / File | Description |
|---|---|
| `YourTrajectoryController` | Cascaded Position–Velocity PID, velocity observer, yaw rotation, 3D thrust inversion and MagisV2 RC encoder |
| `CircularSineWaveNode` | Cosine-ramped 3D circular and vertical sine-wave trajectory generator with velocity feedforward |
| `VisionLocalizationNode` | OpenCV ArUco detection and `SOLVEPNP_IPPE_SQUARE` 6-DOF pose estimation, with initial yaw-frame lock and outlier bounds gating |
| `pluto_3dof_sim.py` | Offline 3-DOF simulation |
| `pluto_6dof_sim_error_track.py` | 6-DOF state-feedback simulation with error and tilt diagnostics |
| `pluto_mujoco_sim.py` | MuJoCo simulation testbed |
| `pluto_mujoco_aruco_sim.py` | MuJoCo vision-based simulation testbed |
| `pluto_mujoco_sim-real.py` | Vision-in-the-Loop testbed incorporating camera projection noise and Wi-Fi latency |

---

## 5. Quick Start

### Install Dependencies

```bash
pip install numpy matplotlib mujoco opencv-contrib-python
```

### Run Offline Error & Tilt Diagnostics

```bash
python pluto_6dof_sim_error_track.py
```

### Run the Vision-in-the-Loop Testbed

```bash
python pluto_mujoco_sim-real.py
```

---

*Controller development and simulation are ongoing. Hardware performance and autonomous flight stability require experimental validation.*
