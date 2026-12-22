#!/usr/bin/env python3
"""Multi-drone takeoff, hover, and travelling sine-wave planner for Pluto 1.2 (one node, N drones).

Publishes nav_msgs/msg/Odometry setpoints (position + feedforward velocity) to
/d{id}_trajectory_setpoint for every id in `drone_ids`, plus a preview path on
/d{id}_trajectory_path for the localizer overlay. Each drone is flown by its own
pluto_trajectory_controller (one per drone).

Formation: the drones line up along world X, `x_spacing` metres apart, in the order
given in `drone_ids` (drone k is at x = x_anchor + k * x_spacing).

  anchor_mode = first_drone (default)  x_anchor = x of drone_ids[0] when the swarm is armed,
                                       so the first drone hovers over where it stands and the
                                       others line up next to it.
  anchor_mode = fixed                  x_anchor = anchor_x (world metres).
  in_place = true                      each drone hovers and waves directly above its
                                       own takeoff (x0, y0) spot without sliding to a line.

Per-drone profile:
  LIFT    (0 .. t_lift)           smooth cosine climb at spawn x/y up to hover height
  TRANSIT (next, if needed)       smooth cosine slide to the drone's slot at hover height
  WAVE    (optional, wave_amp>0)  synchronized travelling vertical sine wave across the line:
                                  z(t) = tz + wave_amp * env(t) * sin(omega * t - k_phase * slot)
  HOLD                            hold the slot until disarm
"""

import itertools
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import Bool


def _smooth(u: float):
    """Cosine ease: returns (s, ds/du) for u in [0, 1]."""
    u = min(max(u, 0.0), 1.0)
    return 0.5 * (1.0 - math.cos(math.pi * u)), 0.5 * math.pi * math.sin(math.pi * u)


def _smooth_step(u: float) -> float:
    """C1 cubic smooth step on [0, 1] (matches x3_unified_swarm_controller)."""
    u = min(max(u, 0.0), 1.0)
    return u * u * (3.0 - 2.0 * u)


def _smooth_step_deriv(u: float, duration: float) -> float:
    """Time derivative of _smooth_step(t / duration)."""
    if u <= 0.0 or u >= 1.0 or duration <= 0.0:
        return 0.0
    return (6.0 * u - 6.0 * (u * u)) / duration


class Plan:
    """Start point, hover slot, transit duration, and shared wave start time of one drone."""

    __slots__ = ('slot', 'x0', 'y0', 'z0', 'tx', 'ty', 'tz', 'T', 't_wave_start')

    def __init__(self, slot, x0, y0, z0, tx, ty, tz, T, t_wave_start=0.0):
        self.slot = slot
        self.x0, self.y0, self.z0 = x0, y0, z0
        self.tx, self.ty, self.tz = tx, ty, tz
        self.T = T
        self.t_wave_start = t_wave_start


class DroneState:
    def __init__(self, drone_id: int, slot: int):
        self.id = drone_id
        self.slot = slot                 # position in the line (0 = first)
        self.has_odom = False
        self.x = self.y = self.z = 0.0   # latest odometry
        self.armed = False
        self.arm_time = None
        self.started = False             # spawn locked + plan made
        self.plan = None
        self.last_stage = None
        self.ignore_arm_until = 0.0


class SwarmHoverPlanner(Node):
    def __init__(self):
        super().__init__('swarm_hover_planner')

        self.declare_parameter('drone_ids', '1,2')          # comma-separated, in line order along +X
        self.declare_parameter('x_spacing', 0.50)           # metres between neighbouring drones along X
        self.declare_parameter('anchor_mode', 'first_drone')  # 'first_drone' | 'fixed'
        self.declare_parameter('anchor_x', 0.0)             # fixed mode: X of the first drone's slot
        self.declare_parameter('anchor_y', 0.0)             # fixed mode + align_y: common Y
        self.declare_parameter('align_y', False)            # True = all drones on one Y line
        self.declare_parameter('in_place', False)           # True = lift and wave at spawn (x0, y0), no horizontal slide
        self.declare_parameter('z_hover', 0.40)
        self.declare_parameter('z_step', 0.0)               # extra hover height per drone index (m)
        self.declare_parameter('t_lift', 3.2)
        self.declare_parameter('transit_speed_max', 0.05)   # peak speed of the slide to the slot (m/s)
        self.declare_parameter('t_transit_min', 1.0)
        self.declare_parameter('max_vel_z', 0.20)           # controller Z velocity cap (m/s) for speed checks
        self.declare_parameter('min_separation', 0.30)      # m, 3D, between any two drones
        self.declare_parameter('enforce_separation', True)
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('wait_for_arm', True)
        self.declare_parameter('arm_warmup_sec', 0.50)

        # Travelling vertical sine-wave parameters (from x3_unified_swarm_controller)
        self.declare_parameter('wave_amp', 0.0)             # vertical oscillation amplitude (m); 0 = flat hover
        self.declare_parameter('wave_period', 4.0)          # oscillation period (s)
        self.declare_parameter('wave_cycles', 0)            # number of cycles; <= 0 = continuous until disarm
        self.declare_parameter('wave_phase_deg', 0.0)       # phase lag per drone (deg); 0 = auto 360/N

        self.ids = self._parse_ids(str(self.get_parameter('drone_ids').value))
        self.x_spacing = float(self.get_parameter('x_spacing').value)
        self.anchor_mode = str(self.get_parameter('anchor_mode').value).strip().lower()
        if self.anchor_mode not in ('first_drone', 'fixed'):
            raise RuntimeError("anchor_mode must be 'first_drone' or 'fixed'")
        self.anchor_x = float(self.get_parameter('anchor_x').value)
        self.anchor_y = float(self.get_parameter('anchor_y').value)
        self.align_y = bool(self.get_parameter('align_y').value)
        self.in_place = bool(self.get_parameter('in_place').value)
        self.z_hover = float(self.get_parameter('z_hover').value)
        self.z_step = float(self.get_parameter('z_step').value)
        self.t_lift = max(0.5, float(self.get_parameter('t_lift').value))
        self.v_max = max(0.02, float(self.get_parameter('transit_speed_max').value))
        self.t_transit_min = max(0.2, float(self.get_parameter('t_transit_min').value))
        self.max_vel_z = max(0.05, float(self.get_parameter('max_vel_z').value))
        self.min_sep = max(0.0, float(self.get_parameter('min_separation').value))
        self.enforce = bool(self.get_parameter('enforce_separation').value)
        rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self.dt = 1.0 / max(rate_hz, 1.0)
        self.wait_for_arm = bool(self.get_parameter('wait_for_arm').value)
        self.arm_warmup = max(0.0, float(self.get_parameter('arm_warmup_sec').value))

        # Takeoff vertical speed check against max_vel_z
        max_slot_z = max(self.z_hover + k * self.z_step for k in range(len(self.ids)))
        lift_vz = 0.5 * math.pi * max(0.0, max_slot_z) / self.t_lift
        if lift_vz > self.max_vel_z:
            min_t_lift = 0.5 * math.pi * max_slot_z / self.max_vel_z
            self.get_logger().warn(
                f'Takeoff peak vertical speed {lift_vz:.2f} m/s exceeds max_vel_z={self.max_vel_z:.2f} m/s: '
                f'increase t_lift to at least {min_t_lift:.1f} s so drones do not lag during climb.')

        # Wave setup + floor-clearance guard
        self.wave_amp = max(0.0, float(self.get_parameter('wave_amp').value))
        min_slot_z = min(self.z_hover + k * self.z_step for k in range(len(self.ids)))
        max_safe_amp = max(0.0, min_slot_z - 0.12)
        if self.wave_amp > max_safe_amp:
            self.get_logger().warn(
                f'wave_amp={self.wave_amp:.2f} m is too large for z_hover={min_slot_z:.2f} m '
                f'(would dip too close to the floor); clamping to {max_safe_amp:.2f} m.')
            self.wave_amp = max_safe_amp

        self.wave_period = max(0.5, float(self.get_parameter('wave_period').value))
        self.wave_cycles = int(self.get_parameter('wave_cycles').value)
        phase_deg = float(self.get_parameter('wave_phase_deg').value)
        self.k_phase = (
            (2.0 * math.pi / len(self.ids)) if abs(phase_deg) < 1e-6 else math.radians(phase_deg)
        )
        self.omega = 2.0 * math.pi / self.wave_period
        peak_vz = self.wave_amp * self.omega
        if peak_vz > 0.85 * self.max_vel_z:
            self.get_logger().warn(
                f'Wave peak vertical speed {peak_vz:.2f} m/s is close to max_vel_z={self.max_vel_z:.2f} m/s: '
                f'the drones will lag and the wave will look flatter. '
                f'Reduce wave_amp or increase wave_period (peak speed = wave_amp * 2*pi / wave_period).')
        self.wave_duration = (self.wave_cycles * self.wave_period) if self.wave_cycles > 0 else float('inf')
        if self.wave_cycles > 0:
            self.ramp_time = min(2.0, 0.5 * self.wave_period, 0.5 * self.wave_duration)
        else:
            self.ramp_time = min(2.0, 0.5 * self.wave_period)

        self.drones = {d: DroneState(d, k) for k, d in enumerate(self.ids)}
        self.formation = None          # (x_anchor, y_anchor) frozen while the swarm is armed
        self.wave_start_rel = None     # shared wave start time relative to arming
        self.last_path_pub = 0.0
        self._last_summary = None

        self.pub_setpoint, self.pub_path, self.pub_arm = {}, {}, {}
        self._subs = []
        for d in self.ids:
            p = f'/d{d}'
            self.pub_setpoint[d] = self.create_publisher(Odometry, f'{p}_trajectory_setpoint', 10)
            self.pub_path[d] = self.create_publisher(Path, f'{p}_trajectory_path', 10)
            self.pub_arm[d] = self.create_publisher(Bool, f'{p}_arm', 10)
            self._subs.append(self.create_subscription(
                Odometry, f'{p}_odom', lambda m, d=d: self._odom_cb(d, m), 10))
            self._subs.append(self.create_subscription(
                Bool, f'{p}_arm', lambda m, d=d: self._arm_cb(d, m), 10))
            self._subs.append(self.create_subscription(
                Bool, f'{p}_armed', lambda m, d=d: self._arm_cb(d, m), 10))

        if not self.wait_for_arm:
            now = self._now_sec()
            for ds in self.drones.values():
                ds.armed, ds.arm_time = True, now

        self.timer = self.create_timer(self.dt, self._timer_cb)
        self.preflight_timer = self.create_timer(2.0, self._preflight_cb)
        wave_info = (
            f', wave_amp={self.wave_amp:.2f} m, period={self.wave_period:.1f} s, '
            f'cycles={"inf" if self.wave_cycles <= 0 else self.wave_cycles}, '
            f'phase_step={math.degrees(self.k_phase):.0f} deg'
            if self.wave_amp > 0.0 else ''
        )
        self.get_logger().info(
            f'SwarmHoverPlanner: drones {self.ids} in a line along +X, x_spacing={self.x_spacing:.2f} m, '
            f'z_hover={self.z_hover:.2f} m, max_vel_z={self.max_vel_z:.2f} m/s, anchor={self.anchor_mode}'
            + (f' (x={self.anchor_x:.2f})' if self.anchor_mode == 'fixed' else '')
            + f', align_y={self.align_y}, in_place={self.in_place}, min_separation={self.min_sep:.2f} m '
            f'(enforce={self.enforce}){wave_info}')

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def _parse_ids(text):
        try:
            ids = [int(v) for v in text.replace(' ', '').split(',') if v]
        except ValueError as exc:
            raise RuntimeError('drone_ids must be comma-separated integers, e.g. "1,2,3"') from exc
        if not ids or len(set(ids)) != len(ids) or any(i < 1 for i in ids):
            raise RuntimeError('drone_ids must be a non-empty list of unique positive integers')
        return ids

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _anchor_now(self):
        """(x_anchor, y_anchor) from live data, or None while the reference drone has no odometry."""
        if self.anchor_mode == 'fixed':
            return self.anchor_x, self.anchor_y
        ref = self.drones[self.ids[0]]
        return (ref.x, ref.y) if ref.has_odom else None

    def _make_plan(self, ds, x0, y0, z0, anchor, t_wave_start=0.0):
        ax, ay = anchor
        if self.in_place:
            tx, ty = x0, y0
        else:
            tx = ax + ds.slot * self.x_spacing
            ty = ay if self.align_y else y0
        tz = self.z_hover + ds.slot * self.z_step
        dist = math.hypot(tx - x0, ty - y0)
        T = 0.0 if dist < 0.01 else max(self.t_transit_min, 0.5 * math.pi * dist / self.v_max)
        return Plan(ds.slot, x0, y0, z0, tx, ty, tz, T, t_wave_start)

    def _eval(self, p: Plan, t: float):
        """((x, y, z), (vx, vy, vz), stage) of a plan at time t since the start."""
        if t <= self.t_lift:
            s, ds_du = _smooth(t / self.t_lift)
            dz = p.tz - p.z0
            return (p.x0, p.y0, p.z0 + s * dz), (0.0, 0.0, ds_du / self.t_lift * dz), 'LIFT'

        t2 = t - self.t_lift
        if p.T > 0.0 and t2 <= p.T:
            s, ds_du = _smooth(t2 / p.T)
            dx, dy = p.tx - p.x0, p.ty - p.y0
            return ((p.x0 + s * dx, p.y0 + s * dy, p.tz),
                    (ds_du / p.T * dx, ds_du / p.T * dy, 0.0), 'TRANSIT')

        if self.wave_amp > 0.0 and t >= p.t_wave_start:
            tw = t - p.t_wave_start
            if tw <= self.wave_duration:
                if math.isfinite(self.wave_duration):
                    u_in = tw / self.ramp_time
                    u_out = (self.wave_duration - tw) / self.ramp_time
                    s_in, s_out = _smooth_step(u_in), _smooth_step(u_out)
                    env = s_in * s_out
                    env_dot = (
                        _smooth_step_deriv(u_in, self.ramp_time) * s_out
                        - s_in * _smooth_step_deriv(u_out, self.ramp_time)
                    )
                else:
                    u_in = tw / self.ramp_time
                    env = _smooth_step(u_in)
                    env_dot = _smooth_step_deriv(u_in, self.ramp_time)

                phase = self.omega * tw - self.k_phase * p.slot
                z = p.tz + self.wave_amp * env * math.sin(phase)
                vz = self.wave_amp * (
                    env_dot * math.sin(phase) + env * self.omega * math.cos(phase)
                )
                return (p.tx, p.ty, z), (0.0, 0.0, vz), 'WAVE'

        return (p.tx, p.ty, p.tz), (0.0, 0.0, 0.0), 'HOLD'

    def _live_plans(self, anchor):
        """Hypothetical plans for every drone that has odometry, synchronized for wave start."""
        plans = {d: self._make_plan(ds, ds.x, ds.y, ds.z, anchor)
                 for d, ds in self.drones.items() if ds.has_odom}
        if plans:
            t_wave_start = self.t_lift + max(p.T for p in plans.values())
            for p in plans.values():
                p.t_wave_start = t_wave_start
        return plans

    def _sim_duration(self, plans) -> float:
        base = max(self.t_lift + p.T for p in plans.values()) + 1.0
        if self.wave_amp <= 0.0:
            return base
        t_wave_start = max(p.t_wave_start for p in plans.values())
        wave_span = self.wave_duration + 1.0 if math.isfinite(self.wave_duration) else (self.ramp_time + self.wave_period)
        return max(base, t_wave_start + wave_span)

    def _min_separation(self, plans):
        """Smallest 3D distance between any two planned drones over the whole manoeuvre."""
        if len(plans) < 2:
            return None
        t_end = self._sim_duration(plans)
        best = (float('inf'), None, 0.0)
        for i in range(int(t_end / 0.05) + 1):
            t = i * 0.05
            pos = {d: self._eval(p, t)[0] for d, p in plans.items()}
            for a, b in itertools.combinations(pos, 2):
                dist = math.dist(pos[a], pos[b])
                if dist < best[0]:
                    best = (dist, (a, b), t)
        return best

    # ------------------------------------------------------------------ callbacks
    def _odom_cb(self, drone_id, msg: Odometry):
        ds = self.drones[drone_id]
        p = msg.pose.pose.position
        ds.x, ds.y, ds.z = float(p.x), float(p.y), float(p.z)
        ds.has_odom = True

    def _arm_cb(self, drone_id, msg: Bool):
        ds = self.drones[drone_id]
        if msg.data:
            if ds.armed or self._now_sec() < ds.ignore_arm_until:
                return
            ds.armed = True
            ds.arm_time = self._now_sec()
            ds.started, ds.plan, ds.last_stage = False, None, None
            self.get_logger().info(f'Drone {drone_id} armed')
        else:
            self._disarm(ds)

    def _disarm(self, ds):
        ds.armed, ds.arm_time = False, None
        ds.started, ds.plan, ds.last_stage = False, None, None
        if not any(d.armed for d in self.drones.values()):
            self.formation = None          # next arming re-locks the formation
            self.wave_start_rel = None

    # ------------------------------------------------------------------ safety / start
    def _check_and_log(self, plans, who):
        """Evaluate separation; returns True when it is acceptable."""
        res = self._min_separation(plans)
        if res is None:
            return True
        dist, pair, t = res
        if dist >= self.min_sep:
            return True
        self.get_logger().error(
            f'{who}: drones d{pair[0]} and d{pair[1]} would come within {dist:.2f} m of each other '
            f'(t={t:.1f} s, minimum allowed {self.min_sep:.2f} m). Increase x_spacing, place the drones '
            f'further apart, or put them in the order they stand along X.')
        return False

    def _abort(self, reason):
        self.get_logger().error(f'{reason} -> sending DISARM to all drones.')
        now = self._now_sec()
        for d, ds in self.drones.items():
            ds.ignore_arm_until = now + 1.0
            self._disarm(ds)
            self.pub_arm[d].publish(Bool(data=False))

    def _try_begin(self):
        """Lock formation + spawn for drones that are armed and have odometry."""
        waiting = [ds for ds in self.drones.values() if ds.armed and not ds.started]
        if not waiting:
            return
        if self.formation is None:
            anchor = self._anchor_now()
            if anchor is None or not all(ds.has_odom for ds in waiting):
                return
            plans = self._live_plans(anchor)
            if not self._check_and_log(plans, 'Unsafe formation') and self.enforce:
                self._abort('Refusing to fly')
                return
            self.formation = anchor
            self.wave_start_rel = self.t_lift + max((p.T for p in plans.values()), default=0.0)
            self.get_logger().info(
                'Formation locked: x_anchor=%.2f y_anchor=%.2f | ' % anchor
                + ', '.join(f'd{d}->({p.tx:.2f},{p.ty:.2f},{p.tz:.2f})' for d, p in plans.items()))
        for ds in waiting:
            if not ds.has_odom:
                continue
            ds.plan = self._make_plan(ds, ds.x, ds.y, ds.z, self.formation, self.wave_start_rel)
            ds.started = True
            self.get_logger().info(
                f'Drone {ds.id}: spawn ({ds.x:.2f},{ds.y:.2f},{ds.z:.2f}) -> hover slot '
                f'({ds.plan.tx:.2f},{ds.plan.ty:.2f},{ds.plan.tz:.2f})'
                + (f', slide {ds.plan.T:.1f} s' if ds.plan.T > 0 else ', no slide'))

    def _preflight_cb(self):
        """Before arming: show the plan and warn early if it is unsafe."""
        if any(ds.armed for ds in self.drones.values()):
            return
        anchor = self._anchor_now()
        if anchor is None or not all(ds.has_odom for ds in self.drones.values()):
            return
        plans = self._live_plans(anchor)
        res = self._min_separation(plans)
        summary = ' | '.join(
            f'd{d} ({self.drones[d].x:.2f},{self.drones[d].y:.2f}) -> ({p.tx:.2f},{p.ty:.2f})'
            for d, p in plans.items())
        if res is not None:
            summary += f' | min separation {res[0]:.2f} m'
        if summary == self._last_summary:
            return
        self._last_summary = summary
        if res is not None and res[0] < self.min_sep:
            self._check_and_log(plans, 'Pre-flight')
        else:
            self.get_logger().info(f'Pre-flight plan: {summary}')

    # ------------------------------------------------------------------ publishing
    def _publish_paths(self):
        anchor = self.formation or self._anchor_now()
        if anchor is None:
            return
        live_plans = self._live_plans(anchor)
        t_wave_start = self.wave_start_rel if self.wave_start_rel is not None else (
            self.t_lift + max((p.T for p in live_plans.values()), default=0.0)
        )
        now_msg = self.get_clock().now().to_msg()
        for d, ds in self.drones.items():
            plan = ds.plan if ds.started else live_plans.get(d)
            if plan is None:
                continue
            path = Path()
            path.header.stamp = now_msg
            path.header.frame_id = 'world'
            if self.wave_amp > 0.0:
                preview_wave = self.wave_duration if math.isfinite(self.wave_duration) else self.wave_period
                total = t_wave_start + preview_wave + 0.5
                samples = 120
            else:
                total = self.t_lift + plan.T + 0.5
                samples = 40
            for k in range(samples + 1):
                (x, y, z), _, _ = self._eval(plan, total * k / samples)
                ps = PoseStamped()
                ps.header.stamp = now_msg
                ps.header.frame_id = 'world'
                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = float(x), float(y), float(z)
                ps.pose.orientation.w = 1.0
                path.poses.append(ps)
            self.pub_path[d].publish(path)

    def _timer_cb(self):
        self._try_begin()
        now = self._now_sec()
        if now - self.last_path_pub >= 1.0:
            self._publish_paths()
            self.last_path_pub = now
        for d, ds in self.drones.items():
            if not ds.armed or not ds.started or ds.arm_time is None:
                continue
            t = now - ds.arm_time - self.arm_warmup
            if t < 0.0:
                continue
            (x, y, z), (vx, vy, vz), stage = self._eval(ds.plan, t)
            if stage != ds.last_stage:
                ds.last_stage = stage
                self.get_logger().info(f'Drone {d} stage: {stage}')
            msg = Odometry()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'world'
            msg.pose.pose.position.x = float(x)
            msg.pose.pose.position.y = float(y)
            msg.pose.pose.position.z = float(z)
            msg.pose.pose.orientation.w = 1.0
            msg.twist.twist.linear.x = float(vx)
            msg.twist.twist.linear.y = float(vy)
            msg.twist.twist.linear.z = float(vz)
            self.pub_setpoint[d].publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SwarmHoverPlanner()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except RuntimeError as exc:
        print(f'[swarm_hover_planner] ERROR: {exc}')
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()