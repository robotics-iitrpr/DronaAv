#!/usr/bin/env python3
"""Multi-drone takeoff-and-hover planner for Pluto 1.2 (one node, N drones).

Publishes nav_msgs/msg/Odometry setpoints (position + feedforward velocity) to
/d{id}_trajectory_setpoint for every id in `drone_ids`, plus a preview path on
/d{id}_trajectory_path for the localizer overlay. Each drone is flown by its own
pluto_trajectory_controller (one per drone), exactly like the single-drone hover_planner.

Formation: the drones hover in a line along world X, `x_spacing` metres apart, in the order
given in `drone_ids` (drone k hovers at x = x_anchor + k * x_spacing).

  anchor_mode = first_drone (default)  x_anchor = x of drone_ids[0] when the swarm is armed,
                                       so the first drone hovers over where it stands and the
                                       others line up next to it.
  anchor_mode = fixed                  x_anchor = anchor_x (world metres).

Each drone's own Y is kept by default; set align_y:=true to put all drones on one Y line
(the first drone's Y, or anchor_y in fixed mode).

Per-drone profile (all drones use the same timing parameters):
  LIFT    (0 .. t_lift)         smooth cosine climb at the spawn x/y up to the hover height
  TRANSIT (next, only if needed) smooth cosine slide to the drone's slot, at hover height
  HOLD                           hold the slot until disarm

Safety: before the swarm is armed the planner simulates all trajectories. If two drones would
come closer than `min_separation` (spacing too small, drones placed too close, or paths that
cross), it logs an error and - with enforce_separation:=true - publishes DISARM to every drone
the moment they are armed, instead of letting them fly.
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


class Plan:
    """Start point, hover slot and transit duration of one drone."""

    __slots__ = ('x0', 'y0', 'z0', 'tx', 'ty', 'tz', 'T')

    def __init__(self, x0, y0, z0, tx, ty, tz, T):
        self.x0, self.y0, self.z0 = x0, y0, z0
        self.tx, self.ty, self.tz = tx, ty, tz
        self.T = T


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

        self.declare_parameter('drone_ids', '1,2')       # comma-separated, in line order along +X
        self.declare_parameter('x_spacing', 0.50)        # metres between neighbouring drones along X
        self.declare_parameter('anchor_mode', 'first_drone')   # 'first_drone' | 'fixed'
        self.declare_parameter('anchor_x', 0.0)          # fixed mode: X of the first drone's slot
        self.declare_parameter('anchor_y', 0.0)          # fixed mode + align_y: common Y
        self.declare_parameter('align_y', False)         # True = all drones on one Y line
        self.declare_parameter('z_hover', 0.80)
        self.declare_parameter('z_step', 0.0)            # extra hover height per drone index (m)
        self.declare_parameter('t_lift', 2.5)
        self.declare_parameter('transit_speed_max', 0.20)  # peak speed of the slide to the slot (m/s)
        self.declare_parameter('t_transit_min', 1.0)
        self.declare_parameter('min_separation', 0.25)   # m, 3D, between any two drones
        self.declare_parameter('enforce_separation', True)
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('wait_for_arm', True)
        self.declare_parameter('arm_warmup_sec', 0.50)

        self.ids = self._parse_ids(str(self.get_parameter('drone_ids').value))
        self.x_spacing = float(self.get_parameter('x_spacing').value)
        self.anchor_mode = str(self.get_parameter('anchor_mode').value).strip().lower()
        if self.anchor_mode not in ('first_drone', 'fixed'):
            raise RuntimeError("anchor_mode must be 'first_drone' or 'fixed'")
        self.anchor_x = float(self.get_parameter('anchor_x').value)
        self.anchor_y = float(self.get_parameter('anchor_y').value)
        self.align_y = bool(self.get_parameter('align_y').value)
        self.z_hover = float(self.get_parameter('z_hover').value)
        self.z_step = float(self.get_parameter('z_step').value)
        self.t_lift = max(0.5, float(self.get_parameter('t_lift').value))
        self.v_max = max(0.02, float(self.get_parameter('transit_speed_max').value))
        self.t_transit_min = max(0.2, float(self.get_parameter('t_transit_min').value))
        self.min_sep = max(0.0, float(self.get_parameter('min_separation').value))
        self.enforce = bool(self.get_parameter('enforce_separation').value)
        rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self.dt = 1.0 / max(rate_hz, 1.0)
        self.wait_for_arm = bool(self.get_parameter('wait_for_arm').value)
        self.arm_warmup = max(0.0, float(self.get_parameter('arm_warmup_sec').value))

        self.drones = {d: DroneState(d, k) for k, d in enumerate(self.ids)}
        self.formation = None          # (x_anchor, y_anchor) frozen while the swarm is armed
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
        self.get_logger().info(
            f'SwarmHoverPlanner: drones {self.ids} in a line along +X, x_spacing={self.x_spacing:.2f} m, '
            f'z_hover={self.z_hover:.2f} m, anchor={self.anchor_mode}'
            + (f' (x={self.anchor_x:.2f})' if self.anchor_mode == 'fixed' else '')
            + f', align_y={self.align_y}, min_separation={self.min_sep:.2f} m '
            f'(enforce={self.enforce})')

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

    def _make_plan(self, ds, x0, y0, z0, anchor):
        ax, ay = anchor
        tx = ax + ds.slot * self.x_spacing
        ty = ay if self.align_y else y0
        tz = self.z_hover + ds.slot * self.z_step
        dist = math.hypot(tx - x0, ty - y0)
        T = 0.0 if dist < 0.01 else max(self.t_transit_min, 0.5 * math.pi * dist / self.v_max)
        return Plan(x0, y0, z0, tx, ty, tz, T)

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
        return (p.tx, p.ty, p.tz), (0.0, 0.0, 0.0), 'HOLD'

    def _live_plans(self, anchor):
        """Hypothetical plans for every drone that has odometry, from where each stands now."""
        return {d: self._make_plan(ds, ds.x, ds.y, ds.z, anchor)
                for d, ds in self.drones.items() if ds.has_odom}

    def _min_separation(self, plans):
        """Smallest 3D distance between any two planned drones over the whole manoeuvre.

        Returns (distance, (id_a, id_b), time) or None with fewer than two drones.
        """
        if len(plans) < 2:
            return None
        t_end = max(self.t_lift + p.T for p in plans.values()) + 1.0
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
            self.formation = None      # next arming re-locks the formation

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
            self.get_logger().info(
                'Formation locked: x_anchor=%.2f y_anchor=%.2f | ' % anchor
                + ', '.join(f'd{d}->({p.tx:.2f},{p.ty:.2f},{p.tz:.2f})' for d, p in plans.items()))
        for ds in waiting:
            if not ds.has_odom:
                continue
            ds.plan = self._make_plan(ds, ds.x, ds.y, ds.z, self.formation)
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
        now_msg = self.get_clock().now().to_msg()
        for d, ds in self.drones.items():
            plan = ds.plan if ds.started else (
                self._make_plan(ds, ds.x, ds.y, ds.z, anchor) if ds.has_odom else None)
            if plan is None:
                continue
            path = Path()
            path.header.stamp = now_msg
            path.header.frame_id = 'world'
            total = self.t_lift + plan.T + 0.5
            for k in range(41):
                (x, y, z), _, _ = self._eval(plan, total * k / 40.0)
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
