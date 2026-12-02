#!/usr/bin/env python3
"""Pure-Python swarm fault detection, hysteresis, and safety guards.

Strictly ROS-independent (zero rclpy imports) and Python 3.10 syntax-compatible
for deterministic 50 Hz fault evaluation and standalone unit testing.
"""

from collections import deque
from dataclasses import dataclass
from enum import Enum
import math
from typing import Deque, Dict, List, Optional, Set, Tuple


class DroneHealthStatus(str, Enum):
    """Lifecycle health status for each drone in the swarm."""

    ACTIVE = 'ACTIVE'
    SUSPECT = 'SUSPECT'
    EVICTED = 'EVICTED'


@dataclass
class DroneTrackRecord:
    """Per-drone kinematic, watchdog, and fault-tracking state."""

    drone_id: str
    status: DroneHealthStatus = DroneHealthStatus.ACTIVE
    has_odom: bool = False
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    vz: float = 0.0
    last_odom_t: Optional[float] = None
    last_valid_pose: Optional[Tuple[float, float, float]] = None
    target_pose: Optional[Tuple[float, float, float]] = None
    tracking_error_m: float = 0.0
    armed: bool = True
    manual_kill_requested: bool = False
    manual_kill_reason: str = 'manual_disarm'
    fault_reason: Optional[str] = None
    fault_start_t: Optional[float] = None
    healthy_streak_sec: float = 0.0
    grounded_streak_sec: float = 0.0
    evicted_at: Optional[float] = None
    evicted_reason: Optional[str] = None


class SwarmFaultMonitor:
    """Deterministic 50 Hz fault monitor with hysteresis and correlated-drop guard."""

    def __init__(
        self,
        drone_ids: List[str],
        watchdog_timeout: float = 0.25,
        tracking_error_threshold: float = 0.40,
        recovery_error_threshold: float = 0.25,
        recovery_hysteresis_sec: float = 0.50,
        floor_z_threshold: float = 0.25,
        floor_vz_threshold: float = 0.20,
        floor_persist_sec: float = 0.30,
        correlated_fault_window_sec: float = 1.50,
        proximity_early_hold_dist: float = 0.45,
        grounded_exempt_z: float = 0.35,
    ) -> None:
        self.watchdog_timeout = max(0.05, float(watchdog_timeout))
        self.tracking_error_threshold = max(0.05, float(tracking_error_threshold))
        self.recovery_error_threshold = max(
            0.02, min(float(recovery_error_threshold), self.tracking_error_threshold)
        )
        self.recovery_hysteresis_sec = max(0.05, float(recovery_hysteresis_sec))
        self.floor_z_threshold = max(0.02, float(floor_z_threshold))
        self.floor_vz_threshold = max(0.02, float(floor_vz_threshold))
        self.floor_persist_sec = max(0.02, float(floor_persist_sec))
        self.correlated_fault_window_sec = max(0.10, float(correlated_fault_window_sec))
        self.proximity_early_hold_dist = max(0.10, float(proximity_early_hold_dist))
        self.grounded_exempt_z = max(0.05, float(grounded_exempt_z))

        self.drone_ids: List[str] = list(drone_ids)
        self.records: Dict[str, DroneTrackRecord] = {
            ns: DroneTrackRecord(drone_id=ns) for ns in self.drone_ids
        }
        self._fault_onset_window: Deque[Tuple[str, float]] = deque()
        self.correlated_infra_fault: bool = False

    def reset(self, drone_ids: Optional[List[str]] = None) -> None:
        """Reset all tracked records and correlated fault state."""
        if drone_ids is not None:
            self.drone_ids = list(drone_ids)
        self.records = {
            ns: DroneTrackRecord(drone_id=ns) for ns in self.drone_ids
        }
        self._fault_onset_window.clear()
        self.correlated_infra_fault = False

    def update_odometry(
        self,
        drone_id: str,
        x: float,
        y: float,
        z: float,
        now: float,
        vz: Optional[float] = None,
    ) -> None:
        """Ingest a finite world-frame odometry measurement for drone_id."""
        rec = self.records.get(drone_id)
        if rec is None:
            return
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            return

        now_f = float(now)
        zf = float(z)
        if vz is not None and math.isfinite(float(vz)):
            rec.vz = float(vz)
        elif rec.has_odom and rec.last_odom_t is not None:
            dt_odom = now_f - rec.last_odom_t
            if dt_odom > 1e-4:
                raw_vz = (zf - rec.z) / dt_odom
                rec.vz = 0.5 * rec.vz + 0.5 * max(-10.0, min(10.0, raw_vz))
        else:
            rec.vz = 0.0

        rec.x = float(x)
        rec.y = float(y)
        rec.z = zf
        rec.has_odom = True
        rec.last_odom_t = now_f
        rec.last_valid_pose = (rec.x, rec.y, rec.z)

        if rec.target_pose is not None:
            tx, ty, tz = rec.target_pose
            rec.tracking_error_m = math.sqrt(
                (rec.x - tx) ** 2 + (rec.y - ty) ** 2 + (rec.z - tz) ** 2
            )

    def update_target_pose(
        self, drone_id: str, tx: float, ty: float, tz: float
    ) -> None:
        """Record latest commanded world-frame target position for drone_id."""
        rec = self.records.get(drone_id)
        if rec is None:
            return
        rec.target_pose = (float(tx), float(ty), float(tz))
        if rec.has_odom:
            rec.tracking_error_m = math.sqrt(
                (rec.x - float(tx)) ** 2
                + (rec.y - float(ty)) ** 2
                + (rec.z - float(tz)) ** 2
            )

    def update_armed(self, drone_id: str, armed: bool) -> None:
        """Update explicit armed telemetry flag (defaults to True when unpublished)."""
        rec = self.records.get(drone_id)
        if rec is None:
            return
        rec.armed = bool(armed)

    def request_manual_kill(
        self, drone_id: str, now: float, reason: str = 'manual_disarm'
    ) -> bool:
        """Flag an explicit operator KILL_DRONE without triggering correlated failsafe."""
        rec = self.records.get(drone_id)
        if rec is None or rec.status == DroneHealthStatus.EVICTED:
            return False
        rec.manual_kill_requested = True
        rec.manual_kill_reason = str(reason) if reason else 'manual_disarm'
        rec.fault_reason = rec.manual_kill_reason
        if rec.fault_start_t is None:
            rec.fault_start_t = float(now)
        rec.healthy_streak_sec = 0.0
        rec.status = DroneHealthStatus.SUSPECT
        return True

    def cancel_fault(self, drone_id: Optional[str] = None) -> List[str]:
        """Operator override clearing SUSPECT status back to ACTIVE."""
        cleared: List[str] = []
        targets = [drone_id] if drone_id is not None else list(self.drone_ids)
        for ns in targets:
            if ns is None:
                continue
            rec = self.records.get(ns)
            if rec is None or rec.status == DroneHealthStatus.EVICTED:
                continue
            if rec.status == DroneHealthStatus.SUSPECT or rec.manual_kill_requested:
                rec.status = DroneHealthStatus.ACTIVE
                rec.manual_kill_requested = False
                rec.armed = True
                rec.fault_reason = None
                rec.fault_start_t = None
                rec.healthy_streak_sec = 0.0
                rec.grounded_streak_sec = 0.0
                cleared.append(ns)

        if cleared:
            cleared_set: Set[str] = set(cleared)
            self._fault_onset_window = deque(
                item
                for item in self._fault_onset_window
                if item[0] not in cleared_set
            )
            self.correlated_infra_fault = False
        return cleared

    def evict_drone(self, drone_id: str, now: float, reason: str) -> bool:
        """Permanently transition drone_id to EVICTED."""
        rec = self.records.get(drone_id)
        if rec is None or rec.status == DroneHealthStatus.EVICTED:
            return False
        rec.status = DroneHealthStatus.EVICTED
        rec.evicted_at = float(now)
        rec.evicted_reason = str(reason) if reason else 'evicted'
        rec.fault_reason = rec.evicted_reason
        rec.fault_start_t = None
        rec.healthy_streak_sec = 0.0
        rec.target_pose = None
        return True

    def odom_age_sec(self, drone_id: str, now: float) -> float:
        """Return odometry staleness in seconds (inf if never received)."""
        rec = self.records.get(drone_id)
        if rec is None or rec.last_odom_t is None:
            return float('inf')
        return max(0.0, float(now) - rec.last_odom_t)

    def is_evicted_cleared(self, drone_id: str, now: float) -> bool:
        """Return True once an evicted drone has settled on floor or stopped odom."""
        rec = self.records.get(drone_id)
        if rec is None:
            return True
        odom_age = self.odom_age_sec(drone_id, now)
        if not rec.has_odom or odom_age > self.watchdog_timeout:
            return True
        return rec.grounded_streak_sec >= self.floor_persist_sec - 1e-9

    def _prune_onset_window(self, now: float) -> None:
        cutoff = float(now) - self.correlated_fault_window_sec
        while self._fault_onset_window and self._fault_onset_window[0][1] < cutoff:
            self._fault_onset_window.popleft()

    def _record_non_manual_fault_onset(self, drone_id: str, now: float) -> None:
        now_f = float(now)
        self._prune_onset_window(now_f)
        self._fault_onset_window.append((drone_id, now_f))
        distinct_active_suspects: Set[str] = set()
        for ns, _ in self._fault_onset_window:
            rec = self.records.get(ns)
            if (
                rec is not None
                and rec.status != DroneHealthStatus.EVICTED
                and not rec.manual_kill_requested
            ):
                distinct_active_suspects.add(ns)
        if len(distinct_active_suspects) >= 2:
            self.correlated_infra_fault = True

    def step(
        self,
        now: float,
        dt: float,
        formation_airborne: bool,
        z_base: float = 1.30,
        exempt_ids: Optional[Set[str]] = None,
    ) -> List[str]:
        """Evaluate all 50 Hz fault triggers, hysteresis, and correlated drops.

        Returns list of currently SUSPECT drone IDs sorted in deterministic order.
        """
        now_f = float(now)
        dt_f = max(0.0, float(dt))
        airborne_check = bool(formation_airborne) and (float(z_base) > 0.60)
        exempt_set = exempt_ids if exempt_ids is not None else set()
        self._prune_onset_window(now_f)

        for ns in self.drone_ids:
            rec = self.records[ns]
            odom_age = self.odom_age_sec(ns, now_f)
            odom_lost = (not rec.has_odom) or (odom_age > self.watchdog_timeout)

            # Update floor-drop persistence for BOTH active/suspect and evicted drones
            if (
                not odom_lost
                and rec.z <= self.floor_z_threshold
                and abs(rec.vz) <= self.floor_vz_threshold
            ):
                rec.grounded_streak_sec += dt_f
            else:
                rec.grounded_streak_sec = 0.0

            if rec.status == DroneHealthStatus.EVICTED or ns in exempt_set:
                if ns in exempt_set and rec.status == DroneHealthStatus.SUSPECT:
                    rec.status = DroneHealthStatus.ACTIVE
                    rec.fault_reason = None
                    rec.fault_start_t = None
                    rec.healthy_streak_sec = 0.0
                continue

            if not odom_lost and rec.target_pose is not None:
                tx, ty, tz = rec.target_pose
                rec.tracking_error_m = math.sqrt(
                    (rec.x - tx) ** 2 + (rec.y - ty) ** 2 + (rec.z - tz) ** 2
                )

            confirmed_grounded = airborne_check and (
                rec.grounded_streak_sec >= self.floor_persist_sec - 1e-9
            )
            high_drift = (
                (not odom_lost)
                and (rec.target_pose is not None)
                and (rec.tracking_error_m > self.tracking_error_threshold)
            )

            trigger: Optional[str] = None
            if rec.manual_kill_requested:
                trigger = rec.manual_kill_reason or 'manual_disarm'
            elif not rec.armed:
                trigger = 'disarmed'
            elif odom_lost:
                trigger = 'odom_timeout'
            elif confirmed_grounded:
                trigger = 'grounded_floor'
            elif high_drift:
                trigger = 'tracking_error'

            if rec.status == DroneHealthStatus.ACTIVE:
                if trigger is not None:
                    rec.status = DroneHealthStatus.SUSPECT
                    rec.fault_reason = trigger
                    rec.fault_start_t = now_f
                    rec.healthy_streak_sec = 0.0
                    if not rec.manual_kill_requested and rec.armed:
                        self._record_non_manual_fault_onset(ns, now_f)
            elif rec.status == DroneHealthStatus.SUSPECT:
                recovery_ok = (
                    (not odom_lost)
                    and (not confirmed_grounded)
                    and rec.armed
                    and (not rec.manual_kill_requested)
                    and (
                        rec.target_pose is None
                        or rec.tracking_error_m < self.recovery_error_threshold
                    )
                )
                if recovery_ok:
                    rec.healthy_streak_sec += dt_f
                    if rec.healthy_streak_sec >= self.recovery_hysteresis_sec - 1e-9:
                        rec.status = DroneHealthStatus.ACTIVE
                        rec.fault_reason = None
                        rec.fault_start_t = None
                        rec.healthy_streak_sec = 0.0
                else:
                    rec.healthy_streak_sec = 0.0
                    if trigger is not None:
                        rec.fault_reason = trigger

        return [
            ns
            for ns in self.drone_ids
            if self.records[ns].status == DroneHealthStatus.SUSPECT
        ]

    def check_rear_end_proximity(
        self,
        suspect_id: str,
        active_ids: List[str],
        proximity_early_hold_dist: Optional[float] = None,
        grounded_exempt_z: Optional[float] = None,
        now: Optional[float] = None,
        planar_xy: bool = False,
        confirmed_grounded: Optional[Set[str]] = None,
    ) -> bool:
        """Check whether any airborne drone is within proximity hold distance of suspect.

        When planar_xy=True (Circular Wave), checks 2D horizontal distance d_xy ignoring
        vertical separation delta_z. When planar_xy=False (Line Wave), preserves 3D
        Euclidean distance d_3d. Exempts ONLY drones in confirmed_grounded (or confirmed
        freshly below grounded_exempt_z when confirmed_grounded is omitted).
        """
        suspect = self.records.get(suspect_id)
        if suspect is None:
            return False
        if confirmed_grounded is not None:
            if suspect_id in confirmed_grounded:
                return False
        elif suspect.status == DroneHealthStatus.EVICTED:
            return False

        thresh = (
            float(proximity_early_hold_dist)
            if proximity_early_hold_dist is not None
            else self.proximity_early_hold_dist
        )
        exempt_z = (
            float(grounded_exempt_z)
            if grounded_exempt_z is not None
            else self.grounded_exempt_z
        )

        if now is not None:
            odom_lost = (not suspect.has_odom) or (
                self.odom_age_sec(suspect_id, float(now)) > self.watchdog_timeout
            )
        else:
            odom_lost = not suspect.has_odom

        suspect_pose = (
            (suspect.x, suspect.y, suspect.z)
            if (not odom_lost and suspect.has_odom)
            else suspect.last_valid_pose
        )
        if suspect_pose is None:
            return False

        sx, sy, sz = suspect_pose
        if confirmed_grounded is None and (not odom_lost) and (sz < exempt_z):
            return False

        for other_id in active_ids:
            if other_id == suspect_id:
                continue
            other = self.records.get(other_id)
            if other is None:
                continue
            if confirmed_grounded is not None:
                if other_id in confirmed_grounded:
                    continue
            elif other.status == DroneHealthStatus.EVICTED:
                continue
            other_pose = (
                (other.x, other.y, other.z)
                if other.has_odom
                else other.last_valid_pose
            )
            if other_pose is None:
                continue
            ox, oy, oz = other_pose
            if planar_xy:
                dist = math.hypot(ox - sx, oy - sy)
            else:
                dist = math.sqrt((ox - sx) ** 2 + (oy - sy) ** 2 + (oz - sz) ** 2)
            if dist < thresh:
                return True

        return False

    check_early_proximity_hold = check_rear_end_proximity
