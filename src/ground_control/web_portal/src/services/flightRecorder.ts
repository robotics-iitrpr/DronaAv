import type {
  ContinuousTelemetrySample,
  DroneLiveSnapshot,
  FlightSampleRow,
  PostFlightSummary,
  SwarmKpiSummary,
  SwarmTaskMode,
  SystemEventLog,
} from '../types/swarm';

function fmtOrNull(v: number | null | undefined, digits: number): number | null {
  if (v === null || v === undefined || !Number.isFinite(v)) return null;
  return Number(v.toFixed(digits));
}

export class FlightTelemetryRecorder {
  private active = false;
  private startPerfMs = 0;
  private startedAtIso = '';
  private rows: FlightSampleRow[] = [];
  private alertCountAtStart = 0;

  public start(currentAlertCount: number): void {
    this.active = true;
    this.startPerfMs = performance.now();
    this.startedAtIso = new Date().toISOString();
    this.rows = [];
    this.alertCountAtStart = currentAlertCount;
  }

  public isRecording(): boolean {
    return this.active;
  }

  public elapsedSec(): number {
    if (!this.active) return 0;
    return Math.max(0, (performance.now() - this.startPerfMs) * 0.001);
  }

  public sampleTick(
    mode: SwarmTaskMode,
    fsmStage: string | null,
    drones: DroneLiveSnapshot[],
    kpis: SwarmKpiSummary,
    targetRadiusM: number | null = null,
    targetLineLengthM: number | null = null,
    preflightOverrideActive = false,
    fsmShState: string | null = null,
    preflightVerdict: string | null = null,
    nowMs: number = performance.now()
  ): void {
    if (!this.active) return;
    const tSec = Number(((nowMs - this.startPerfMs) * 0.001).toFixed(3));
    for (const d of drones) {
      const speedMps = d.velocity
        ? Math.hypot(d.velocity.x, d.velocity.y, d.velocity.z)
        : null;
      const odomAgeMs =
        d.hasOdom && d.lastOdomMs > 0 ? Math.max(0, nowMs - d.lastOdomMs) : null;
      this.rows.push({
        tSec,
        mode,
        fsmStage: fsmStage ?? 'N/A',
        fsmShState: fsmShState ?? null,
        droneId: d.namespace,
        droneStatus: d.selfHealingStatus,
        targetRadiusM: fmtOrNull(targetRadiusM, 3),
        targetLineLengthM: fmtOrNull(targetLineLengthM, 3),
        slotAngleDeg: fmtOrNull(d.slotAngleDeg, 2),
        slotLineOffsetM: fmtOrNull(d.slotLineOffsetM, 3),
        wavePhaseDeg: fmtOrNull(d.wavePhaseDeg, 2),
        x: fmtOrNull(d.position?.x, 4),
        y: fmtOrNull(d.position?.y, 4),
        z: fmtOrNull(d.position?.z, 4),
        tx: fmtOrNull(d.targetPosition?.x, 4),
        ty: fmtOrNull(d.targetPosition?.y, 4),
        tz: fmtOrNull(d.targetPosition?.z, 4),
        dx: fmtOrNull(d.driftDelta?.x, 4),
        dy: fmtOrNull(d.driftDelta?.y, 4),
        dz: fmtOrNull(d.driftDelta?.z, 4),
        err3d: fmtOrNull(d.drift3dM, 4),
        swarmRmsDriftCm: fmtOrNull(kpis.rmsDriftCm, 2),
        vx: fmtOrNull(d.velocity?.x, 4),
        vy: fmtOrNull(d.velocity?.y, 4),
        vz: fmtOrNull(d.velocity?.z, 4),
        speedMps: fmtOrNull(speedMps, 4),
        rollDeg: fmtOrNull(d.rollDeg, 2),
        pitchDeg: fmtOrNull(d.pitchDeg, 2),
        yawDeg: fmtOrNull(d.yawDeg, 2),
        cmdVx: fmtOrNull(d.cmdVel?.x, 4),
        cmdVy: fmtOrNull(d.cmdVel?.y, 4),
        cmdVz: fmtOrNull(d.cmdVel?.z, 4),
        rcRoll: fmtOrNull(d.rcPwm?.roll, 0),
        rcPitch: fmtOrNull(d.rcPwm?.pitch, 0),
        rcThrottle: fmtOrNull(d.rcPwm?.throttle, 0),
        rcYaw: fmtOrNull(d.rcPwm?.yaw, 0),
        rcAux4: fmtOrNull(d.rcPwm?.aux4, 0),
        batteryV: fmtOrNull(d.batteryV, 3),
        batteryPct: fmtOrNull(d.batteryPct, 1),
        locHz: fmtOrNull(d.locHz, 1),
        odomAgeMs: fmtOrNull(odomAgeMs, 1),
        minSepM: fmtOrNull(kpis.minSeparationM, 4),
        locOk:
          d.selfHealingStatus === 'EVICTED'
            ? 0
            : d.hasOdom && !d.locLost
              ? 1
              : 0,
        preflightVerdict: preflightVerdict ?? null,
        preflightOverride: preflightOverrideActive ? 1 : 0,
      });
    }
  }

  public stop(
    mode: SwarmTaskMode,
    droneCount: number,
    currentAlertCount: number
  ): { rows: FlightSampleRow[]; summary: PostFlightSummary } {
    this.active = false;
    const endedAtIso = new Date().toISOString();
    const durationSec =
      this.rows.length > 0 ? this.rows[this.rows.length - 1].tSec : 0;

    let sumSqErr = 0;
    let errCount = 0;
    let peakErrM = 0;
    let minSep = Infinity;
    let locOkCount = 0;
    let anyOdomRows = 0;

    for (const r of this.rows) {
      if (r.droneStatus === 'EVICTED') continue;
      if (r.err3d !== null) {
        sumSqErr += r.err3d * r.err3d;
        errCount += 1;
        if (r.err3d > peakErrM) peakErrM = r.err3d;
      }
      if (r.minSepM !== null && r.minSepM < minSep) {
        minSep = r.minSepM;
      }
      if (r.x !== null) {
        anyOdomRows += 1;
        if (r.locOk === 1) locOkCount += 1;
      }
    }

    const rmsDriftCm =
      errCount > 0 ? Number((Math.sqrt(sumSqErr / errCount) * 100).toFixed(2)) : null;
    const peakDriftCm =
      errCount > 0 ? Number((peakErrM * 100).toFixed(2)) : null;
    const localizationUptimePct =
      anyOdomRows > 0 ? Number(((locOkCount / anyOdomRows) * 100).toFixed(1)) : null;

    const summary: PostFlightSummary = {
      startedAtIso: this.startedAtIso,
      endedAtIso,
      durationSec,
      sampleCount: this.rows.length,
      droneCount,
      mode,
      rmsDriftCm,
      peakDriftCm,
      minSeparationM: Number.isFinite(minSep) ? Number(minSep.toFixed(3)) : null,
      localizationUptimePct,
      totalFaultAlerts: Math.max(0, currentAlertCount - this.alertCountAtStart),
    };

    return { rows: [...this.rows], summary };
  }
}

function csvCell(val: string | number | null | undefined): string {
  if (val === null || val === undefined) return 'N/A';
  if (typeof val === 'number') {
    return Number.isFinite(val) ? String(val) : 'N/A';
  }
  const str = String(val);
  if (
    str.includes(',') ||
    str.includes('"') ||
    str.includes('\n') ||
    str.includes('\r')
  ) {
    return `"${str.replace(/"/g, '""')}"`;
  }
  return str;
}

export function buildCsvContent(rows: FlightSampleRow[]): string {
  const header = [
    't_sec',
    'mode',
    'fsm_stage',
    'fsm_sh_state',
    'drone_id',
    'drone_status',
    'target_radius_m',
    'target_line_length_m',
    'slot_angle_deg',
    'slot_line_offset_m',
    'wave_phase_deg',
    'x',
    'y',
    'z',
    'tx',
    'ty',
    'tz',
    'dx',
    'dy',
    'dz',
    'err_3d',
    'swarm_rms_drift_cm',
    'vx',
    'vy',
    'vz',
    'speed_mps',
    'roll_deg',
    'pitch_deg',
    'yaw_deg',
    'cmd_vx',
    'cmd_vy',
    'cmd_vz',
    'rc_roll',
    'rc_pitch',
    'rc_throttle',
    'rc_yaw',
    'rc_aux4',
    'battery_v',
    'battery_pct',
    'loc_hz',
    'odom_age_ms',
    'min_sep_m',
    'loc_ok',
    'preflight_verdict',
    'preflight_override',
  ].join(',');

  const body = rows.map((r) =>
    [
      csvCell(r.tSec),
      csvCell(r.mode),
      csvCell(r.fsmStage),
      csvCell(r.fsmShState),
      csvCell(r.droneId),
      csvCell(r.droneStatus),
      csvCell(r.targetRadiusM),
      csvCell(r.targetLineLengthM),
      csvCell(r.slotAngleDeg),
      csvCell(r.slotLineOffsetM),
      csvCell(r.wavePhaseDeg),
      csvCell(r.x),
      csvCell(r.y),
      csvCell(r.z),
      csvCell(r.tx),
      csvCell(r.ty),
      csvCell(r.tz),
      csvCell(r.dx),
      csvCell(r.dy),
      csvCell(r.dz),
      csvCell(r.err3d),
      csvCell(r.swarmRmsDriftCm),
      csvCell(r.vx),
      csvCell(r.vy),
      csvCell(r.vz),
      csvCell(r.speedMps),
      csvCell(r.rollDeg),
      csvCell(r.pitchDeg),
      csvCell(r.yawDeg),
      csvCell(r.cmdVx),
      csvCell(r.cmdVy),
      csvCell(r.cmdVz),
      csvCell(r.rcRoll),
      csvCell(r.rcPitch),
      csvCell(r.rcThrottle),
      csvCell(r.rcYaw),
      csvCell(r.rcAux4),
      csvCell(r.batteryV),
      csvCell(r.batteryPct),
      csvCell(r.locHz),
      csvCell(r.odomAgeMs),
      csvCell(r.minSepM),
      csvCell(r.locOk),
      csvCell(r.preflightVerdict),
      csvCell(r.preflightOverride ?? 0),
    ].join(',')
  );

  return [header, ...body].join('\n');
}

export function downloadContinuousWindowCsv(
  samples: ContinuousTelemetrySample[]
): void {
  const header = [
    't_sec',
    'drone_id',
    'active',
    'x',
    'y',
    'z',
    'tx',
    'ty',
    'tz',
    'drift_cm',
    'roll_deg',
    'pitch_deg',
    'yaw_deg',
    'speed_mps',
    'battery_v',
    'loc_hz',
    'rc_throttle',
    'min_sep_m',
    'swarm_rms_drift_cm',
  ].join(',');

  const lines: string[] = [header];
  for (const s of samples) {
    for (const d of s.drones) {
      lines.push(
        [
          csvCell(fmtOrNull(s.tSec, 2)),
          csvCell(d.namespace),
          d.active ? '1' : '0',
          csvCell(fmtOrNull(d.x, 4)),
          csvCell(fmtOrNull(d.y, 4)),
          csvCell(fmtOrNull(d.z, 4)),
          csvCell(fmtOrNull(d.tx, 4)),
          csvCell(fmtOrNull(d.ty, 4)),
          csvCell(fmtOrNull(d.tz, 4)),
          csvCell(fmtOrNull(d.driftCm, 2)),
          csvCell(fmtOrNull(d.rollDeg, 2)),
          csvCell(fmtOrNull(d.pitchDeg, 2)),
          csvCell(fmtOrNull(d.yawDeg, 2)),
          csvCell(fmtOrNull(d.speedMps, 4)),
          csvCell(fmtOrNull(d.batteryV, 3)),
          csvCell(fmtOrNull(d.locHz, 1)),
          csvCell(fmtOrNull(d.rcThrottle, 0)),
          csvCell(fmtOrNull(s.minSepM, 4)),
          csvCell(fmtOrNull(s.rmsDriftCm, 2)),
        ].join(',')
      );
    }
  }
  const stamp = new Date().toISOString().replace(/[:.]/g, '-').slice(0, 19);
  triggerBrowserDownload(
    `swarm_live_graphs_30s_${stamp}.csv`,
    lines.join('\n'),
    'text/csv;charset=utf-8;'
  );
}

export function triggerBrowserDownload(
  filename: string,
  content: string,
  mimeType: string
): void {
  const blob = new Blob([content], { type: mimeType });
  const url = URL.createObjectURL(blob);
  const anchor = document.createElement('a');
  anchor.href = url;
  anchor.download = filename;
  document.body.appendChild(anchor);
  anchor.click();
  document.body.removeChild(anchor);
  window.setTimeout(() => URL.revokeObjectURL(url), 1500);
}

export function downloadFlightCsv(
  rows: FlightSampleRow[],
  summary: PostFlightSummary
): void {
  const csv = buildCsvContent(rows);
  const stamp = summary.endedAtIso.replace(/[:.]/g, '-').slice(0, 19);
  triggerBrowserDownload(
    `swarm_flight_${summary.mode}_${stamp}.csv`,
    csv,
    'text/csv;charset=utf-8;'
  );
}

export function downloadEventLogJson(
  events: SystemEventLog[],
  summary: PostFlightSummary
): void {
  const stamp = summary.endedAtIso.replace(/[:.]/g, '-').slice(0, 19);
  const payload = JSON.stringify({ summary, events }, null, 2);
  triggerBrowserDownload(
    `swarm_events_${summary.mode}_${stamp}.json`,
    payload,
    'application/json;charset=utf-8;'
  );
}
