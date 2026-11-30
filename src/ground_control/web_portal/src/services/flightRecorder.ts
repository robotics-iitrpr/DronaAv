import type {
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
    preflightOverrideActive = false
  ): void {
    if (!this.active) return;
    const tSec = Number(((performance.now() - this.startPerfMs) * 0.001).toFixed(3));
    for (const d of drones) {
      this.rows.push({
        tSec,
        mode,
        fsmStage: fsmStage ?? 'N/A',
        droneId: d.namespace,
        droneStatus: d.selfHealingStatus,
        targetRadiusM: fmtOrNull(targetRadiusM, 3),
        targetLineLengthM: fmtOrNull(targetLineLengthM, 3),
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
        yawDeg: fmtOrNull(d.yawDeg, 2),
        batteryV: fmtOrNull(d.batteryV, 3),
        minSepM: fmtOrNull(kpis.minSeparationM, 4),
        locOk:
          d.selfHealingStatus === 'EVICTED'
            ? 0
            : d.hasOdom && !d.locLost
              ? 1
              : 0,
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

function csvCell(val: string | number | null): string {
  if (val === null || val === undefined) return 'N/A';
  return String(val);
}

export function buildCsvContent(rows: FlightSampleRow[]): string {
  const header = [
    't_sec',
    'mode',
    'fsm_stage',
    'drone_id',
    'drone_status',
    'target_radius_m',
    'target_line_length_m',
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
    'yaw_deg',
    'battery_v',
    'min_sep_m',
    'loc_ok',
    'preflight_override',
  ].join(',');

  const body = rows.map((r) =>
    [
      csvCell(r.tSec),
      csvCell(r.mode),
      csvCell(r.fsmStage),
      csvCell(r.droneId),
      csvCell(r.droneStatus),
      csvCell(r.targetRadiusM),
      csvCell(r.targetLineLengthM),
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
      csvCell(r.yawDeg),
      csvCell(r.batteryV),
      csvCell(r.minSepM),
      csvCell(r.locOk),
      csvCell(r.preflightOverride ?? 0),
    ].join(',')
  );

  return [header, ...body].join('\n');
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
