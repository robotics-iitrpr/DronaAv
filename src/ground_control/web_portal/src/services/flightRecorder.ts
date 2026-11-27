import type {
  DroneLiveSnapshot,
  FlightSampleRow,
  FsmStage,
  PostFlightSummary,
  SwarmKpiSummary,
  SwarmTaskMode,
  SystemEventLog,
} from '../types/swarm';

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
    fsmStage: FsmStage,
    drones: DroneLiveSnapshot[],
    kpis: SwarmKpiSummary
  ): void {
    if (!this.active) return;
    const tSec = Number(((performance.now() - this.startPerfMs) * 0.001).toFixed(3));
    for (const d of drones) {
      this.rows.push({
        tSec,
        mode,
        fsmStage,
        droneId: d.namespace,
        x: Number(d.position.x.toFixed(4)),
        y: Number(d.position.y.toFixed(4)),
        z: Number(d.position.z.toFixed(4)),
        tx: Number(d.targetPosition.x.toFixed(4)),
        ty: Number(d.targetPosition.y.toFixed(4)),
        tz: Number(d.targetPosition.z.toFixed(4)),
        dx: Number(d.driftDelta.x.toFixed(4)),
        dy: Number(d.driftDelta.y.toFixed(4)),
        dz: Number(d.driftDelta.z.toFixed(4)),
        err3d: Number(d.drift3dM.toFixed(4)),
        yawDeg: Number(d.yawDeg.toFixed(2)),
        batteryV: Number(d.batteryV.toFixed(3)),
        minSepM: Number(kpis.minSeparationM.toFixed(4)),
        locOk: d.locLost ? 0 : 1,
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
    let peakErrM = 0;
    let minSep = Infinity;
    let locOkCount = 0;

    for (const r of this.rows) {
      sumSqErr += r.err3d * r.err3d;
      if (r.err3d > peakErrM) peakErrM = r.err3d;
      if (r.minSepM > 0 && r.minSepM < minSep) minSep = r.minSepM;
      if (r.locOk === 1) locOkCount += 1;
    }

    const total = this.rows.length;
    const rmsDriftCm = total > 0 ? Math.sqrt(sumSqErr / total) * 100 : 0;
    const peakDriftCm = peakErrM * 100;
    const localizationUptimePct = total > 0 ? (locOkCount / total) * 100 : 100;

    const summary: PostFlightSummary = {
      startedAtIso: this.startedAtIso,
      endedAtIso,
      durationSec,
      sampleCount: total,
      droneCount,
      mode,
      rmsDriftCm: Number(rmsDriftCm.toFixed(2)),
      peakDriftCm: Number(peakDriftCm.toFixed(2)),
      minSeparationM: Number.isFinite(minSep) ? Number(minSep.toFixed(3)) : 0,
      localizationUptimePct: Number(localizationUptimePct.toFixed(1)),
      totalFaultAlerts: Math.max(0, currentAlertCount - this.alertCountAtStart),
    };

    return { rows: [...this.rows], summary };
  }
}

export function buildCsvContent(rows: FlightSampleRow[]): string {
  const header = [
    't_sec',
    'mode',
    'fsm_stage',
    'drone_id',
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
  ].join(',');

  const body = rows.map((r) =>
    [
      r.tSec,
      r.mode,
      r.fsmStage,
      r.droneId,
      r.x,
      r.y,
      r.z,
      r.tx,
      r.ty,
      r.tz,
      r.dx,
      r.dy,
      r.dz,
      r.err3d,
      r.yawDeg,
      r.batteryV,
      r.minSepM,
      r.locOk,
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
