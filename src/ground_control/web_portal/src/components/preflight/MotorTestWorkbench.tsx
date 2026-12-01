import React, { useState } from 'react';
import {
  CheckCircle2,
  Lock,
  OctagonAlert,
  Play,
  RotateCw,
  ShieldCheck,
  XCircle,
} from 'lucide-react';
import {
  MOTOR_TEST_LIMITS,
  PRIMUS_V5_MOTOR_LAYOUT,
} from '../../config/validatorConfig';
import { useSwarmStore } from '../../store/swarmStore';
import type { PreFlightStatusSnapshot } from '../../types/validator';

interface MotorTestWorkbenchProps {
  snapshot: PreFlightStatusSnapshot;
}

export const MotorTestWorkbench: React.FC<MotorTestWorkbenchProps> = ({
  snapshot,
}) => {
  const drones = useSwarmStore((s) => s.drones);
  const configuredDrones = useSwarmStore((s) => s.topicConfig.drones);
  const sourceMode = useSwarmStore((s) => s.sourceMode);
  const dispatchMotorTest = useSwarmStore((s) => s.dispatchMotorTest);
  const stopAllMotors = useSwarmStore((s) => s.stopAllMotors);
  const setMotorClearance = useSwarmStore((s) => s.setMotorClearance);

  const activeDrones = drones.filter((d) => d.selfHealingStatus !== 'EVICTED');
  const defaultNs =
    activeDrones[0]?.namespace ?? configuredDrones[0]?.namespace ?? '';
  const [selectedDroneNs, setSelectedDroneNs] = useState<string>(defaultNs);
  const [pwm, setPwm] = useState<number>(MOTOR_TEST_LIMITS.defaultPwm);
  const [durationMs, setDurationMs] = useState<number>(
    MOTOR_TEST_LIMITS.defaultDurationMs
  );
  const [swarmMode, setSwarmMode] = useState<'sequential' | 'simultaneous'>(
    'sequential'
  );

  const effectiveSelected = activeDrones.some(
    (d) => d.namespace === selectedDroneNs
  )
    ? selectedDroneNs
    : defaultNs;

  if (activeDrones.length === 0 || !effectiveSelected) {
    return (
      <div className="rounded-xl border border-[#D6E6F7] bg-[#F8FBFF] p-6 text-center text-xs font-semibold text-[#475569]">
        No active non-evicted drones available for motor bench testing. Check
        Drone Fleet configuration or self-healing eviction state.
      </div>
    );
  }

  const anyArmedLive =
    sourceMode === 'live' && activeDrones.some((d) => d.armed === true);
  const pulse = snapshot.operator_state.motor_active_pulse;
  const clearances = snapshot.operator_state.motor_clearances;
  const pulsedList =
    snapshot.operator_state.pulsed_motors?.[effectiveSelected] ?? [];
  const motorLayout = snapshot.motor_layout ?? PRIMUS_V5_MOTOR_LAYOUT;

  const isMotorSpinning = (motorId: string): boolean => {
    if (!pulse || !pulse.active) return false;
    return (
      pulse.drones.includes(effectiveSelected) &&
      pulse.motors.includes(motorId)
    );
  };

  const pulseProgressPct =
    pulse && pulse.active && pulse.duration_ms > 0
      ? Math.max(0, Math.min(100, (pulse.remaining_ms / pulse.duration_ms) * 100))
      : 0;

  // Coordinates for quadcopter motor pods in 280x250 SVG
  const podCoords: Record<'FL' | 'RL' | 'RR' | 'FR', { cx: number; cy: number }> =
    {
      FL: { cx: 68, cy: 64 },
      FR: { cx: 212, cy: 64 },
      RL: { cx: 68, cy: 192 },
      RR: { cx: 212, cy: 192 },
    };

  return (
    <div className="space-y-3">
      {/* Disarmed Safety Interlock Banner */}
      {anyArmedLive ? (
        <div className="flex items-center justify-between rounded-xl border border-rose-300 bg-rose-50 px-3.5 py-2.5 text-xs text-rose-950">
          <div className="flex items-center gap-2 font-bold">
            <Lock className="h-4 w-4 text-[#E11D48]" />
            <span>
              DISARMED ONLY INTERLOCK — Motor spin bench test is locked while
              any drone is ARMED.
            </span>
          </div>
        </div>
      ) : (
        <div className="flex flex-wrap items-center justify-between gap-2 rounded-xl border border-[#D6E6F7] bg-[#F8FBFF] px-3.5 py-2 text-[11px] text-[#334155]">
          <div className="flex flex-wrap items-center gap-2">
            <span>
              <strong className="text-[#0F172A]">Primus V5 / MagisV2 Bench Test:</strong>{' '}
              Holds <code className="font-mono">AUX4=1200</code> (disarmed), caps{' '}
              <code className="font-mono">
                PWM &lt;= {MOTOR_TEST_LIMITS.hardBackendCeilingPwm}
              </code>
              , auto-cutoffs in{' '}
              <code className="font-mono">
                &lt;= {(MOTOR_TEST_LIMITS.maxDurationMs / 1000).toFixed(1)} s
              </code>
              .
            </span>
            {sourceMode === 'mock' && (
              <span className="rounded-md border border-amber-300 bg-amber-100 px-2 py-0.5 font-mono text-[10px] font-extrabold text-amber-900">
                SIMULATED BENCH PULSE (MOCK)
              </span>
            )}
          </div>
          <button
            type="button"
            onClick={() => void setMotorClearance('ALL', 'PASS')}
            className="flex items-center gap-1 rounded-lg border border-emerald-300 bg-emerald-50 px-2.5 py-1 text-[11px] font-extrabold text-emerald-800 hover:bg-emerald-100 transition"
          >
            <ShieldCheck className="h-3.5 w-3.5 text-emerald-600" />
            <span>Mark All Motors Verified</span>
          </button>
        </div>
      )}

      {/* Drone Selector Pills (X3_1..X3_N / d1..dN) */}
      <div className="flex flex-wrap items-center gap-1.5">
        {activeDrones.map((d) => {
          const st = clearances[d.namespace] ?? 'PENDING';
          const selected = d.namespace === effectiveSelected;
          const badgeCls =
            st === 'PASS'
              ? 'bg-emerald-100 text-emerald-800'
              : st === 'FAIL'
                ? 'bg-rose-100 text-[#E11D48]'
                : 'bg-amber-100 text-amber-800';
          return (
            <button
              key={d.namespace}
              type="button"
              onClick={() => setSelectedDroneNs(d.namespace)}
              className={`flex items-center gap-1.5 rounded-lg border px-2.5 py-1.5 text-xs font-bold transition ${
                selected
                  ? 'border-[#0284C7] bg-[#0284C7] text-white shadow-2xs'
                  : 'border-[#D6E6F7] bg-white text-[#0F172A] hover:bg-[#F1F6FC]'
              }`}
            >
              <span
                className="h-2 w-2 rounded-full"
                style={{ backgroundColor: d.color }}
              />
              <span className="font-mono">{d.namespace}</span>
              <span
                className={`rounded px-1.5 py-0.2 font-mono text-[9px] font-extrabold ${
                  selected ? 'bg-white/20 text-white' : badgeCls
                }`}
              >
                {st}
              </span>
            </button>
          );
        })}
      </div>

      {/* Main Split: Primus V5 Interactive SVG | Controls & Clearance */}
      <div className="grid grid-cols-1 gap-3 md:grid-cols-12">
        {/* Left: Top-Down Primus V5 M5-M8 SVG */}
        <div className="flex flex-col items-center justify-center rounded-xl border border-[#D6E6F7] bg-[#F6FBFF] p-3 md:col-span-6">
          <svg
            viewBox="0 0 280 256"
            className="h-60 w-full max-w-[290px]"
            aria-label="Primus V5 M5 to M8 quadcopter motor diagram"
          >
            {/* Bold FRONT / NOSE Arrow */}
            <polygon points="140,8 126,28 154,28" fill="#0284C7" />
            <text
              x="140"
              y="40"
              textAnchor="middle"
              fontSize="10"
              fontWeight="800"
              fill="#0F172A"
            >
              FRONT / NOSE
            </text>

            {/* X-Frame Carbon Struts */}
            <line
              x1="68"
              y1="64"
              x2="212"
              y2="192"
              stroke="#CBD5E1"
              strokeWidth="10"
              strokeLinecap="round"
            />
            <line
              x1="212"
              y1="64"
              x2="68"
              y2="192"
              stroke="#CBD5E1"
              strokeWidth="10"
              strokeLinecap="round"
            />

            {/* Center Primus V5 Flight Controller Body */}
            <rect
              x="108"
              y="98"
              width="64"
              height="60"
              rx="10"
              fill="#FFFFFF"
              stroke="#0284C7"
              strokeWidth="2.5"
            />
            <text
              x="140"
              y="124"
              textAnchor="middle"
              fontSize="9.5"
              fontWeight="800"
              fill="#0F172A"
            >
              PRIMUS V5
            </text>
            <text
              x="140"
              y="138"
              textAnchor="middle"
              fontSize="8.5"
              fontWeight="700"
              fill="#0284C7"
            >
              {effectiveSelected}
            </text>
            <text
              x="140"
              y="150"
              textAnchor="middle"
              fontSize="7.5"
              fontWeight="600"
              fill="#64748B"
            >
              Click Pod to Spin
            </text>

            {/* Interactive Motor Pods rendered from active layout */}
            {motorLayout.map((m) => {
              const { cx, cy } = podCoords[m.quadrant];
              const spinning = isMotorSpinning(m.id);
              const pulsed = pulsedList.includes(m.id);
              const rRing = 34;
              const circumference = 2 * Math.PI * rRing;
              const dashOffset =
                circumference * (1 - pulseProgressPct / 100);

              return (
                <g
                  key={m.id}
                  onClick={() => {
                    if (!anyArmedLive) {
                      void dispatchMotorTest({
                        scope: 'motor',
                        drone_id: effectiveSelected,
                        motor_id: m.id,
                        pwm,
                        duration_ms: durationMs,
                      });
                    }
                  }}
                  style={{ cursor: anyArmedLive ? 'not-allowed' : 'pointer' }}
                >
                  {/* Outer Motor Guard Circle */}
                  <circle
                    cx={cx}
                    cy={cy}
                    r={rRing}
                    fill={
                      spinning ? '#ECFDF5' : pulsed ? '#F0FDF4' : '#FFFFFF'
                    }
                    stroke={
                      spinning ? '#059669' : pulsed ? '#10B981' : '#94A3B8'
                    }
                    strokeWidth={spinning ? 3.5 : pulsed ? 2.5 : 2}
                  />
                  {/* Smooth CW / CCW Spin Ring Animation while pulsing */}
                  {spinning && (
                    <g>
                      <animateTransform
                        attributeName="transform"
                        type="rotate"
                        from={`0 ${cx} ${cy}`}
                        to={`${m.direction === 'CCW' ? -360 : 360} ${cx} ${cy}`}
                        dur="0.55s"
                        repeatCount="indefinite"
                      />
                      <circle
                        cx={cx}
                        cy={cy}
                        r={rRing - 6}
                        fill="none"
                        stroke="#0284C7"
                        strokeWidth="2.5"
                        strokeDasharray="16 12"
                        strokeLinecap="round"
                      />
                    </g>
                  )}
                  {/* Radial Countdown Progress Ring when pulsing */}
                  {spinning && (
                    <circle
                      cx={cx}
                      cy={cy}
                      r={rRing}
                      fill="none"
                      stroke="#10B981"
                      strokeWidth="4.5"
                      strokeDasharray={circumference}
                      strokeDashoffset={dashOffset}
                      transform={`rotate(-90 ${cx} ${cy})`}
                    />
                  )}
                  {/* Direction Arc Indicator */}
                  <text
                    x={cx}
                    y={cy - 11}
                    textAnchor="middle"
                    fontSize="12"
                    fontWeight="900"
                    fill={spinning ? '#059669' : '#0F172A'}
                  >
                    {m.id} {m.direction === 'CW' ? '↻' : '↺'}
                  </text>
                  <text
                    x={cx}
                    y={cy + 3}
                    textAnchor="middle"
                    fontSize="9"
                    fontWeight="800"
                    fill={spinning ? '#047857' : '#0284C7'}
                  >
                    {m.direction} · {m.propType}
                  </text>
                  <text
                    x={cx}
                    y={cy + 16}
                    textAnchor="middle"
                    fontSize="8"
                    fontWeight="600"
                    fill="#64748B"
                  >
                    {spinning && pulse
                      ? `${pulse.pwm}us (${(pulse.remaining_ms / 1000).toFixed(1)}s)`
                      : `MSP[${m.mspSlotIndex}]`}
                  </text>
                  {/* Crisp Emerald PULSED Checkmark Badge */}
                  {pulsed && !spinning && (
                    <g transform={`translate(${cx + 18}, ${cy - 34})`}>
                      <rect
                        x="-18"
                        y="-8"
                        width="44"
                        height="14"
                        rx="7"
                        fill="#059669"
                      />
                      <text
                        x="4"
                        y="1.5"
                        textAnchor="middle"
                        fontSize="7"
                        fontWeight="800"
                        fill="#FFFFFF"
                      >
                        ✓ PULSED
                      </text>
                    </g>
                  )}
                </g>
              );
            })}
          </svg>
        </div>

        {/* Right: Spin Controls, PWM/Duration Sliders, STOP ALL, and PASS/FAIL Sign-off */}
        <div className="flex flex-col justify-between space-y-2.5 rounded-xl border border-[#D6E6F7] bg-white p-3.5 md:col-span-6">
          <div className="space-y-2.5">
            {/* PWM & Duration Controls */}
            <div className="grid grid-cols-2 gap-2.5">
              <label className="flex flex-col gap-1">
                <span className="flex justify-between text-[11px] font-bold text-[#475569]">
                  <span>Test PWM (us)</span>
                  <span className="font-mono text-[#0F172A]">{pwm} us</span>
                </span>
                <input
                  type="range"
                  min={MOTOR_TEST_LIMITS.minSpinPwm}
                  max={MOTOR_TEST_LIMITS.maxSafeUiPwm}
                  step={10}
                  disabled={anyArmedLive}
                  value={pwm}
                  onChange={(e) => setPwm(Number(e.target.value))}
                  className="accent-[#0284C7]"
                />
                <span className="font-mono text-[9px] text-slate-400">
                  Safe range {MOTOR_TEST_LIMITS.minSpinPwm}–
                  {MOTOR_TEST_LIMITS.maxSafeUiPwm} (hard cap{' '}
                  {MOTOR_TEST_LIMITS.hardBackendCeilingPwm})
                </span>
              </label>

              <label className="flex flex-col gap-1">
                <span className="flex justify-between text-[11px] font-bold text-[#475569]">
                  <span>Pulse Duration</span>
                  <span className="font-mono text-[#0F172A]">
                    {(durationMs / 1000).toFixed(1)} s
                  </span>
                </span>
                <input
                  type="range"
                  min={MOTOR_TEST_LIMITS.minDurationMs}
                  max={MOTOR_TEST_LIMITS.maxDurationMs}
                  step={100}
                  disabled={anyArmedLive}
                  value={durationMs}
                  onChange={(e) => setDurationMs(Number(e.target.value))}
                  className="accent-[#0284C7]"
                />
                <span className="font-mono text-[9px] text-slate-400">
                  Auto-cutoff &lt;={' '}
                  {(MOTOR_TEST_LIMITS.maxDurationMs / 1000).toFixed(1)} s
                  guaranteed
                </span>
              </label>
            </div>

            {/* Action Buttons: Spin Selected Drone | Spin Swarm */}
            <div className="grid grid-cols-1 gap-2 sm:grid-cols-2">
              <button
                type="button"
                disabled={anyArmedLive}
                onClick={() =>
                  void dispatchMotorTest({
                    scope: 'drone',
                    drone_id: effectiveSelected,
                    pwm,
                    duration_ms: durationMs,
                  })
                }
                className="flex items-center justify-center gap-1.5 rounded-lg bg-[#0284C7] px-3 py-2 text-xs font-extrabold text-white shadow-2xs hover:bg-[#0369A1] disabled:cursor-not-allowed disabled:opacity-50 transition"
              >
                <RotateCw className="h-3.5 w-3.5" />
                <span>Spin All on {effectiveSelected}</span>
              </button>

              <button
                type="button"
                disabled={anyArmedLive}
                onClick={() =>
                  void dispatchMotorTest({
                    scope: 'swarm',
                    mode: swarmMode,
                    pwm,
                    duration_ms: durationMs,
                  })
                }
                className="flex items-center justify-center gap-1.5 rounded-lg border border-[#0284C7] bg-[#F0F7FF] px-3 py-2 text-xs font-extrabold text-[#0284C7] hover:bg-[#E0F2FE] disabled:cursor-not-allowed disabled:opacity-50 transition"
              >
                <Play className="h-3.5 w-3.5" />
                <span>Spin All Swarm ({swarmMode.slice(0, 3).toUpperCase()})</span>
              </button>
            </div>

            {/* Sequential vs Simultaneous Swarm Toggle */}
            <div className="flex items-center justify-between rounded-lg border border-[#E2EDF8] bg-[#F8FBFF] px-2.5 py-1.5 text-[11px]">
              <span className="font-semibold text-[#475569]">
                Swarm Spin Mode:
              </span>
              <div className="inline-flex rounded-md border border-[#D6E6F7] bg-white p-0.5">
                {(['sequential', 'simultaneous'] as const).map((m) => (
                  <button
                    key={m}
                    type="button"
                    onClick={() => setSwarmMode(m)}
                    className={`rounded px-2 py-0.5 text-[10px] font-bold capitalize ${
                      swarmMode === m
                        ? 'bg-[#0284C7] text-white'
                        : 'text-[#475569] hover:text-[#0F172A]'
                    }`}
                  >
                    {m}
                  </button>
                ))}
              </div>
            </div>

            {/* Instant Coral-Red STOP ALL MOTORS */}
            <button
              type="button"
              onClick={() => void stopAllMotors()}
              className="flex w-full items-center justify-center gap-1.5 rounded-lg bg-[#E11D48] px-3 py-2 text-xs font-extrabold tracking-wide text-white shadow-sm ring-2 ring-rose-200 hover:bg-rose-700 active:scale-[0.99] transition"
            >
              <OctagonAlert className="h-4 w-4" />
              <span>
                STOP ALL MOTORS ({MOTOR_TEST_LIMITS.idlePwm} us IDLE)
              </span>
            </button>
          </div>

          {/* Operator Clearance Toggle for Selected Drone */}
          <div className="border-t border-[#E2EDF8] pt-2.5">
            <div className="mb-1.5 flex items-center justify-between text-[11px]">
              <span className="font-bold text-[#0F172A]">
                Operator Sign-Off for {effectiveSelected}:
              </span>
              <span className="font-mono tabular-nums text-[10px] text-[#475569]">
                Auto-resets if tilted &gt; {MOTOR_TEST_LIMITS.invalidateTiltDeg}°
              </span>
            </div>
            <div className="grid grid-cols-3 gap-1.5">
              <button
                type="button"
                onClick={() =>
                  void setMotorClearance(effectiveSelected, 'PASS')
                }
                className={`flex items-center justify-center gap-1 rounded-lg border py-1.5 text-xs font-extrabold transition ${
                  clearances[effectiveSelected] === 'PASS'
                    ? 'border-emerald-600 bg-emerald-600 text-white'
                    : 'border-emerald-200 bg-emerald-50 text-emerald-800 hover:bg-emerald-100'
                }`}
              >
                <CheckCircle2 className="h-3.5 w-3.5" />
                <span>PASS</span>
              </button>
              <button
                type="button"
                onClick={() =>
                  void setMotorClearance(effectiveSelected, 'FAIL')
                }
                className={`flex items-center justify-center gap-1 rounded-lg border py-1.5 text-xs font-extrabold transition ${
                  clearances[effectiveSelected] === 'FAIL'
                    ? 'border-[#E11D48] bg-[#E11D48] text-white'
                    : 'border-rose-200 bg-rose-50 text-[#E11D48] hover:bg-rose-100'
                }`}
              >
                <XCircle className="h-3.5 w-3.5" />
                <span>FAIL</span>
              </button>
              <button
                type="button"
                onClick={() =>
                  void setMotorClearance(effectiveSelected, 'PENDING')
                }
                className={`rounded-lg border py-1.5 text-xs font-bold transition ${
                  (clearances[effectiveSelected] ?? 'PENDING') === 'PENDING'
                    ? 'border-amber-500 bg-amber-500 text-white'
                    : 'border-[#D6E6F7] bg-[#F8FBFF] text-[#475569] hover:bg-[#EFF6FF]'
                }`}
              >
                PENDING
              </button>
            </div>
          </div>
        </div>
      </div>
    </div>
  );
};
