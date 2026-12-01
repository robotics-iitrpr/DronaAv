import React, { useEffect, useState } from 'react';
import { CheckCheck, QrCode, Ruler } from 'lucide-react';
import { SAFETY_THRESHOLDS } from '../../config/constants';
import { useSwarmStore } from '../../store/swarmStore';
import type { PreFlightStatusSnapshot } from '../../types/validator';

interface TagVerificationCardProps {
  snapshot: PreFlightStatusSnapshot;
}

export const TagVerificationCard: React.FC<TagVerificationCardProps> = ({
  snapshot,
}) => {
  const configuredTagSizeM = useSwarmStore((s) => s.configuredTagSizeM);
  const setConfiguredTagSizeM = useSwarmStore((s) => s.setConfiguredTagSizeM);
  const setPhysicalChecks = useSwarmStore((s) => s.setPhysicalChecks);

  const phys = snapshot.operator_state.physical_checks;
  const tagMm = Number((configuredTagSizeM * 1000).toFixed(1));
  const [draftMm, setDraftMm] = useState<string>(String(tagMm));

  useEffect(() => {
    setDraftMm(String(Number((configuredTagSizeM * 1000).toFixed(1))));
  }, [configuredTagSizeM]);

  const activeIds = snapshot.active_drone_ids;
  const lockedCount = activeIds.filter((ns) => {
    const d = snapshot.drones[ns];
    return d && d.checks.comms_heartbeat.status === 'NOMINAL';
  }).length;

  const allConfirmed =
    phys.tags_mounted &&
    phys.tag_size_verified &&
    phys.tag_nose_orientation &&
    phys.arena_clear;

  const applyDraftMm = () => {
    const parsed = Number(draftMm);
    if (Number.isFinite(parsed) && parsed >= 15 && parsed <= 500) {
      void setConfiguredTagSizeM(parsed / 1000);
    }
  };

  return (
    <div
      data-tour="tag-verification"
      className="rounded-xl border border-[#D6E6F7] bg-white p-3.5 shadow-2xs"
    >
      <div className="flex items-center justify-between gap-2">
        <div className="flex items-center gap-1.5">
          <QrCode className="h-4 w-4 text-[#0284C7]" />
          <h3 className="text-xs font-extrabold text-[#0F172A]">
            ArUco Tag &amp; Physical Orientation Check
          </h3>
        </div>
        <button
          type="button"
          onClick={() => void setPhysicalChecks({}, true)}
          className={`flex items-center gap-1 rounded-lg border px-2 py-1 text-[10px] font-extrabold transition ${
            allConfirmed
              ? 'border-emerald-200 bg-emerald-50 text-emerald-700'
              : 'border-[#0284C7] bg-[#0284C7] text-white hover:bg-[#0369A1]'
          }`}
        >
          <CheckCheck className="h-3 w-3" />
          <span>{allConfirmed ? 'All Confirmed' : 'Confirm All'}</span>
        </button>
      </div>

      {/* Camera-Assisted Tag Telemetry Strip */}
      <div className="mt-2.5 grid grid-cols-3 gap-1.5 rounded-lg border border-[#E2EDF8] bg-[#F8FBFF] p-2 font-mono tabular-nums text-[10px]">
        <div>
          <div className="font-sans text-[9px] font-bold uppercase text-[#475569]">
            Tag Locks
          </div>
          <div
            className={`font-extrabold ${
              lockedCount === activeIds.length
                ? 'text-emerald-700'
                : 'text-amber-700'
            }`}
          >
            {lockedCount}/{activeIds.length} Locked
          </div>
        </div>
        <div>
          <div className="font-sans text-[9px] font-bold uppercase text-[#475569]">
            Origin ID {SAFETY_THRESHOLDS.originArucoTagId}
          </div>
          <div
            className={`font-extrabold ${
              snapshot.camera_checks.origin_lock.status === 'NOMINAL'
                ? 'text-emerald-700'
                : 'text-[#E11D48]'
            }`}
          >
            {String(snapshot.camera_checks.origin_lock.value)}
            {snapshot.camera_checks.origin_lock.unit === '%' ? '%' : ''}
          </div>
        </div>
        <div>
          <div className="font-sans text-[9px] font-bold uppercase text-[#475569]">
            Cam FPS
          </div>
          <div className="font-extrabold text-[#0F172A]">
            {String(snapshot.camera_checks.stream_fps_age.value)}{' '}
            {snapshot.camera_checks.stream_fps_age.unit}
          </div>
        </div>
      </div>

      {/* Visual Checkerboard & Nose-Orientation Diagram + Editable Tag Size */}
      <div className="mt-2.5 flex items-center gap-3 rounded-xl border border-[#E2EDF8] bg-[#F6FBFF] p-2.5">
        <svg
          viewBox="0 0 130 130"
          className="h-24 w-24 shrink-0"
          aria-label="Top-down ArUco nose orientation diagram"
        >
          {/* X-Frame Arms */}
          <line x1="26" y1="30" x2="104" y2="108" stroke="#94A3B8" strokeWidth="5" strokeLinecap="round" />
          <line x1="104" y1="30" x2="26" y2="108" stroke="#94A3B8" strokeWidth="5" strokeLinecap="round" />
          {/* 4 Rotor Rings */}
          <circle cx="26" cy="30" r="14" fill="#E0F2FE" stroke="#0284C7" strokeWidth="2" />
          <circle cx="104" cy="30" r="14" fill="#E0F2FE" stroke="#0284C7" strokeWidth="2" />
          <circle cx="26" cy="108" r="14" fill="#F1F5F9" stroke="#64748B" strokeWidth="2" />
          <circle cx="104" cy="108" r="14" fill="#F1F5F9" stroke="#64748B" strokeWidth="2" />

          {/* Bold FRONT / NOSE Arrow */}
          <polygon points="65,4 54,20 76,20" fill="#E11D48" />
          <text x="65" y="28" textAnchor="middle" fontSize="8" fontWeight="800" fill="#E11D48">
            NOSE (+X)
          </text>

          {/* Center ArUco Plate */}
          <rect x="40" y="44" width="50" height="50" rx="4" fill="#FFFFFF" stroke="#0F172A" strokeWidth="2.5" />
          {/* Top / Front Orientation Stripe */}
          <rect x="40" y="44" width="50" height="7" fill="#0284C7" />
          {/* Generic High-Contrast 4x4 Fiducial Checkerboard */}
          <rect x="47" y="55" width="9" height="9" fill="#0F172A" />
          <rect x="65" y="55" width="9" height="9" fill="#0F172A" />
          <rect x="56" y="64" width="9" height="9" fill="#0F172A" />
          <rect x="74" y="64" width="9" height="9" fill="#0F172A" />
          <rect x="47" y="73" width="9" height="9" fill="#0F172A" />
          <rect x="65" y="73" width="9" height="9" fill="#0F172A" />
          <rect x="56" y="81" width="18" height="6" fill="#0F172A" />

          {/* Width Dimension Line */}
          <line x1="40" y1="104" x2="90" y2="104" stroke="#0284C7" strokeWidth="1.5" />
          <text x="65" y="114" textAnchor="middle" fontSize="8.5" fontWeight="700" fill="#0284C7">
            {tagMm} mm
          </text>
        </svg>

        <div className="flex-1 space-y-1.5 text-[11px]">
          <div className="font-bold text-[#0F172A]">
            Active Tag Edge Size (Configurable)
          </div>
          <div className="flex items-center gap-1.5">
            <Ruler className="h-3.5 w-3.5 text-[#0284C7]" />
            <input
              type="number"
              min={15}
              max={500}
              step={1}
              value={draftMm}
              onChange={(e) => setDraftMm(e.target.value)}
              onBlur={applyDraftMm}
              onKeyDown={(e) => {
                if (e.key === 'Enter') applyDraftMm();
              }}
              className="w-20 rounded-md border border-[#CBE0F5] bg-white px-2 py-1 font-mono tabular-nums text-xs font-bold text-[#0F172A] focus:border-[#0284C7] focus:outline-none"
            />
            <span className="font-mono text-[11px] font-semibold text-[#475569]">
              mm ({configuredTagSizeM.toFixed(3)} m)
            </span>
          </div>
          <p className="text-[10px] leading-snug text-[#475569]">
            Blue top stripe on tag plate must point toward{' '}
            <strong className="text-[#E11D48]">NOSE (+X)</strong>. Mismatched
            tag size scales <code className="font-mono">solvePnP</code> altitude Z.
          </p>
        </div>
      </div>

      {/* 4 Explicit Operator Checkboxes */}
      <div className="mt-2.5 space-y-1.5 text-[11px]">
        {[
          {
            key: 'tags_mounted' as const,
            label: '1. Is every drone physically tagged (flat, clean, glare-free)?',
          },
          {
            key: 'tag_size_verified' as const,
            label: `2. Does physical tag black-square size match ${tagMm} mm?`,
          },
          {
            key: 'tag_nose_orientation' as const,
            label: '3. Are tags oriented with top edge facing drone nose?',
          },
          {
            key: 'arena_clear' as const,
            label: `4. Is Origin ID ${SAFETY_THRESHOLDS.originArucoTagId} flat, props tight, and arena clear?`,
          },
        ].map((item) => (
          <label
            key={item.key}
            className={`flex cursor-pointer items-start gap-2 rounded-lg border px-2.5 py-1.5 transition ${
              phys[item.key]
                ? 'border-emerald-200 bg-emerald-50/60 text-emerald-950'
                : 'border-[#E2EDF8] bg-[#F8FBFF] text-[#0F172A] hover:bg-[#EFF6FF]'
            }`}
          >
            <input
              type="checkbox"
              checked={phys[item.key]}
              onChange={(e) =>
                void setPhysicalChecks({ [item.key]: e.target.checked })
              }
              className="mt-0.5 h-3.5 w-3.5 rounded accent-emerald-600"
            />
            <span className="font-semibold leading-snug">{item.label}</span>
          </label>
        ))}
      </div>
    </div>
  );
};
